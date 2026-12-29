#include "HAL.h"
#include "ota.h"
#include "ota_layout.h"

#define OTA_PROTOCOL 1u
#define OTA_BEGIN 1u
#define OTA_FINISH 2u
#define OTA_ACTIVATE 3u
#define OTA_TIMEOUT_MS 12000u
#define OTA_MAX_DATA 240u

#define OTA_UUID(n) n, 0x00, 0xdc, 0xef, 0x63, 0xcd, 0x1b, 0xb4, 0x7e, 0x47, 0xda, 0x0a, 0x9c, 0x01, 0x93, 0x6d

typedef enum {
    OTA_IDLE,
    OTA_RECEIVING,
    OTA_WRITING,
    OTA_VERIFYING,
    OTA_READY,
    OTA_COMMITTING,
    OTA_REBOOTING,
    OTA_FAILED,
} OtaPhase;

enum {
    OTA_FLASH_ERROR = 1,
    OTA_CRC_ERROR = 2,
    OTA_TIMEOUT_ERROR = 3,
};

static const uint8_t service_uuid[] = {OTA_UUID(1)};
static const uint8_t control_uuid[] = {OTA_UUID(2)};
static const uint8_t data_uuid[] = {OTA_UUID(3)};
static const uint8_t status_uuid[] = {OTA_UUID(4)};
static const gattAttrType_t service = {ATT_UUID_SIZE, service_uuid};
static uint8_t control_properties = GATT_PROP_WRITE;
static uint8_t data_properties = GATT_PROP_WRITE_NO_RSP;
static uint8_t status_properties = GATT_PROP_READ;
static uint8_t unused_value;
static gattAttribute_t attributes[] = {
    {{ATT_BT_UUID_SIZE, primaryServiceUUID}, GATT_PERMIT_READ, 0, (uint8_t *)&service},
    {{ATT_BT_UUID_SIZE, characterUUID}, GATT_PERMIT_READ, 0, &control_properties},
    {{ATT_UUID_SIZE, control_uuid}, GATT_PERMIT_WRITE | GATT_PERMIT_ENCRYPT_WRITE, 0, &unused_value},
    {{ATT_BT_UUID_SIZE, characterUUID}, GATT_PERMIT_READ, 0, &data_properties},
    {{ATT_UUID_SIZE, data_uuid}, GATT_PERMIT_WRITE | GATT_PERMIT_ENCRYPT_WRITE, 0, &unused_value},
    {{ATT_BT_UUID_SIZE, characterUUID}, GATT_PERMIT_READ, 0, &status_properties},
    {{ATT_UUID_SIZE, status_uuid}, GATT_PERMIT_READ, 0, &unused_value},
};

static _Alignas(4) uint8_t sector[OTA_SECTOR_SIZE];
static OtaPhase phase;
static uint8_t error_code;
static tmosTaskID ota_task;
static uint16_t owner = INVALID_CONNHANDLE;
static uint32_t length;
static uint32_t expected_crc;
static uint32_t persisted;
static uint32_t received;
static uint32_t verify_offset;
static uint32_t verified_crc;
static uint32_t last_activity;
static uint32_t installed_crc;
static uint32_t installed_length;
static uint8_t commit_reported;

static uint32_t unpack_u32(const uint8_t *buffer)
{
    return (uint32_t)buffer[0] | (uint32_t)buffer[1] << 8 |
           (uint32_t)buffer[2] << 16 | (uint32_t)buffer[3] << 24;
}

static void pack_u32(uint8_t *buffer, uint32_t number)
{
    for (uint8_t i = 0; i < 4; ++i) {
        buffer[i] = (uint8_t)(number >> (i * 8u));
    }
}

static uint32_t elapsed_ticks(uint32_t since, uint32_t now)
{
    return now >= since ? now - since : RTC_TIMER_MAX_VALUE - since + now;
}

uint8_t Ota_IsBusy(void)
{
    return phase != OTA_IDLE && phase != OTA_FAILED;
}

static void fail(uint8_t reason)
{
    error_code = reason;
    phase = OTA_FAILED;
}

static uint8_t read_status(uint16_t connection, gattAttribute_t *attr, uint8_t *value,
                           uint16_t *size, uint16_t offset, uint16_t max_size, uint8_t method)
{
    (void)method;
    if (attr != &attributes[6]) {
        return ATT_ERR_READ_NOT_PERMITTED;
    }
    if (offset != 0 || max_size < 20) {
        return ATT_ERR_INVALID_OFFSET;
    }
    value[0] = OTA_PROTOCOL;
    value[1] = phase;
    value[2] = error_code;
    value[3] = OTA_SECTOR_SIZE / 256u;
    pack_u32(value + 4, received);
    pack_u32(value + 8, persisted);
    pack_u32(value + 12, installed_length);
    pack_u32(value + 16, installed_crc);
    *size = 20;
    if (phase == OTA_REBOOTING && connection == owner && !commit_reported) {
        commit_reported = TRUE;
        last_activity = RTC_GetCycle32k();
    }
    return SUCCESS;
}

static uint8_t begin(uint16_t connection, const uint8_t *value, uint16_t size)
{
    if (size != 10 || value[1] != OTA_PROTOCOL) {
        return ATT_ERR_INVALID_VALUE_SIZE;
    }
    if (Ota_IsBusy()) {
        return ATT_ERR_UNLIKELY;
    }
    const uint32_t requested_length = unpack_u32(value + 2);
    if (requested_length < 4 || requested_length > OTA_IMAGE_CAPACITY) {
        return ATT_ERR_INVALID_VALUE_SIZE;
    }
    owner = connection;
    length = requested_length;
    expected_crc = unpack_u32(value + 6);
    received = 0;
    persisted = 0;
    error_code = 0;
    last_activity = RTC_GetCycle32k();
    phase = OTA_RECEIVING;
    GAPRole_PeripheralConnParamUpdateReq(owner, 10, 16, 0, 400, ota_task);
    GAPRole_UpdatePHY(owner, 0, GAP_PHY_BIT_LE_2M, GAP_PHY_BIT_LE_2M, 0);
    return SUCCESS;
}

static uint8_t write_control(uint16_t connection, const uint8_t *value, uint16_t size)
{
    if (size && value[0] == OTA_BEGIN) {
        return begin(connection, value, size);
    }
    if (size != 1 || connection != owner) {
        return ATT_ERR_INVALID_PDU;
    }
    if (value[0] == OTA_FINISH && phase == OTA_RECEIVING && persisted == length) {
        verify_offset = 0;
        verified_crc = 0;
        phase = OTA_VERIFYING;
    } else if (value[0] == OTA_ACTIVATE && phase == OTA_READY) {
        phase = OTA_COMMITTING;
    } else {
        return ATT_ERR_UNLIKELY;
    }
    last_activity = RTC_GetCycle32k();
    return SUCCESS;
}

static uint8_t write_data(uint16_t connection, const uint8_t *value, uint16_t size)
{
    if (size <= 4 || size > 4 + OTA_MAX_DATA || connection != owner) {
        return ATT_ERR_INVALID_VALUE_SIZE;
    }
    const uint32_t offset = unpack_u32(value);
    if (phase != OTA_RECEIVING || offset != received) {
        /* The sender reads the accepted offset and retries only the missing tail. */
        return SUCCESS;
    }
    const uint32_t count = size - 4u;
    const uint32_t buffered = received - persisted;
    if (count > length - received || count > OTA_SECTOR_SIZE - buffered) {
        return ATT_ERR_INVALID_VALUE_SIZE;
    }
    tmos_memcpy(sector + buffered, value + 4, count);
    received += count;
    last_activity = RTC_GetCycle32k();
    if (received == length || received - persisted == OTA_SECTOR_SIZE) {
        phase = OTA_WRITING;
    }
    return SUCCESS;
}

static uint8_t write_attribute(uint16_t connection, gattAttribute_t *attr, uint8_t *value,
                               uint16_t size, uint16_t offset, uint8_t method)
{
    if (!linkDB_State(connection, LINK_ENCRYPTED)) {
        return ATT_ERR_INSUFFICIENT_ENCRYPT;
    }
    if (offset) {
        return ATT_ERR_INVALID_OFFSET;
    }
    if (attr == &attributes[2] && method == ATT_WRITE_REQ) {
        return write_control(connection, value, size);
    }
    if (attr == &attributes[4] && method == ATT_WRITE_CMD) {
        return write_data(connection, value, size);
    }
    return ATT_ERR_WRITE_NOT_PERMITTED;
}

static gattServiceCBs_t callbacks = {.pfnReadAttrCB = read_status, .pfnWriteAttrCB = write_attribute};

static tmosEvents process_messages(tmosTaskID task, tmosEvents events)
{
    if (events & SYS_EVENT_MSG) {
        uint8_t *message = tmos_msg_receive(task);
        if (message != NULL) {
            tmos_msg_deallocate(message);
        }
    }
    return events & ~SYS_EVENT_MSG;
}

void Ota_Init(void)
{
    OtaMetadata metadata;
    if (OtaStorage_ReadMetadata(&metadata) && metadata.installed == 0) {
        installed_crc = metadata.crc;
        installed_length = metadata.length;
    }
    ota_task = TMOS_ProcessEventRegister(process_messages);
    GATTServApp_RegisterService(attributes, GATT_NUM_ATTRS(attributes), GATT_MAX_ENCRYPT_KEY_SIZE,
                               &callbacks);
}

void Ota_Poll(void)
{
    if (!Ota_IsBusy()) {
        return;
    }
    const uint32_t now = RTC_GetCycle32k();
    if (phase == OTA_REBOOTING) {
        const uint32_t delay = commit_reported ? MS_TO_RTC(300) : MS_TO_RTC(3000);
        if (elapsed_ticks(last_activity, now) >= delay) {
            SYS_ResetExecute();
        }
        return;
    }
    if (phase != OTA_COMMITTING && !linkDB_Up(owner)) {
        phase = OTA_IDLE;
        return;
    }
    if (elapsed_ticks(last_activity, now) >= MS_TO_RTC(OTA_TIMEOUT_MS)) {
        fail(OTA_TIMEOUT_ERROR);
        return;
    }

    switch (phase) {
        case OTA_WRITING:
            if (!OtaStorage_WriteSector(OTA_STAGE_ADDRESS + persisted, sector, received - persisted)) {
                fail(OTA_FLASH_ERROR);
                return;
            }
            persisted = received;
            phase = OTA_RECEIVING;
            break;
        case OTA_VERIFYING: {
            const uint32_t remaining = length - verify_offset;
            const uint32_t count = remaining < OTA_SECTOR_SIZE ? remaining : OTA_SECTOR_SIZE;
            FLASH_ROM_READ(OTA_STAGE_ADDRESS + verify_offset, sector, count);
            verified_crc = Ota_Crc32(verified_crc, sector, count);
            verify_offset += count;
            if (verify_offset == length) {
                if (verified_crc == expected_crc) {
                    phase = OTA_READY;
                } else {
                    fail(OTA_CRC_ERROR);
                }
            }
            break;
        }
        case OTA_COMMITTING: {
            /* A successfully programmed commit marker can survive a later I/O error. */
            OtaStorage_Commit(length, expected_crc);
            OtaMetadata metadata;
            if (!OtaStorage_ReadMetadata(&metadata) || metadata.installed == 0 ||
                metadata.length != length || metadata.crc != expected_crc) {
                fail(OTA_FLASH_ERROR);
                return;
            }
            last_activity = RTC_GetCycle32k();
            phase = OTA_REBOOTING;
            break;
        }
        default:
            break;
    }
}
