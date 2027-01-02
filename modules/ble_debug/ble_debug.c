#include "HAL.h"
#include "ble_debug.h"
#include "firmware_version.h"

#define START_EVENT 0x0001u
#define NOTIFY_EVENT 0x0002u
#define DEVICE_NAME_BYTES 'A', 'I', ' ', 'R', 'e', 'f', 'a', 'c', 'e'
#define FIRMWARE_REVISION FIRMWARE_VERSION_MAJOR, FIRMWARE_VERSION_MINOR, FIRMWARE_VERSION_PATCH
#define DEBUG_SERVICE_UUID 0x01, 0x00, 0xdd, 0xef, 0x63, 0xcd, 0x1b, 0xb4, \
                           0x7e, 0x47, 0xda, 0x0a, 0x9c, 0x01, 0x93, 0x6d
#define STATUS_CAPACITY (sizeof("wake=unknown hall=1\nvib=1 idle_ms=65535\n" \
                                "edges=4294967295\npair=255 status=255\nlast_drop=255\n") - 1u)
#define STATUS_DETAIL_CAPACITY 272u

static uint8_t advertising_data[] = {
    2, GAP_ADTYPE_FLAGS, GAP_ADTYPE_FLAGS_GENERAL | GAP_ADTYPE_FLAGS_BREDR_NOT_SUPPORTED,
    10, GAP_ADTYPE_LOCAL_NAME_COMPLETE, DEVICE_NAME_BYTES,
};
static uint8_t scan_response[] = {
#ifdef WITH_OTA
    20, GAP_ADTYPE_SERVICE_DATA_128BIT, DEBUG_SERVICE_UUID, FIRMWARE_REVISION,
#else
    17, GAP_ADTYPE_128BIT_COMPLETE, DEBUG_SERVICE_UUID,
#endif
};
static uint8_t device_name[GAP_DEVICE_NAME_LEN] = {DEVICE_NAME_BYTES};

static const uint8_t service_uuid[] = {DEBUG_SERVICE_UUID};
static const uint8_t status_uuid[] = {0x02, 0x00, 0xdd, 0xef, 0x63, 0xcd, 0x1b, 0xb4,
                                      0x7e, 0x47, 0xda, 0x0a, 0x9c, 0x01, 0x93, 0x6d};
static const gattAttrType_t debug_service = {ATT_UUID_SIZE, service_uuid};
static uint8_t status_properties = GATT_PROP_READ | GATT_PROP_NOTIFY;
static char status_value[STATUS_CAPACITY + STATUS_DETAIL_CAPACITY];
static uint16_t status_length;
static gattCharCfg_t status_clients[PERIPHERAL_MAX_CONNECTION];
static gattAttribute_t attributes[] = {
    {{ATT_BT_UUID_SIZE, primaryServiceUUID}, GATT_PERMIT_READ, 0, (uint8_t *)&debug_service},
    {{ATT_BT_UUID_SIZE, characterUUID}, GATT_PERMIT_READ, 0, &status_properties},
    {{ATT_UUID_SIZE, status_uuid}, GATT_PERMIT_ENCRYPT_READ, 0, (uint8_t *)status_value},
    {{ATT_BT_UUID_SIZE, clientCharCfgUUID}, GATT_PERMIT_READ | GATT_PERMIT_ENCRYPT_WRITE, 0,
     (uint8_t *)status_clients},
};

static tmosTaskID debug_task;
static uint16_t connection = INVALID_CONNHANDLE;
static uint8_t pairing_state = 0xFF;
static uint8_t pairing_status = 0xFF;
static uint8_t last_disconnect_reason;
static BleDebugSampleReader read_sample;
static BleDebugDetailFormatter format_status_detail;
static BleDebugLinkState link_state;
static uint8_t advertising_enabled;
static uint8_t hall_quiesce;
static uint8_t terminate_requested;

uint8_t BleDebug_GetLastDisconnectReason(void)
{
    return last_disconnect_reason;
}

static uint8_t write_descriptor(uint16_t handle, gattAttribute_t *attr, uint8_t *value,
                                uint16_t length, uint16_t offset, uint8_t method)
{
    (void)method;
    if (attr != &attributes[3]) {
        return ATT_ERR_WRITE_NOT_PERMITTED;
    }
    return GATTServApp_ProcessCCCWriteReq(handle, attr, value, length, offset, GATT_CLIENT_CFG_NOTIFY);
}

static char *append_text(char *output, const char *text)
{
    while (*text) {
        *output++ = *text++;
    }
    return output;
}

static char *append_number(char *output, const char *label, uint32_t number)
{
    char digits[10];
    uint8_t count = 0;
    output = append_text(output, label);
    do {
        digits[count++] = '0' + number % 10u;
        number /= 10u;
    } while (number);
    while (count) {
        *output++ = digits[--count];
    }
    return output;
}

static uint16_t make_status(char *value)
{
    static const char *const wake_names[] = {"poweron", "magnet", "motion"};
    const BleDebugSample sample = read_sample();
    const char *wake = sample.wake_reason < sizeof(wake_names) / sizeof(wake_names[0]) ?
                       wake_names[sample.wake_reason] : "unknown";
    char *output = append_text(value, "wake=");
    output = append_text(output, wake);
    output = append_number(output, " hall=", sample.hall_high != 0);
    output = append_number(output, "\nvib=", sample.motion_high != 0);
    output = append_number(output, " idle_ms=", sample.quiet_ms);
    output = append_number(output, "\nedges=", sample.motion_edges);
    output = append_number(output, "\npair=", pairing_state);
    output = append_number(output, " status=", pairing_status);
    output = append_number(output, "\nlast_drop=", last_disconnect_reason);
    *output++ = '\n';
    return (uint16_t)(output - value);
}

static uint8_t read_attribute(uint16_t handle, gattAttribute_t *attr, uint8_t *value,
                              uint16_t *length, uint16_t offset, uint16_t max_length, uint8_t method)
{
    (void)method;
    if (attr == &attributes[2]) {
        if (offset == 0) {
            status_length = make_status(status_value);
            if (format_status_detail != NULL) {
                status_length += format_status_detail(status_value + status_length,
                                                       sizeof(status_value) - status_length);
            }
        }
        if (offset > status_length) {
            return ATT_ERR_INVALID_OFFSET;
        }
        *length = status_length - offset;
        if (*length > max_length) {
            *length = max_length;
        }
        tmos_memcpy(value, status_value + offset, *length);
        return SUCCESS;
    }
    if (offset) {
        return ATT_ERR_INVALID_OFFSET;
    }
    if (attr == &attributes[3] && max_length >= 2) {
        const uint16_t configuration = GATTServApp_ReadCharCfg(handle, status_clients);
        value[0] = LO_UINT16(configuration);
        value[1] = HI_UINT16(configuration);
        *length = 2;
        return SUCCESS;
    }
    return ATT_ERR_READ_NOT_PERMITTED;
}

static gattServiceCBs_t service_callbacks = {
    .pfnReadAttrCB = read_attribute,
    .pfnWriteAttrCB = write_descriptor,
};

static uint8_t notify_text(const char *value, uint16_t length)
{
    attHandleValueNoti_t notification = {
        .handle = attributes[2].handle,
        .len = length,
        .pValue = GATT_bm_alloc(connection, ATT_HANDLE_VALUE_NOTI, length, NULL, 0),
    };
    if (notification.pValue == NULL) {
        return FALSE;
    }
    tmos_memcpy(notification.pValue, value, length);
    if (GATT_Notification(connection, &notification, FALSE) == SUCCESS) {
        return TRUE;
    }
    GATT_bm_free((gattMsg_t *)&notification, ATT_HANDLE_VALUE_NOTI);
    return FALSE;
}

static void send_status(void)
{
    if (!linkDB_State(connection, LINK_ENCRYPTED) ||
        !(GATTServApp_ReadCharCfg(connection, status_clients) & GATT_CLIENT_CFG_NOTIFY)) {
        return;
    }
    char text[STATUS_CAPACITY];
    const uint16_t length = make_status(text);
    const uint16_t limit = ATT_GetMTU(connection) - 3u;
    for (uint16_t offset = 0; offset < length;) {
        uint16_t end = length;
        if (length - offset > limit) {
            /* Each complete status line fits in the 20-byte default ATT payload. */
            end = offset;
            while (end < length && text[end++] != '\n') {
            }
        }
        if (!notify_text(text + offset, end - offset)) {
            return;
        }
        offset = end;
    }
}

static void pairing_changed(uint16_t handle, uint8_t state, uint8_t status)
{
    if (handle == connection) {
        pairing_state = state;
        pairing_status = status;
    }
}

static void role_changed(gapRole_States_t state, gapRoleEvent_t *event)
{
    const gapRole_States_t advertising_state = state & GAPROLE_STATE_ADV_MASK;
    switch (advertising_state) {
        case GAPROLE_ADVERTISING:
            link_state = BLE_DEBUG_ADVERTISING;
            break;
        case GAPROLE_CONNECTED:
        case GAPROLE_CONNECTED_ADV:
            link_state = BLE_DEBUG_CONNECTED;
            break;
        default:
            link_state = BLE_DEBUG_INACTIVE;
            break;
    }
    if (event == NULL) {
        return;
    }
    if (event->gap.opcode == GAP_LINK_ESTABLISHED_EVENT &&
        event->gap.hdr.status == SUCCESS && link_state == BLE_DEBUG_CONNECTED) {
        connection = event->linkCmpl.connectionHandle;
        tmos_start_task(debug_task, NOTIFY_EVENT, MS1_TO_SYSTEM_TIME(1000));
    }
    if (event->gap.opcode == GAP_LINK_TERMINATED_EVENT &&
        event->linkTerminate.connectionHandle == connection) {
        last_disconnect_reason = event->linkTerminate.reason;
        GATTServApp_InitCharCfg(connection, status_clients);
        connection = INVALID_CONNHANDLE;
        status_length = 0;
        pairing_state = 0xFF;
        pairing_status = 0xFF;
        tmos_stop_task(debug_task, NOTIFY_EVENT);
        terminate_requested = FALSE;
        advertising_enabled = FALSE;
        if (!hall_quiesce) {
            BleDebug_StartAdvertising();
        }
    }
}

BleDebugLinkState BleDebug_GetLinkState(void)
{
    return link_state;
}

uint8_t BleDebug_IsLinkEncrypted(void)
{
    return connection != INVALID_CONNHANDLE && linkDB_State(connection, LINK_ENCRYPTED) != 0;
}

static uint8_t set_advertising(uint8_t enabled)
{
    if (advertising_enabled != enabled) {
        if (GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED, sizeof(enabled), &enabled) != SUCCESS) {
            return FALSE;
        }
        advertising_enabled = enabled;
    }
    return TRUE;
}

uint8_t BleDebug_StopAdvertising(void)
{
    return connection == INVALID_CONNHANDLE && set_advertising(FALSE) &&
           link_state == BLE_DEBUG_INACTIVE;
}

void BleDebug_StartAdvertising(void)
{
    hall_quiesce = FALSE;
    set_advertising(TRUE);
}

void BleDebug_PrepareForHall(void)
{
    hall_quiesce = TRUE;
    set_advertising(FALSE);
    if (connection != INVALID_CONNHANDLE && !terminate_requested &&
        GAPRole_TerminateLink(connection) == SUCCESS) {
        terminate_requested = TRUE;
    }
}

static gapBondCBs_t bond_callbacks = {.pairStateCB = pairing_changed};
static gapRolesCBs_t role_callbacks = {.pfnStateChange = role_changed};

static tmosEvents process_event(tmosTaskID task, tmosEvents events)
{
    if (events & SYS_EVENT_MSG) {
        uint8_t *message = tmos_msg_receive(task);
        if (message != NULL) {
            tmos_msg_deallocate(message);
        }
        return events ^ SYS_EVENT_MSG;
    }
    if (events & START_EVENT) {
        GAPRole_PeripheralStartDevice(task, &bond_callbacks, &role_callbacks);
        return events ^ START_EVENT;
    }
    if (events & NOTIFY_EVENT) {
        if (connection != INVALID_CONNHANDLE) {
            send_status();
            tmos_start_task(task, NOTIFY_EVENT, MS1_TO_SYSTEM_TIME(1000));
        }
        return events ^ NOTIFY_EVENT;
    }
    return 0;
}

void BleDebug_Init(BleDebugSampleReader sample_reader, BleDebugDetailFormatter format_detail)
{
    uint8_t enabled = TRUE;
    /* The central controls pairing, including when accessing an encrypted attribute. */
    uint8_t pairing_mode = GAPBOND_PAIRING_MODE_WAIT_FOR_REQ;
    uint8_t io_capability = GAPBOND_IO_CAP_NO_INPUT_NO_OUTPUT;
    uint8_t mitm = FALSE;
    uint8_t advertising_type = GAP_ADTYPE_ADV_IND;
    uint8_t filter = GAP_FILTER_POLICY_ALL;

    read_sample = sample_reader;
    format_status_detail = format_detail;
    debug_task = TMOS_ProcessEventRegister(process_event);
    GAPRole_SetParameter(GAPROLE_ADV_EVENT_TYPE, sizeof(advertising_type), &advertising_type);
    GAPRole_SetParameter(GAPROLE_ADV_FILTER_POLICY, sizeof(filter), &filter);
    BleDebug_StartAdvertising();
    GAPRole_SetParameter(GAPROLE_ADVERT_DATA, sizeof(advertising_data), advertising_data);
    GAPRole_SetParameter(GAPROLE_SCAN_RSP_DATA, sizeof(scan_response), scan_response);
    GAP_SetParamValue(TGAP_DISC_ADV_INT_MIN, 160);
    GAP_SetParamValue(TGAP_DISC_ADV_INT_MAX, 160);

    GAPBondMgr_SetParameter(GAPBOND_PERI_PAIRING_MODE, sizeof(pairing_mode), &pairing_mode);
    GAPBondMgr_SetParameter(GAPBOND_PERI_IO_CAPABILITIES, sizeof(io_capability), &io_capability);
    GAPBondMgr_SetParameter(GAPBOND_PERI_MITM_PROTECTION, sizeof(mitm), &mitm);
    GAPBondMgr_SetParameter(GAPBOND_PERI_BONDING_ENABLED, sizeof(enabled), &enabled);

    GGS_AddService(GATT_ALL_SERVICES);
    GATTServApp_AddService(GATT_ALL_SERVICES);
    GGS_SetParameter(GGS_DEVICE_NAME_ATT, sizeof(device_name), device_name);
    GATTServApp_InitCharCfg(INVALID_CONNHANDLE, status_clients);
    GATTServApp_RegisterService(attributes, GATT_NUM_ATTRS(attributes), GATT_MAX_ENCRYPT_KEY_SIZE,
                               &service_callbacks);
    tmos_set_event(debug_task, START_EVENT);
}
