#include <string.h>

#include "HAL.h"
#include "board_sensors.h"
#include "firmware_version.h"
#include "game_protocol.h"
#include "game_service.h"
#include "imu.h"
#ifdef WITH_OTA
#include "ota.h"
#endif

#define STREAM_EVENT  0x0001u
#define BATTERY_EVENT 0x0002u
#define BATTERY_RETRY_EVENT 0x0004u
#define BATTERY_PERIOD_MS 1000u
#define BATTERY_RETRY_MS 30u
#define BATTERY_MAX_RETRIES 8u
#define STREAM_STATUS_MS 200u
/* 12.5-20 ms, same window OTA uses reliably on phones and Windows. */
#define STREAM_CONN_INTERVAL_MIN 10u
#define STREAM_CONN_INTERVAL_MAX 16u

/* ATT application error code: value not allowed (same as the nRF / reference firmware). */
#define ATT_ERR_VALUE_NOT_ALLOWED 0x13u

/* 7d1a0001..0004-8f2b-4d31-9a62-4f1d96324000, little-endian on-air byte order. */
#define GAME_UUID(id) 0x00, 0x40, 0x32, 0x96, 0x1D, 0x4F, 0x62, 0x9A, 0x31, 0x4D, 0x2B, 0x8F, id, 0x00, 0x1A, 0x7D

typedef enum {
    STREAM_IDLE,
    STREAM_DEBUG,
    STREAM_GAME,
} StreamMode;

static const uint8_t service_uuid[] = {GAME_UUID(1)};
static const uint8_t data_uuid[] = {GAME_UUID(2)};
static const uint8_t control_uuid[] = {GAME_UUID(3)};
static const uint8_t status_uuid[] = {GAME_UUID(4)};
static const uint8_t battery_service_uuid[] = {0x0F, 0x18};
static const uint8_t battery_level_uuid[] = {0x19, 0x2A};
static const gattAttrType_t game_service_type = {ATT_UUID_SIZE, (uint8_t *)service_uuid};
static const gattAttrType_t battery_service_type = {ATT_BT_UUID_SIZE, (uint8_t *)battery_service_uuid};

static uint8_t data_props = GATT_PROP_NOTIFY;
static uint8_t control_props = GATT_PROP_WRITE;
static uint8_t status_props = GATT_PROP_READ | GATT_PROP_NOTIFY;
static uint8_t battery_props = GATT_PROP_READ | GATT_PROP_NOTIFY;
static uint8_t data_value, control_value, status_value;
static uint8_t battery_percent;

static gattCharCfg_t data_clients[PERIPHERAL_MAX_CONNECTION];
static gattCharCfg_t status_clients[PERIPHERAL_MAX_CONNECTION];
static gattCharCfg_t battery_clients[PERIPHERAL_MAX_CONNECTION];

static gattAttribute_t game_attributes[] = {
    {{ATT_BT_UUID_SIZE, primaryServiceUUID}, GATT_PERMIT_READ, 0, (uint8_t *)&game_service_type},
    {{ATT_BT_UUID_SIZE, characterUUID}, GATT_PERMIT_READ, 0, &data_props},
    {{ATT_UUID_SIZE, (uint8_t *)data_uuid}, GATT_PERMIT_ENCRYPT_READ, 0, &data_value},
    {{ATT_BT_UUID_SIZE, clientCharCfgUUID}, GATT_PERMIT_READ | GATT_PERMIT_ENCRYPT_WRITE, 0,
     (uint8_t *)data_clients},
    {{ATT_BT_UUID_SIZE, characterUUID}, GATT_PERMIT_READ, 0, &control_props},
    {{ATT_UUID_SIZE, (uint8_t *)control_uuid}, GATT_PERMIT_WRITE | GATT_PERMIT_ENCRYPT_WRITE, 0,
     &control_value},
    {{ATT_BT_UUID_SIZE, characterUUID}, GATT_PERMIT_READ, 0, &status_props},
    {{ATT_UUID_SIZE, (uint8_t *)status_uuid}, GATT_PERMIT_ENCRYPT_READ, 0, &status_value},
    {{ATT_BT_UUID_SIZE, clientCharCfgUUID}, GATT_PERMIT_READ | GATT_PERMIT_ENCRYPT_WRITE, 0,
     (uint8_t *)status_clients},
};
enum { ATTR_INPUT_DATA = 2, ATTR_CONTROL = 5, ATTR_STATUS = 7 };

static gattAttribute_t battery_attributes[] = {
    {{ATT_BT_UUID_SIZE, primaryServiceUUID}, GATT_PERMIT_READ, 0, (uint8_t *)&battery_service_type},
    {{ATT_BT_UUID_SIZE, characterUUID}, GATT_PERMIT_READ, 0, &battery_props},
    {{ATT_BT_UUID_SIZE, battery_level_uuid}, GATT_PERMIT_ENCRYPT_READ, 0, &battery_percent},
    {{ATT_BT_UUID_SIZE, clientCharCfgUUID}, GATT_PERMIT_READ | GATT_PERMIT_ENCRYPT_WRITE, 0,
     (uint8_t *)battery_clients},
};
enum { BATT_ATTR_LEVEL = 2, BATT_ATTR_CCCD = 3 };

static tmosTaskID game_task;
static uint16_t active_conn = GAP_CONNHANDLE_INIT;
static StreamMode stream_mode = STREAM_IDLE;
static uint8_t game_fields;
static uint8_t calibrating;
static int16_t last_error;
static GameBatteryDebug battery = {
    .sample = {.raw_code = -1, .cell_mv = -1},
    .last_good_mv = -1,
    .cccd_result = 0xFFu,
    .register_result = 0xFFu,
    .timer_result = 0xFFu,
    .notify_result = 0xFFu,
    .last_notify_failure = 0xFFu,
};
static uint32_t battery_last_good_tick;
static uint8_t battery_retries_left;
static uint8_t stream_link_requested;
static uint8_t version_reply_pending;
static uint32_t last_stream_status;
static uint16_t connection_interval;
#ifdef WITH_USB_DEBUG
static GameDebugStats debug_stats;
static GameCommandType diagnostic_mode;
#endif

static void read_interval(linkDBItem_t *link)
{
    if (link->connectionHandle == active_conn) {
        connection_interval = link->connInterval;
    }
}

static void start_input_stream(void)
{
    last_stream_status = TMOS_GetSystemClock() - MS1_TO_SYSTEM_TIME(STREAM_STATUS_MS);
#ifdef WITH_USB_DEBUG
    debug_stats = (GameDebugStats){0};
#endif
    /* Negotiate once per link. Avoid slowing down an already fast connection. */
    if (!stream_link_requested) {
        connection_interval = 0;
        linkDB_PerformFunc(read_interval);
        if (!connection_interval || connection_interval > STREAM_CONN_INTERVAL_MAX) {
            stream_link_requested = GAPRole_PeripheralConnParamUpdateReq(
                active_conn, STREAM_CONN_INTERVAL_MIN, STREAM_CONN_INTERVAL_MAX, 0, 400, game_task) == SUCCESS;
        }
    }
}

#ifdef WITH_USB_DEBUG
bool GameService_GetDebugStats(GameDebugStats *stats)
{
    if (stream_mode == STREAM_IDLE || active_conn == GAP_CONNHANDLE_INIT) {
        return false;
    }
    linkDB_PerformFunc(read_interval);
    *stats = debug_stats;
    stats->game = stream_mode == STREAM_GAME;
    stats->interval_units = connection_interval;
    stats->mtu = ATT_GetMTU(active_conn);
    return true;
}
#endif

static uint16_t interval_ms(void)
{
    return stream_mode == STREAM_DEBUG ? GAME_DEBUG_PERIOD_MS : GAME_STREAM_PERIOD_MS;
}

static uint16_t current_period_ms(void)
{
    return stream_mode == STREAM_IDLE ? GAME_IDLE_PERIOD_MS : interval_ms();
}

static uint8_t data_notify_enabled(uint16_t conn)
{
    return GATTServApp_ReadCharCfg(conn, data_clients) == GATT_CLIENT_CFG_NOTIFY;
}

static uint8_t link_is_encrypted(uint16_t conn)
{
    return conn != GAP_CONNHANDLE_INIT && linkDB_State(conn, LINK_ENCRYPTED) != 0;
}

static void format_status(uint16_t conn, uint8_t frame[GAME_STATUS_SIZE])
{
    const uint32_t uptime_ms = (uint32_t)((uint64_t)TMOS_GetSystemClock() *
                                         SYSTEM_TIME_MICROSEN / 1000u);
    const uint8_t streaming = stream_mode != STREAM_IDLE ? 1u : 0u;
    const uint8_t subscribed = conn != GAP_CONNHANDLE_INIT && data_notify_enabled(conn) ? 1u : 0u;
    const uint8_t led_mode = conn != GAP_CONNHANDLE_INIT ? 1u : 0u;
    GameProtocol_FormatStatus(frame, streaming, subscribed, current_period_ms(),
                              last_error, led_mode, uptime_ms);
}

static bStatus_t notify_bytes(uint16_t conn, uint16_t handle, const void *data, uint16_t length)
{
    if (!link_is_encrypted(conn)) {
        return ATT_ERR_INSUFFICIENT_ENCRYPT;
    }
    if (ATT_GetMTU(conn) < length + 3u) {
        return bleInvalidRange;
    }
    attHandleValueNoti_t packet = {0};
    packet.handle = handle;
    packet.len = length;
    packet.pValue = GATT_bm_alloc(conn, ATT_HANDLE_VALUE_NOTI, length, NULL, 0);
    if (packet.pValue == NULL) {
        return bleMemAllocError;
    }
    tmos_memcpy(packet.pValue, data, length);
    const bStatus_t result = GATT_Notification(conn, &packet, FALSE);
    if (result != SUCCESS) {
        GATT_bm_free((gattMsg_t *)&packet, ATT_HANDLE_VALUE_NOTI);
    }
    return result;
}

static void refresh_battery(void)
{
    battery.sample = BoardSensors_ReadBattery();
    if (battery.sample.status != BOARD_BATTERY_OK) {
        ++battery.samples_failed;
        battery.last_sample_failure = battery.sample.status;
        return;
    }
    ++battery.samples_ok;
    battery_last_good_tick = TMOS_GetSystemClock();
    battery.last_good_mv = battery.sample.cell_mv;
    battery_percent = (uint8_t)BoardSensors_BatteryPercent(battery.last_good_mv);
}

void GameService_GetBatteryDebug(GameBatteryDebug *snapshot)
{
    *snapshot = battery;
    snapshot->connection = active_conn;
    snapshot->encrypted = link_is_encrypted(active_conn);
    snapshot->cccd = active_conn == GAP_CONNHANDLE_INIT ? 0u :
                     GATTServApp_ReadCharCfg(active_conn, battery_clients);
    const uint32_t ticks = TMOS_GetSystemClock() - battery_last_good_tick;
    snapshot->last_good_age_ms = battery.last_good_mv < 0 ? UINT32_MAX :
                                 (uint32_t)((uint64_t)ticks * SYSTEM_TIME_MICROSEN / 1000u);
}

static void start_battery_timer(void)
{
    battery.timer_result = tmos_start_reload_task(game_task, BATTERY_EVENT,
                                                  MS1_TO_SYSTEM_TIME(BATTERY_PERIOD_MS));
}

static void request_battery_sample(void)
{
    if (battery.timer_result != SUCCESS) {
        start_battery_timer();
    }
    tmos_set_event(game_task, BATTERY_EVENT);
}

static void flush_version_reply(void)
{
    if (!version_reply_pending) {
        return;
    }
    const uint16_t conn = active_conn;
    if (conn == GAP_CONNHANDLE_INIT || !linkDB_Up(conn) || !data_notify_enabled(conn)) {
        return;
    }
    if (notify_bytes(conn, game_attributes[ATTR_INPUT_DATA].handle,
                     FIRMWARE_VERSION_STRING, sizeof(FIRMWARE_VERSION_STRING) - 1u) == SUCCESS) {
        version_reply_pending = FALSE;
    }
}

static uint8_t is_cccd(const gattAttribute_t *attr)
{
    return attr->type.len == ATT_BT_UUID_SIZE &&
           attr->type.uuid[0] == 0x02u && attr->type.uuid[1] == 0x29u;
}

static void restart_stream_timer(void)
{
    tmos_stop_task(game_task, STREAM_EVENT);
    tmos_start_reload_task(game_task, STREAM_EVENT, MS1_TO_SYSTEM_TIME(current_period_ms()));
    tmos_set_event(game_task, STREAM_EVENT);
}

void GameService_Stop(void)
{
    stream_mode = STREAM_IDLE;
#ifdef WITH_USB_DEBUG
    diagnostic_mode = GAME_CMD_INVALID;
#endif
    version_reply_pending = FALSE;
    calibrating = FALSE;
    last_error = 0;
    Imu_Stop();
    tmos_stop_task(game_task, STREAM_EVENT);
}

static bStatus_t read_attribute(uint16_t handle, gattAttribute_t *attr, uint8_t *value,
                                uint16_t *len, uint16_t offset, uint16_t max_len, uint8_t method)
{
    (void)method;
    if (!link_is_encrypted(handle)) {
        return ATT_ERR_INSUFFICIENT_ENCRYPT;
    }
    uint8_t frame[GAME_STATUS_SIZE];
    uint16_t size;

    if (is_cccd(attr)) {
        const uint16_t cfg = GATTServApp_ReadCharCfg(handle, (gattCharCfg_t *)attr->pValue);
        frame[0] = LO_UINT16(cfg);
        frame[1] = HI_UINT16(cfg);
        size = 2u;
    } else if (attr == &game_attributes[ATTR_STATUS]) {
        format_status(handle, frame);
        size = sizeof(frame);
    } else if (attr == &battery_attributes[BATT_ATTR_LEVEL]) {
        if (battery.last_good_mv < 0) {
            return ATT_ERR_UNLIKELY;
        }
        frame[0] = battery_percent;
        size = 1u;
    } else {
        return ATT_ERR_READ_NOT_PERMITTED;
    }

    if (offset > size) {
        return ATT_ERR_INVALID_OFFSET;
    }
    *len = size - offset < max_len ? (uint16_t)(size - offset) : max_len;
    tmos_memcpy(value, frame + offset, *len);
    return SUCCESS;
}

static bStatus_t write_attribute(uint16_t handle, gattAttribute_t *attr, uint8_t *value,
                                 uint16_t len, uint16_t offset, uint8_t method)
{
    (void)method;
    if (!link_is_encrypted(handle)) {
        if (attr == &battery_attributes[BATT_ATTR_CCCD]) {
            battery.cccd_result = ATT_ERR_INSUFFICIENT_ENCRYPT;
        }
        return ATT_ERR_INSUFFICIENT_ENCRYPT;
    }
    if (is_cccd(attr)) {
        const bStatus_t result = GATTServApp_ProcessCCCWriteReq(handle, attr, value, len, offset,
                                                                GATT_CLIENT_CFG_NOTIFY);
        if (attr == &battery_attributes[BATT_ATTR_CCCD]) {
            battery.cccd_result = result;
            if (result == SUCCESS) {
                if (active_conn == GAP_CONNHANDLE_INIT) {
                    active_conn = handle;
                }
                battery_retries_left = 0u;
                if (GATTServApp_ReadCharCfg(handle, battery_clients) == GATT_CLIENT_CFG_NOTIFY) {
                    request_battery_sample();
                }
            }
        }
        return result;
    }
    if (attr != &game_attributes[ATTR_CONTROL]) {
        return ATT_ERR_WRITE_NOT_PERMITTED;
    }
    if (offset != 0u || len == 0u) {
        return ATT_ERR_INVALID_OFFSET;
    }
#ifdef WITH_OTA
    if (Ota_IsBusy()) {
        return ATT_ERR_WRITE_NOT_PERMITTED;
    }
#endif

    const GameCommand cmd = GameProtocol_ParseCommand(value, len);
    if (cmd.type == GAME_CMD_VER) {
        if (active_conn == GAP_CONNHANDLE_INIT) {
            active_conn = handle;
        }
        /* Query only: keep the current stream/calibration untouched and notify on Input Data. */
        version_reply_pending = TRUE;
        flush_version_reply();
        if (version_reply_pending) {
            restart_stream_timer();
        }
        return SUCCESS;
    }
    uint8_t start_calibration = FALSE;
    switch (cmd.type) {
#ifdef WITH_USB_DEBUG
        case GAME_CMD_DIAG_IMU:
        case GAME_CMD_DIAG_TX:
#endif
        case GAME_CMD_GAME:
            game_fields = cmd.fields;
            stream_mode = STREAM_GAME;
            break;
        case GAME_CMD_DEBUG:
            game_fields = GAME_FIELD_ALL;
            stream_mode = STREAM_DEBUG;
            request_battery_sample();
            break;
        case GAME_CMD_STD:
            start_calibration = TRUE;
            stream_mode = STREAM_IDLE;
            break;
        case GAME_CMD_EXIT:
            stream_mode = STREAM_IDLE;
            break;
        default:
            return ATT_ERR_VALUE_NOT_ALLOWED;
    }

    uint8_t run_imu = (game_fields & GAME_FIELD_ANGLES) != 0u;
#ifdef WITH_USB_DEBUG
    diagnostic_mode = cmd.type;
    if (diagnostic_mode == GAME_CMD_DIAG_IMU || diagnostic_mode == GAME_CMD_DIAG_TX) {
        run_imu = diagnostic_mode == GAME_CMD_DIAG_IMU;
    }
#endif
    if (active_conn == GAP_CONNHANDLE_INIT) {
        active_conn = handle;
    }
    if (stream_mode != STREAM_IDLE) {
        start_input_stream();
    }
    if (calibrating || Imu_HasFailed()) {
        Imu_Stop();
    }
    calibrating = start_calibration;
    if (calibrating) {
        Imu_Calibrate();
    } else if (stream_mode != STREAM_IDLE && run_imu) {
        Imu_Start();
    } else {
        Imu_Stop();
    }
    last_error = 0;
    restart_stream_timer();
    return SUCCESS;
}

static gattServiceCBs_t game_callbacks = {
    .pfnReadAttrCB = read_attribute,
    .pfnWriteAttrCB = write_attribute,
};

static void link_changed(uint16_t handle, uint8_t change)
{
    if (change == LINKDB_STATUS_UPDATE_NEW ||
        (change == LINKDB_STATUS_UPDATE_STATEFLAGS && linkDB_Up(handle))) {
        if (active_conn == GAP_CONNHANDLE_INIT) {
            active_conn = handle;
            battery.cccd_result = 0xFFu;
            battery.notify_result = 0xFFu;
        }
        return;
    }
    if (change == LINKDB_STATUS_UPDATE_REMOVED ||
        (change == LINKDB_STATUS_UPDATE_STATEFLAGS && !linkDB_Up(handle))) {
        GATTServApp_InitCharCfg(handle, data_clients);
        GATTServApp_InitCharCfg(handle, status_clients);
        GATTServApp_InitCharCfg(handle, battery_clients);
        if (handle == active_conn) {
            active_conn = GAP_CONNHANDLE_INIT;
            battery_retries_left = 0u;
            stream_link_requested = FALSE;
            GameService_Stop();
        }
    }
}

static void notify_input(uint16_t conn)
{
    int16_t values[4] = {0};
    uint8_t tilt_valid = FALSE;
    uint8_t wants_tilt = (game_fields & GAME_FIELD_ANGLES) != 0u;
#ifdef WITH_USB_DEBUG
    if (diagnostic_mode == GAME_CMD_DIAG_TX) {
        /* Match the angles in the Windows reproduction, with SPI and fusion off. */
        values[2] = -500;
        values[3] = -100;
        wants_tilt = FALSE;
    } else if (diagnostic_mode == GAME_CMD_DIAG_IMU) {
        /* Run the same acquisition/fusion/angle calculation, transmit pressure only. */
        wants_tilt = TRUE;
    }
#endif
    if (wants_tilt) {
        const uint8_t imu_failed = Imu_HasFailed();
        tilt_valid = !imu_failed && Imu_GetTilt(&values[2], &values[3]);
        last_error = imu_failed ? -19 : (tilt_valid ? 0 : -61); /* ENODEV / ENODATA */
        if (!tilt_valid) {
#ifdef WITH_USB_DEBUG
            ++debug_stats.tilt_unavailable;
#endif
            if (!(game_fields & (GAME_FIELD_PRESSURE1 | GAME_FIELD_PRESSURE2))) {
                return;
            }
            values[2] = GAME_INVALID_PITCH_CENTIDEG;
            values[3] = GAME_INVALID_ROLL_CENTIDEG;
        }
    }
    if (game_fields & GAME_FIELD_PRESSURE1) {
        values[0] = BoardSensors_ReadPressure1Mn();
        if (values[0] < 0) {
#ifdef WITH_USB_DEBUG
            ++debug_stats.pressure_failures;
#endif
            return;
        }
    }
    if (game_fields & GAME_FIELD_PRESSURE2) {
        const int pressure = BoardSensors_ReadPressure2Mn();
        if (pressure < 0) {
#ifdef WITH_USB_DEBUG
            ++debug_stats.pressure_failures;
#endif
            return;
        }
        values[1] = (int16_t)pressure;
    }

    uint8_t frame[64];
    uint16_t length;
    if (stream_mode == STREAM_DEBUG) {
        const int32_t bias = tilt_valid ? Imu_GetGyroBiasXMdps() : 0;
        length = GameProtocol_FormatDebugText(values, battery.sample.cell_mv, bias, (char *)frame, sizeof(frame));
    } else {
        length = GameProtocol_FormatGameFrame(values, game_fields, frame, sizeof(frame));
    }
    const bStatus_t result = length ?
        notify_bytes(conn, game_attributes[ATTR_INPUT_DATA].handle, frame, length) : INVALIDPARAMETER;
#ifdef WITH_USB_DEBUG
    if (result == SUCCESS) {
        ++debug_stats.queued;
    } else {
        ++debug_stats.dropped;
        debug_stats.last_tx_error = result;
    }
#else
    (void)result;
#endif
}

static void tick_stream(void)
{
    uint16_t conn = active_conn;
    if (conn == GAP_CONNHANDLE_INIT || !linkDB_Up(conn) || !link_is_encrypted(conn)) {
        return;
    }
#ifdef WITH_OTA
    if (Ota_IsBusy()) {
        return;
    }
#endif

    if (calibrating) {
        const ImuCalibrationResult result = Imu_TakeCalibrationResult();
        if (result != IMU_CAL_PENDING) {
            switch (result) {
                case IMU_CAL_MOVING:      last_error = -11; break; /* EAGAIN */
                case IMU_CAL_FLASH:       last_error = -5;  break; /* EIO */
                case IMU_CAL_UNAVAILABLE: last_error = -19; break; /* ENODEV */
                default:                  last_error = 0;   break;
            }
            calibrating = FALSE;
            Imu_Stop();
        }
    } else if (stream_mode != STREAM_IDLE && (game_fields & GAME_FIELD_ANGLES) &&
               Imu_HasFailed()) {
        last_error = -19;
    }

    flush_version_reply();

    if (stream_mode != STREAM_IDLE && data_notify_enabled(conn)) {
#ifdef WITH_USB_DEBUG
        ++debug_stats.ticks;
#endif
        notify_input(conn);
    }

    if (GATTServApp_ReadCharCfg(conn, status_clients) == GATT_CLIENT_CFG_NOTIFY) {
        const uint32_t now = TMOS_GetSystemClock();
        if (stream_mode != STREAM_IDLE &&
            now - last_stream_status < MS1_TO_SYSTEM_TIME(STREAM_STATUS_MS)) {
            return;
        }
        uint8_t frame[GAME_STATUS_SIZE];
        format_status(conn, frame);
        if (notify_bytes(conn, game_attributes[ATTR_STATUS].handle, frame, sizeof(frame)) == SUCCESS) {
            last_stream_status = now;
        }
    }
}

static uint8_t battery_notify_enabled(uint16_t conn)
{
    return link_is_encrypted(conn) && linkDB_Up(conn) &&
           GATTServApp_ReadCharCfg(conn, battery_clients) == GATT_CLIENT_CFG_NOTIFY;
}

static void send_battery_notification(void)
{
    const uint16_t conn = active_conn;
    if (!battery_notify_enabled(conn) || battery.sample.status != BOARD_BATTERY_OK) {
        battery_retries_left = 0u;
        return;
    }
    battery.notify_result = notify_bytes(conn, battery_attributes[BATT_ATTR_LEVEL].handle,
                                         &battery_percent, 1u);
    if (battery.notify_result == SUCCESS) {
        ++battery.notifications_queued;
        battery_retries_left = 0u;
        return;
    }
    ++battery.notifications_failed;
    battery.last_notify_failure = battery.notify_result;
    /* CH58x also returns blePending during concurrent IMU and game streaming. */
    if (battery_retries_left && (battery.notify_result == blePending || battery.notify_result == MSG_BUFFER_NOT_AVAIL ||
        battery.notify_result == bleMemAllocError || battery.notify_result == bleNoResources)) {
        if (tmos_start_task(game_task, BATTERY_RETRY_EVENT, MS1_TO_SYSTEM_TIME(BATTERY_RETRY_MS))) {
            return;
        }
        ++battery.retry_timer_failed;
    }
    battery_retries_left = 0u;
}

static void tick_battery(void)
{
    const uint16_t conn = active_conn;
    const uint8_t notify = battery_notify_enabled(conn);
    const uint8_t debug = stream_mode == STREAM_DEBUG && link_is_encrypted(conn) && linkDB_Up(conn);
    ++battery.ticks;
    /* Command-driven sampling: keep the ADC off unless battery data is consumed. */
    if (notify || debug) {
        refresh_battery();
    }
    if (notify && battery.sample.status == BOARD_BATTERY_OK) {
        battery_retries_left = BATTERY_MAX_RETRIES;
        send_battery_notification();
    }
}

static tmosEvents process_event(tmosTaskID task, tmosEvents events)
{
    (void)task;
    if (events & SYS_EVENT_MSG) {
        uint8_t *message = tmos_msg_receive(game_task);
        if (message != NULL) {
            tmos_msg_deallocate(message);
        }
        return events ^ SYS_EVENT_MSG;
    }
    if (events & BATTERY_EVENT) {
        tmos_stop_task(game_task, BATTERY_RETRY_EVENT);
        battery_retries_left = 0u;
        tick_battery();
        return events & ~(BATTERY_EVENT | BATTERY_RETRY_EVENT);
    }
    if (events & BATTERY_RETRY_EVENT) {
        if (battery_retries_left) {
            --battery_retries_left;
            send_battery_notification();
        }
        return events ^ BATTERY_RETRY_EVENT;
    }
    if (events & STREAM_EVENT) {
        tick_stream();
        return events ^ STREAM_EVENT;
    }
    return 0u;
}

void GameService_Init(void)
{
    game_task = TMOS_ProcessEventRegister(process_event);
    GATTServApp_InitCharCfg(INVALID_CONNHANDLE, data_clients);
    GATTServApp_InitCharCfg(INVALID_CONNHANDLE, status_clients);
    GATTServApp_InitCharCfg(INVALID_CONNHANDLE, battery_clients);
    linkDB_Register(link_changed);
    GATTServApp_RegisterService(game_attributes, GATT_NUM_ATTRS(game_attributes),
                                GATT_MAX_ENCRYPT_KEY_SIZE, &game_callbacks);
    battery.register_result = GATTServApp_RegisterService(battery_attributes, GATT_NUM_ATTRS(battery_attributes),
                                                          GATT_MAX_ENCRYPT_KEY_SIZE, &game_callbacks);
    start_battery_timer();
}
