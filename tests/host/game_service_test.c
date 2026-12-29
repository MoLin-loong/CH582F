/* Drive the real service callbacks with a fake link, clock, sensors and TX queue. */
#include <assert.h>
#include <stdio.h>
#include "../../modules/game_service/game_service.c"

const uint8_t primaryServiceUUID[] = {0, 0x28};
const uint8_t characterUUID[] = {3, 0x28};
const uint8_t clientCharCfgUUID[] = {2, 0x29};
static uint32_t clock_ticks, period;
static int interval = 40, requests, input_count, status_count, frees;
static int encrypted = 1, subscribed = 1, ready = 1, imu_running, failed, busy, blocked;
static int p1 = 0x1234, p2 = 0x5678;
static uint8_t packet[64];
static unsigned length;

uint32_t TMOS_GetSystemClock(void) { return clock_ticks; }
uint8_t Ota_IsBusy(void) { return busy; }
uint8_t linkDB_State(uint16_t h, uint8_t state) { return state == LINK_CONNECTED || encrypted; }
uint16_t ATT_GetMTU(uint16_t h) { return 247; }
void linkDB_PerformFunc(pfnPerformFuncCB_t fn)
{
    linkDBItem_t link = {.connectionHandle = 1, .connInterval = interval};
    fn(&link);
}
bStatus_t GAPRole_PeripheralConnParamUpdateReq(uint16_t h, uint16_t min, uint16_t max,
                                             uint16_t latency, uint16_t timeout, uint8_t task)
{
    assert(h == 1 && min == 10 && max == 16 && latency == 0);
    ++requests;
    return SUCCESS;
}
void Imu_Start(void) { imu_running = 1; }
void Imu_Stop(void) { imu_running = failed = 0; }
void Imu_Calibrate(void) { Imu_Start(); }
ImuCalibrationResult Imu_TakeCalibrationResult(void) { return IMU_CAL_PENDING; }
bool Imu_HasFailed(void) { return failed; }
int32_t Imu_GetGyroBiasXMdps(void) { return -5; }
bool Imu_GetTilt(int16_t *pitch, int16_t *roll)
{
    assert(imu_running);
    *pitch = -2;
    *roll = 0x1020;
    return ready && !failed;
}
int16_t BoardSensors_ReadPressure1Mn(void) { return p1; }
int BoardSensors_ReadPressure2Mn(void) { return p2; }
int BoardSensors_ReadBatteryMv(void) { return 4100; }
unsigned BoardSensors_BatteryPercent(int mv) { return 90; }

void tmos_memcpy(void *dst, const void *src, uint32_t n) { memcpy(dst, src, n); }
bStatus_t tmos_stop_task(tmosTaskID t, tmosEvents e) { period = 0; return SUCCESS; }
bStatus_t tmos_start_reload_task(tmosTaskID t, tmosEvents e, tmosTimer n)
{
    if (e == STREAM_EVENT) period = n;
    return SUCCESS;
}
bStatus_t tmos_set_event(tmosTaskID t, tmosEvents e) { return SUCCESS; }
uint8_t *tmos_msg_receive(tmosTaskID t) { return NULL; }
bStatus_t tmos_msg_deallocate(uint8_t *msg) { return SUCCESS; }
tmosTaskID TMOS_ProcessEventRegister(pTaskEventHandlerFn f) { return 1; }
uint8_t linkDB_Register(pfnLinkDBCB_t f) { return SUCCESS; }
bStatus_t GATTServApp_RegisterService(gattAttribute_t *a, uint16_t n, uint8_t size, gattServiceCBs_t *cb)
{ return SUCCESS; }
void GATTServApp_InitCharCfg(uint16_t h, gattCharCfg_t *cfg)
{
    if (cfg == data_clients) subscribed = 0;
}
uint16_t GATTServApp_ReadCharCfg(uint16_t h, gattCharCfg_t *cfg)
{ return cfg == data_clients ? subscribed : 1; }
bStatus_t GATTServApp_ProcessCCCWriteReq(uint16_t h, gattAttribute_t *a, uint8_t *v,
                                        uint16_t len, uint16_t off, uint16_t valid)
{ return SUCCESS; }
static uint8_t tx[64];
void *GATT_bm_alloc(uint16_t h, uint8_t op, uint16_t size, uint16_t *actual, uint8_t flag)
{ assert(size <= sizeof(tx)); return tx; }
void GATT_bm_free(gattMsg_t *msg, uint8_t op) { ++frees; }
bStatus_t GATT_Notification(uint16_t h, attHandleValueNoti_t *n, uint8_t auth)
{
    assert(h == 1 && encrypted);
    if (n->handle == ATTR_STATUS) {
        assert(n->len == GAME_STATUS_SIZE);
        ++status_count;
    } else {
        assert(n->handle == ATTR_INPUT_DATA && subscribed);
        if (blocked) return 1;
        ++input_count;
        length = n->len;
        memcpy(packet, n->pValue, length);
    }
    return SUCCESS;
}

static int command(const char *text)
{
    return write_attribute(1, &game_attributes[ATTR_CONTROL], (uint8_t *)text,
                           strlen(text), 0, ATT_WRITE_REQ);
}

int main(void)
{
    game_attributes[ATTR_INPUT_DATA].handle = ATTR_INPUT_DATA;
    game_attributes[ATTR_STATUS].handle = ATTR_STATUS;
    link_changed(1, LINKDB_STATUS_UPDATE_NEW);
    encrypted = 0;
    assert(command("game") == ATT_ERR_INSUFFICIENT_ENCRYPT);
    encrypted = 1;
    assert(command("game") == SUCCESS && period == 16 && !imu_running && requests == 1);
    for (int i = 0; i < 1000; ++i, clock_ticks += period) tick_stream();
    assert(input_count == 1000 && status_count == 50);
    assert(length == 2 && packet[0] == 0x34 && packet[1] == 0x12);
    assert(command("game0") == 0x13 && command("game16") == 0x13 && command("game1\n") == 0x13);
    const uint8_t fields[] = {0x34,0x12, 0x78,0x56, 0xfe,0xff, 0x20,0x10};
    for (unsigned mask = 1; mask <= 15; ++mask) {
        char cmd[8];
        snprintf(cmd, sizeof(cmd), "game%u", mask);
        assert(command(cmd) == SUCCESS && imu_running == !!(mask & 12));
        int before = input_count;
        tick_stream();
        assert(input_count == before + 1);
        unsigned offset = 0;
        for (unsigned bit = 0; bit < 4; ++bit) {
            if (mask & (1u << bit)) {
                assert(!memcmp(packet + offset, fields + 2*bit, 2));
                offset += 2;
            }
        }
        assert(length == offset);
    }
    int before = input_count;
    ready = 0; tick_stream();
    ready = 1; p2 = -1; tick_stream();
    p2 = 0; subscribed = 0; tick_stream();
    subscribed = 1; busy = 1; tick_stream();
    assert(command("game") == ATT_ERR_WRITE_NOT_PERMITTED);
    busy = 0; blocked = 1; tick_stream();
    assert(input_count == before && frees == 1);
    blocked = 0; failed = 1; tick_stream();
    assert(input_count == before && last_error == -19);
    assert(command("debug") == SUCCESS && period == 19 && requests == 1);
    tick_stream();
    const char expected[] = "(-0.02,+41.28,4660,0,0.00,-0.005)";
    assert(input_count == before + 1 && length == sizeof(expected) - 1);
    assert(!memcmp(packet, expected, length));
    assert(command("exit") == SUCCESS && !imu_running);
    tick_stream();
    assert(input_count == before + 1);
    assert(command("game12") == SUCCESS);
    link_changed(1, LINKDB_STATUS_UPDATE_REMOVED);
    assert(!period && !imu_running && !subscribed);
    interval = 6;
    link_changed(1, LINKDB_STATUS_UPDATE_NEW);
    assert(command("game") == SUCCESS && requests == 1);
    puts("PASS: game + all masks, 1000 inputs / 50 status in 10 simulated seconds, errors and disconnect");
}
