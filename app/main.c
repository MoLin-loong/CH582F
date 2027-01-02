#include "HAL.h"
#include <stdio.h>
#include "board_sensors.h"
#include "ble_debug.h"
#include "game_service.h"
#include "imu.h"
#include "power.h"
#include "status_led.h"
#ifdef WITH_OTA
#include "ota.h"
#endif
#ifdef WITH_USB_DEBUG
#include "usb_debug.h"
#endif

__attribute__((aligned(4))) uint32_t MEM_BUF[BLE_MEMHEAP_SIZE / 4];

static const StatusLedMode led_modes[] = {
    [BLE_DEBUG_INACTIVE] = STATUS_LED_OFF,
    [BLE_DEBUG_ADVERTISING] = STATUS_LED_BLINKING,
    /* Keep blinking while a link is up but pairing/encryption is still in progress. */
    [BLE_DEBUG_CONNECTED] = STATUS_LED_BLINKING,
};

/* The LED only goes dark once the link is fully paired (encrypted). */
static StatusLedMode current_led_mode(void)
{
    const BleDebugLinkState state = BleDebug_GetLinkState();
    if (state == BLE_DEBUG_CONNECTED && BleDebug_IsLinkEncrypted()) {
        return STATUS_LED_OFF;
    }
    return led_modes[state];
}

static BleDebugSample read_power_sample(void)
{
    const PowerStatus status = Power_GetStatus();
    return (BleDebugSample){
        .wake_reason = status.wake_reason,
        .hall_high = status.hall_high,
        .motion_high = status.motion_high,
        .motion_edges = status.motion_edges,
        .quiet_ms = status.quiet_ms,
    };
}

static uint16_t format_battery_detail(char *text, uint16_t capacity)
{
    GameBatteryDebug battery;
    GameService_GetBatteryDebug(&battery);
    const int length = snprintf(text, capacity,
        "bat_mv=%d raw=%d pga_db=%d sample=%u\n"
        "bat_last_mv=%d age_ms=%lu\n"
        "bat_tick=%lu ok=%lu fail=%lu last=%u\n"
        "bat_link=%u enc=%u cccd=%04x wr=%02x reg=%02x timer=%02x\n"
        "bat_tx=%lu fail=%lu rc=%02x last=%02x retry_timer_fail=%lu\n",
        battery.sample.cell_mv, battery.sample.raw_code, battery.sample.gain_db,
        (unsigned)battery.sample.status, battery.last_good_mv, (unsigned long)battery.last_good_age_ms,
        (unsigned long)battery.ticks, (unsigned long)battery.samples_ok, (unsigned long)battery.samples_failed,
        (unsigned)battery.last_sample_failure,
        (unsigned)battery.connection, (unsigned)battery.encrypted, (unsigned)battery.cccd,
        (unsigned)battery.cccd_result, (unsigned)battery.register_result, (unsigned)battery.timer_result,
        (unsigned long)battery.notifications_queued, (unsigned long)battery.notifications_failed,
        (unsigned)battery.notify_result, (unsigned)battery.last_notify_failure,
        (unsigned long)battery.retry_timer_failed);
    return length > 0 && length < capacity ? (uint16_t)length : 0u;
}

static void prepare_for_sleep(void)
{
#ifdef WITH_USB_DEBUG
    UsbDebug_Stop();
#endif
    StatusLed_Off();
}

#ifdef WITH_USB_DEBUG
static uint32_t last_tmos_start;
static uint32_t max_tmos_gap;
static uint32_t max_imu_run;
static uint8_t track_radio_timing;

static void poll_usb_debug(void)
{
    static uint32_t last_sample;
    static uint8_t slot;
    const uint32_t now = TMOS_GetSystemClock();
    if (now - last_sample < MS1_TO_SYSTEM_TIME(250)) {
        return;
    }
    last_sample = now;
    const PowerStatus status = Power_GetStatus();
    static uint8_t fault_lines;
    if (status.fault_valid && fault_lines < 20) {
        ++fault_lines;
        char fault_line[48];
        const int fault_len = snprintf(fault_line, sizeof(fault_line), "F mc=%lx pc=%lx tv=%lx k=%02x\r\n",
                                       (unsigned long)status.fault_cause, (unsigned long)status.fault_pc,
                                       (unsigned long)status.fault_val, (unsigned)status.reset_marker);
        if (fault_len > 0 && fault_len < 64) {
            UsbDebug_TryWrite(fault_line, (uint8_t)fault_len);
        }
        return;
    }
    char line[80];
    const uint8_t log_slot = slot++ & 3u;
    GameDebugStats stats;
    if (log_slot == 0u && GameService_GetDebugStats(&stats)) {
        const int n = snprintf(line, sizeof(line), "%s ci%u m%u t%lu q%lu d%lu a%lu p%lu e%02x\r\n",
                               stats.game ? "game" : "dbg",
                               (unsigned)stats.interval_units, (unsigned)stats.mtu,
                               (unsigned long)stats.ticks, (unsigned long)stats.queued,
                               (unsigned long)stats.dropped, (unsigned long)stats.tilt_unavailable,
                               (unsigned long)stats.pressure_failures, (unsigned)stats.last_tx_error);
        if (n > 0 && n <= 64) {
            UsbDebug_TryWrite(line, (uint8_t)n);
        }
        return;
    }
    if (log_slot == 1u) {
        GameBatteryDebug battery;
        GameService_GetBatteryDebug(&battery);
        const int n = snprintf(line, sizeof(line), "bat %dmV raw%d g%d s%u c%u tx%lu e%02x\r\n",
                               battery.sample.cell_mv, battery.sample.raw_code, battery.sample.gain_db,
                               (unsigned)battery.sample.status, (unsigned)battery.cccd,
                               (unsigned long)battery.notifications_queued, (unsigned)battery.notify_result);
        if (n > 0 && n <= 64) {
            UsbDebug_TryWrite(line, (uint8_t)n);
        }
        return;
    }
    ImuDebugSample imu;
    const uint8_t imu_active = Imu_GetDebugSample(&imu);
    if (log_slot == 2u) {
        const int n = snprintf(line, sizeof(line), "link r%02x k%02x d%02x tm%lu im%lu a%lu\r\n",
                               (unsigned)status.reset_cause, (unsigned)status.reset_marker,
                               (unsigned)BleDebug_GetLastDisconnectReason(),
                               (unsigned long)(max_tmos_gap / (FREQ_SYS / 1000000u)),
                               (unsigned long)(max_imu_run / (FREQ_SYS / 1000000u)),
                               (unsigned long)(imu_active ? imu.sample_age_ms : UINT32_MAX));
        if (n > 0 && n <= 64) {
            UsbDebug_TryWrite(line, (uint8_t)n);
        }
        return;
    }
    if (imu_active && log_slot == 3u && !(slot & 4u)) {
        const int n = snprintf(line, sizeof(line), "imus s%u n%lu miss%lu spi%lu\r\n",
                               (unsigned)imu.stage, (unsigned long)imu.samples,
                               (unsigned long)imu.missed_polls, (unsigned long)imu.spi_timeouts);
        if (n > 0 && n <= 64) {
            UsbDebug_TryWrite(line, (uint8_t)n);
        }
        return;
    }
    if (imu_active) {
        const int size = snprintf(line, sizeof(line),
                                  "imu %02x %02x %lu %d,%d,%d %d,%d,%d\r\n",
                                  (unsigned)imu.chip_id, (unsigned)imu.internal_status,
                                  (unsigned long)imu.samples,
                                  imu.accel[0], imu.accel[1], imu.accel[2],
                                  imu.gyro[0], imu.gyro[1], imu.gyro[2]);
        if (size > 0 && size <= 64) {
            UsbDebug_TryWrite(line, (uint8_t)size);
        }
        return;
    }
    const int length = snprintf(line, sizeof(line),
                                "w%u r%u k%02x h%u v%u e%lx ms%u b%u i%u c%lu d%lu s%lu\r\n",
                                (unsigned)status.wake_reason, (unsigned)status.reset_cause,
                                (unsigned)status.reset_marker, (unsigned)status.hall_high,
                                (unsigned)status.motion_high, (unsigned long)status.motion_edges,
                                (unsigned)status.quiet_ms, (unsigned)BleDebug_GetLinkState(),
                                (unsigned)status.motion_idle, (unsigned long)status.idle_count,
                                (unsigned long)status.last_idle_ms, (unsigned long)status.short_wakes);
    if (length > 0 && length < 64) {
        UsbDebug_TryWrite(line, (uint8_t)length);
    }
}
#endif

static void service_radio_and_imu(uint8_t connected)
{
#ifdef WITH_USB_DEBUG
    if (connected) {
        const uint32_t now = SYS_GetSysTickCnt();
        if (!track_radio_timing) {
            max_tmos_gap = 0u;
            max_imu_run = 0u;
        } else if (now - last_tmos_start > max_tmos_gap) {
            max_tmos_gap = now - last_tmos_start;
        }
        last_tmos_start = now;
    }
    track_radio_timing = connected;
#else
    (void)connected;
#endif
    TMOS_SystemProcess();
#ifdef WITH_USB_DEBUG
    const uint32_t imu_start = connected ? SYS_GetSysTickCnt() : 0u;
#endif
    Imu_Poll();
#ifdef WITH_USB_DEBUG
    if (connected) {
        const uint32_t elapsed = SYS_GetSysTickCnt() - imu_start;
        if (elapsed > max_imu_run) {
            max_imu_run = elapsed;
        }
    }
#endif
}

#ifdef WITH_MOTION_STOP_ONLY
static void poll_stop_control(uint8_t sleep_due)
{
    static uint8_t checked;
    static uint8_t usb_detached;
    static uint32_t detached_at;
    if (!sleep_due) {
        BleDebug_StartAdvertising();
        checked = FALSE;
    } else if (!checked && BleDebug_StopAdvertising()) {
        UsbDebug_Stop();
        detached_at = TMOS_GetSystemClock();
        usb_detached = TRUE;
        checked = TRUE;
    }
    if (usb_detached && (!checked || TMOS_GetSystemClock() - detached_at >= MS1_TO_SYSTEM_TIME(2000))) {
        UsbDebug_Init();
        usb_detached = FALSE;
    }
}
#endif

int main(void)
{
    SetSysClock(CLK_SOURCE_PLL_60MHz);
    StatusLed_Init();
    Power_Init(prepare_for_sleep);
    Power_Poll(FALSE);

    BoardSensors_Init();
    Imu_ReadBiasAtBoot();

    CH58X_BLEInit();
    HAL_Init();
    GAPRole_PeripheralInit();
    BleDebug_Init(read_power_sample, format_battery_detail);
#ifdef WITH_OTA
    Ota_Init();
#endif
    GameService_Init();
    Power_StartMotionTimeout();
#ifdef WITH_USB_DEBUG
    UsbDebug_Init();
#endif

    while (1) {
#ifdef WITH_USB_DEBUG
        if (UsbDebug_TakeBroadcastRequest()) {
            Power_StartMotionTimeout();
        }
#endif
        const uint8_t connected = BleDebug_GetLinkState() == BLE_DEBUG_CONNECTED;
#ifdef WITH_OTA
        const uint8_t sleep_due = Power_Poll(connected || Ota_IsBusy());
        Ota_Poll();
#else
        const uint8_t sleep_due = Power_Poll(connected);
#endif
        if (Power_IsHallPending()) {
            GameService_Stop();
            BleDebug_PrepareForHall();
            service_radio_and_imu(connected);
            StatusLed_Poll(current_led_mode());
#ifdef WITH_USB_DEBUG
            poll_usb_debug();
#endif
            if (BleDebug_GetLinkState() == BLE_DEBUG_INACTIVE && BleDebug_StopAdvertising()) {
                Power_EnterHallShutdown();
            }
            continue;
        }
#ifdef WITH_MOTION_STOP_ONLY
        poll_stop_control(sleep_due);
#else
        const uint8_t standby_ready = sleep_due && BleDebug_StopAdvertising();
        if (!sleep_due) {
            BleDebug_StartAdvertising();
        }
#endif
        service_radio_and_imu(connected);
        StatusLed_Poll(current_led_mode());
#ifdef WITH_USB_DEBUG
        poll_usb_debug();
#endif
#ifndef WITH_MOTION_STOP_ONLY
        if (standby_ready && BleDebug_GetLinkState() == BLE_DEBUG_INACTIVE) {
            Power_EnterMotionStandby();
        }
#endif
    }
}
