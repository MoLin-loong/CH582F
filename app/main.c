#include "HAL.h"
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
#include <stdio.h>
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

static void prepare_for_sleep(void)
{
#ifdef WITH_USB_DEBUG
    UsbDebug_Stop();
#endif
    StatusLed_Off();
}

#ifdef WITH_USB_DEBUG
static void poll_usb_debug(void)
{
    static uint32_t last_sample;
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
    static uint32_t last_stream_stats;
    GameDebugStats stats;
    if (now - last_stream_stats >= MS1_TO_SYSTEM_TIME(1000) &&
        GameService_GetDebugStats(&stats)) {
        last_stream_stats = now;
        const int n = snprintf(line, sizeof(line), "%s ci%u m%u t%lu q%lu d%lu\r\n",
                               stats.game ? "game" : "dbg",
                               (unsigned)stats.interval_units, (unsigned)stats.mtu,
                               (unsigned long)stats.ticks, (unsigned long)stats.queued,
                               (unsigned long)stats.dropped);
        if (n > 0 && n <= 64) {
            UsbDebug_TryWrite(line, (uint8_t)n);
        }
        return;
    }
    ImuDebugSample imu;
    if (Imu_GetDebugSample(&imu)) {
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
    BleDebug_Init(read_power_sample);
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
            TMOS_SystemProcess();
            Imu_Poll();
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
        TMOS_SystemProcess();
        Imu_Poll();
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
