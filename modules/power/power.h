#ifndef POWER_H
#define POWER_H

#include <stdint.h>

enum {
    WAKE_POWER_ON = 0,
    WAKE_MAGNET_REMOVED = 1,
    WAKE_MOTION = 2,
};

typedef struct {
    uint8_t wake_reason;
    uint8_t hall_high;
    uint8_t motion_high;
    uint8_t reset_cause;
    uint8_t reset_marker;
    uint32_t motion_edges;
    uint16_t quiet_ms;
#ifdef WITH_USB_DEBUG
    uint8_t motion_idle;
    uint32_t idle_ticks;
    uint32_t idle_count;
    uint32_t last_idle_ms;
    uint32_t short_wakes;
    uint8_t fault_valid;
    uint32_t fault_cause;
    uint32_t fault_pc;
    uint32_t fault_val;
#endif
} PowerStatus;

/* before_sleep is an optional callback to quiesce board outputs. */
void Power_Init(void (*before_sleep)(void));
/* Call after the RTC is initialized. The Hall check also works before then. */
void Power_StartMotionTimeout(void);
/* Handles Hall immediately. Returns true when motion standby can be prepared. */
uint8_t Power_Poll(uint8_t hold_motion_standby);
/* Rechecks the sensor inputs before waiting for an interrupt. */
void Power_EnterMotionStandby(void);
/* Non-blocking magnet pending state: caller must quiesce BLE before entering Hall sleep. */
uint8_t Power_IsHallPending(void);
/* Enters Hall Shutdown; magnet removal wakes via hardware global reset. */
void Power_EnterHallShutdown(void);
PowerStatus Power_GetStatus(void);

#endif
