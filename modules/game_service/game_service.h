#ifndef GAME_SERVICE_H
#define GAME_SERVICE_H

#include "board_sensors.h"

/*
 * Game host BLE interface (control/data/status/battery GATT services + session logic).
 * Uses the same pairing/encrypted link policy as the rest of the firmware.
 */
void GameService_Init(void);

/* Immediately stops input streaming and IMU sampling (e.g. before Hall shutdown). */
void GameService_Stop(void);

typedef struct {
    BoardBatterySample sample;
    int16_t last_good_mv;
    uint32_t last_good_age_ms; /* UINT32_MAX until a sample succeeds. */
    uint32_t ticks;
    uint32_t samples_ok;
    uint32_t samples_failed;
    uint32_t notifications_queued;
    uint32_t notifications_failed;
    uint32_t retry_timer_failed;
    uint16_t connection;
    uint16_t cccd;
    uint8_t encrypted;
    uint8_t cccd_result;
    uint8_t register_result;
    uint8_t timer_result;
    uint8_t notify_result;
    uint8_t last_sample_failure;
    uint8_t last_notify_failure;
} GameBatteryDebug;

void GameService_GetBatteryDebug(GameBatteryDebug *snapshot);

#ifdef WITH_USB_DEBUG
#include <stdbool.h>
typedef struct {
    uint32_t ticks;
    uint32_t queued;
    uint32_t dropped;
    uint32_t tilt_unavailable;
    uint32_t pressure_failures;
    uint16_t interval_units;  /* 1.25 ms */
    uint16_t mtu;
    uint8_t last_tx_error;
    bool game;
} GameDebugStats;
bool GameService_GetDebugStats(GameDebugStats *stats);
#endif

#endif
