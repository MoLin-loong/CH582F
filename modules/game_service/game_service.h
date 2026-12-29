#ifndef GAME_SERVICE_H
#define GAME_SERVICE_H

/*
 * Game host BLE interface (control/data/status/battery GATT services + session logic).
 * Uses the same pairing/encrypted link policy as the rest of the firmware.
 */
void GameService_Init(void);

/* Immediately stops input streaming and IMU sampling (e.g. before Hall shutdown). */
void GameService_Stop(void);

#ifdef WITH_USB_DEBUG
#include <stdint.h>
#include <stdbool.h>
typedef struct {
    uint32_t ticks;
    uint32_t queued;
    uint32_t dropped;
    uint16_t interval_units;  /* 1.25 ms */
    uint16_t mtu;
    bool game;
} GameDebugStats;
bool GameService_GetDebugStats(GameDebugStats *stats);
#endif

#endif
