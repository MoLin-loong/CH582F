#ifndef BLE_DEBUG_H
#define BLE_DEBUG_H

#include <stdint.h>

typedef struct {
    uint8_t wake_reason; /* 0 for power-on, 1 for magnet removal, 2 for motion. */
    uint8_t hall_high;
    uint8_t motion_high;
    uint32_t motion_edges;
    uint16_t quiet_ms;
} BleDebugSample;

typedef BleDebugSample (*BleDebugSampleReader)(void);
typedef uint16_t (*BleDebugDetailFormatter)(char *text, uint16_t capacity);

typedef enum {
    BLE_DEBUG_INACTIVE,
    BLE_DEBUG_ADVERTISING,
    BLE_DEBUG_CONNECTED,
} BleDebugLinkState;

/* Pass a sample reader and call once after GAPRole_PeripheralInit. */
void BleDebug_Init(BleDebugSampleReader sample_reader, BleDebugDetailFormatter format_detail);
BleDebugLinkState BleDebug_GetLinkState(void);
uint8_t BleDebug_GetLastDisconnectReason(void);
/* True only after pairing/encryption finished on the current link. */
uint8_t BleDebug_IsLinkEncrypted(void);
/* Returns true after advertising has stopped and there is no BLE connection. */
uint8_t BleDebug_StopAdvertising(void);
void BleDebug_StartAdvertising(void);
/* Non-blocking Hall preparation: disable advertising and request link termination. */
void BleDebug_PrepareForHall(void);

#endif
