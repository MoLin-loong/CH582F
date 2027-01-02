#ifndef GAME_PROTOCOL_H
#define GAME_PROTOCOL_H

#include <stdint.h>

/*
 * Pure wire-format codec for the game host protocol (no GATT or hardware access).
 * Game and debug telemetry use ASCII.
 */
#define GAME_FIELD_PRESSURE1 (1u << 0)
#define GAME_FIELD_PRESSURE2 (1u << 1)
#define GAME_FIELD_PITCH     (1u << 2)
#define GAME_FIELD_ROLL      (1u << 3)
#define GAME_FIELD_ANGLES    (GAME_FIELD_PITCH | GAME_FIELD_ROLL)
#define GAME_FIELD_ALL       15u
#define GAME_INVALID_PITCH_CENTIDEG 9100
#define GAME_INVALID_ROLL_CENTIDEG 18100

#define GAME_STATUS_SIZE        11u
#define GAME_STREAM_PERIOD_MS   10u
#define GAME_DEBUG_PERIOD_MS    12u /* ~83 frames/s, within the 80-100 fps target */
#define GAME_IDLE_PERIOD_MS     50u

typedef enum {
    GAME_CMD_INVALID = 0,
    GAME_CMD_GAME,   /* fields holds decimal mask 1..15 */
    GAME_CMD_DEBUG,
    GAME_CMD_STD,
    GAME_CMD_EXIT,
    GAME_CMD_VER,    /* replies with FIRMWARE_VERSION_STRING on Input Data */
#ifdef WITH_USB_DEBUG
    GAME_CMD_DIAG_IMU,
    GAME_CMD_DIAG_TX,
#endif
} GameCommandType;

typedef struct {
    GameCommandType type;
    uint8_t fields;
} GameCommand;

/* ASCII commands are exact length-delimited strings without trailing CR/LF/NUL. */
GameCommand GameProtocol_ParseCommand(const uint8_t *value, uint16_t length);

/*
 * ASCII frame in the same style as the debug text, for easy terminal/host debugging:
 * (field,field,...) in bit order 0..3, only the selected fields.
 * values[0]=P1(mN), values[1]=P2(mN), values[2]=pitch(0.01 deg), values[3]=roll(0.01 deg).
 * Pressure prints as an integer, angles as whole degrees rounded to nearest
 * (negative keeps '-', positive carries no sign, e.g. (2847,2653,12,-6)).
 * In mixed pressure/angle frames, Pitch 91 and Roll 181 mean unavailable.
 * Returns frame byte length (no NUL, no newline), or 0 on invalid arguments.
 */
uint16_t GameProtocol_FormatGameFrame(const int16_t values[4], uint8_t mask,
                                      uint8_t *out, uint16_t out_size);

/*
 * Uses the same values as FormatGameFrame, in wire order P1,P2,pitch,roll.
 * ASCII output: (pitch,roll,P1,P2,volts,gyroBiasX) with both pressures in mN.
 * Unavailable readings use 91.00/181.00 for angles and -1.00 for voltage.
 * Returns length excluding NUL, or 0 if it would not fit (never truncates a frame).
 */
uint16_t GameProtocol_FormatDebugText(const int16_t values[4], int battery_mv, int32_t bias_mdps,
                                      char *out, uint16_t out_size);

void GameProtocol_FormatStatus(uint8_t frame[GAME_STATUS_SIZE],
                               uint8_t streaming, uint8_t data_notify,
                               uint16_t period_ms, int16_t last_error,
                               uint8_t led_mode, uint32_t uptime_ms);

#endif
