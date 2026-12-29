#include <stdio.h>
#include <string.h>
#include "game_protocol.h"

GameCommand GameProtocol_ParseCommand(const uint8_t *value, uint16_t length)
{
    const GameCommand invalid = {GAME_CMD_INVALID, 0u};
    if (value == NULL || length == 0u) {
        return invalid;
    }

    if (length >= 4u && length <= 6u && memcmp(value, "game", 4u) == 0) {
        if (length == 4u) {
            const GameCommand game = {GAME_CMD_GAME, GAME_FIELD_PRESSURE1};
            return game;
        }
        unsigned mask = 0u;
        for (uint16_t i = 4u; i < length; ++i) {
            if (value[i] < '0' || value[i] > '9') {
                return invalid;
            }
            mask = mask * 10u + (unsigned)(value[i] - '0');
        }
        if (mask >= 1u && mask <= GAME_FIELD_ALL) {
            const GameCommand game = {GAME_CMD_GAME, (uint8_t)mask};
            return game;
        }
        return invalid;
    }

    if (length == 5u && memcmp(value, "debug", 5u) == 0) {
        const GameCommand cmd = {GAME_CMD_DEBUG, 0u};
        return cmd;
    }
    if (length == 3u && memcmp(value, "std", 3u) == 0) {
        const GameCommand cmd = {GAME_CMD_STD, 0u};
        return cmd;
    }
    if (length == 4u && memcmp(value, "exit", 4u) == 0) {
        const GameCommand cmd = {GAME_CMD_EXIT, 0u};
        return cmd;
    }
    return invalid;
}

uint16_t GameProtocol_FormatGameFrame(const int16_t values[4], uint8_t mask,
                                      uint8_t *out, uint16_t out_size)
{
    if (values == NULL || out == NULL || mask == 0u || mask > GAME_FIELD_ALL) {
        return 0u;
    }
    uint16_t length = 0u;
    for (unsigned bit = 0u; bit < 4u; ++bit) {
        if (mask & (1u << bit)) {
            if ((uint16_t)(length + 2u) > out_size) {
                return 0u;
            }
            const uint16_t bits = (uint16_t)values[bit];
            out[length++] = (uint8_t)(bits & 0xFFu);
            out[length++] = (uint8_t)(bits >> 8);
        }
    }
    return length;
}

uint16_t GameProtocol_FormatDebugText(const int16_t values[4], int battery_mv, int32_t bias_mdps,
                                      char *out, uint16_t out_size)
{
    if (values == NULL || out == NULL || out_size == 0u) {
        return 0u;
    }
    const int pitch = values[2] < 0 ? -values[2] : values[2];
    const int roll = values[3] < 0 ? -values[3] : values[3];
    const unsigned bias = bias_mdps < 0 ? 0u - (unsigned)bias_mdps : (unsigned)bias_mdps;
    const int centivolts = (battery_mv + 5) / 10;
    const int len = snprintf(out, out_size, "(%c%d.%02d,%c%d.%02d,%d,%d,%d.%02d,%c%u.%03u)",
                             values[2] < 0 ? '-' : '+', pitch / 100, pitch % 100,
                             values[3] < 0 ? '-' : '+', roll / 100, roll % 100,
                             values[0], values[1], centivolts / 100, centivolts % 100,
                             bias_mdps < 0 ? '-' : '+', bias / 1000u, bias % 1000u);
    if (len <= 0 || len >= (int)out_size) {
        return 0u;
    }
    return (uint16_t)len;
}

void GameProtocol_FormatStatus(uint8_t frame[GAME_STATUS_SIZE],
                               uint8_t streaming, uint8_t data_notify,
                               uint16_t period_ms, int16_t last_error,
                               uint8_t led_mode, uint32_t uptime_ms)
{
    if (frame == NULL) {
        return;
    }
    frame[0] = streaming != 0u ? 1u : 0u;
    frame[1] = data_notify != 0u ? 1u : 0u;
    frame[2] = (uint8_t)(period_ms & 0xFFu);
    frame[3] = (uint8_t)(period_ms >> 8);
    frame[4] = (uint8_t)((uint16_t)last_error & 0xFFu);
    frame[5] = (uint8_t)((uint16_t)last_error >> 8);
    frame[6] = led_mode;
    frame[7] = (uint8_t)(uptime_ms & 0xFFu);
    frame[8] = (uint8_t)((uptime_ms >> 8) & 0xFFu);
    frame[9] = (uint8_t)((uptime_ms >> 16) & 0xFFu);
    frame[10] = (uint8_t)((uptime_ms >> 24) & 0xFFu);
}
