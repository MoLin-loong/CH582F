#include "HAL.h"
#include "board_config.h"
#include "status_led.h"

#define BLINK_HALF_PERIOD_MS 500u

_Static_assert((STATUS_LED_PIN & (HALL_PIN | MOTION_PIN | UNUSED_PB_PULLDOWN)) == 0,
               "The LED pin needs its own GPIO configuration");

static StatusLedMode current_mode;
static uint8_t led_lit;
static uint32_t last_toggle;

static void set_led(uint8_t lit)
{
    if (lit == STATUS_LED_ACTIVE_HIGH) {
        GPIOB_SetBits(STATUS_LED_PIN);
    } else {
        R32_PB_CLR = STATUS_LED_PIN;
    }
    led_lit = lit;
}

void StatusLed_Off(void)
{
    set_led(FALSE);
    current_mode = STATUS_LED_OFF;
}

void StatusLed_Init(void)
{
    StatusLed_Off();
    GPIOB_ModeCfg(STATUS_LED_PIN, GPIO_ModeOut_PP_5mA);
}

void StatusLed_Poll(StatusLedMode mode)
{
    if (mode != current_mode) {
        current_mode = mode;
        set_led(mode != STATUS_LED_OFF);
        if (mode == STATUS_LED_BLINKING) {
            last_toggle = RTC_GetCycle32k();
        }
    }
    if (mode != STATUS_LED_BLINKING) {
        return;
    }

    const uint32_t now = RTC_GetCycle32k();
    const uint32_t elapsed = now >= last_toggle ? now - last_toggle :
                             RTC_TIMER_MAX_VALUE - last_toggle + now;
    if (elapsed >= MS_TO_RTC(BLINK_HALF_PERIOD_MS)) {
        set_led(!led_lit);
        last_toggle = now;
    }
}
