#ifndef STATUS_LED_H
#define STATUS_LED_H

typedef enum {
    STATUS_LED_OFF,
    STATUS_LED_BLINKING,
    STATUS_LED_ON,
} StatusLedMode;

void StatusLed_Init(void);
void StatusLed_Poll(StatusLedMode mode);
void StatusLed_Off(void);

#endif
