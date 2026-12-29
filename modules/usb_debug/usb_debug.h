#ifndef USB_DEBUG_H
#define USB_DEBUG_H

#include <stdint.h>

void UsbDebug_Init(void);
void UsbDebug_Stop(void);
uint8_t UsbDebug_TryWrite(const char *text, uint8_t length);
uint8_t UsbDebug_TakeBroadcastRequest(void);

#endif
