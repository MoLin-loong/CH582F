#ifndef OTA_H
#define OTA_H

#include <stdint.h>

void Ota_Init(void);
void Ota_Poll(void);
uint8_t Ota_IsBusy(void);

#endif
