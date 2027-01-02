#ifndef BOARD_SENSORS_H
#define BOARD_SENSORS_H

#include <stdint.h>

/*
 * Analog board inputs (pressure 1/2 and battery voltage).
 * Independent of BLE, IMU and power GPIO interrupts.
 * Pressure 1: ADC channel 12 (PA8), 172*(4095-x)/x in mN.
 * Pressure 2: ADC channel 13 (PA9), 318*(4095-x)/x in mN.
 * Both pressure channels return 0..32767 mN or -1 on ADC failure.
 * Battery voltage: ADC channel 0 (PA4), 1:1 divider (x2 to get cell mV).
 */
void BoardSensors_Init(void);
int16_t BoardSensors_ReadPressure1Mn(void);
int BoardSensors_ReadPressure2Mn(void);

typedef enum {
    BOARD_BATTERY_NOT_SAMPLED,
    BOARD_BATTERY_OK,
    BOARD_BATTERY_ADC_TIMEOUT,
    BOARD_BATTERY_ADC_SATURATED,
} BoardBatterySampleStatus;

typedef struct {
    int16_t raw_code; /* ADC average before applying the offset, or -1 on timeout. */
    int16_t cell_mv;  /* -1 when this attempt did not measure a voltage. */
    int8_t gain_db;
    BoardBatterySampleStatus status;
} BoardBatterySample;

BoardBatterySample BoardSensors_ReadBattery(void);
unsigned BoardSensors_BatteryPercent(int millivolts);

#endif
