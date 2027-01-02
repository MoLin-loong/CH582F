#include "HAL.h"
#include "board_sensors.h"

#define PRESSURE1_ADC_CHANNEL 12u
#define PRESSURE2_ADC_CHANNEL 13u
#define BATTERY_ADC_CHANNEL 0u

#define ADC_REFERENCE_MV 1050
#define ADC_SAMPLES 4u
#define PRESSURE_ADC_MAX 4095

static int16_t adc_offset;
static uint8_t adc_powered;

/* The ADC stays powered down unless a read is requested (command-driven sampling). */
static void adc_acquire(void)
{
    if (!adc_powered) {
        ADC_ExtSingleChSampInit(SampleFreq_3_2, ADC_PGA_0);
        DelayUs(20); /* Settle after power-on, same as the original boot sequence. */
        adc_powered = TRUE;
    }
}

static void adc_release(void)
{
    if (adc_powered) {
        ADC_DisablePower();
        adc_powered = FALSE;
    }
}

void BoardSensors_Init(void)
{
    /* One-time offset calibration at boot, then keep the ADC off until a read happens. */
    adc_acquire();
    adc_offset = ADC_DataCalib_Rough();
    adc_release();
}

/* BLE RF calibration also uses the ADC; protect one conversion. U-mode safe (CSR 0x800). */
static uint8_t adc_convert(uint16_t *code)
{
    uint32_t irq_status;
    SYS_DisableAllIrq(&irq_status);
    R8_ADC_CONVERT = RB_ADC_START;
    unsigned timeout = 240;
    while ((R8_ADC_CONVERT & RB_ADC_START) && timeout) {
        --timeout;
    }
    if (timeout) {
        *code = R16_ADC_DATA & RB_ADC_DATA;
    } else {
        R8_ADC_CONVERT = 0;
    }
    SYS_RecoverIrq(irq_status);
    return timeout != 0;
}

static int adc_read(uint8_t channel, ADC_SignalPGATypeDef gain)
{
    uint16_t code;
    unsigned sum = 0;
    R8_ADC_CFG = (R8_ADC_CFG & (uint8_t)~RB_ADC_PGA_GAIN) | (uint8_t)((uint8_t)gain << 4);
    ADC_ChannelCfg(channel);
    /* Discard first sample after switching channel or gain. */
    if (!adc_convert(&code)) {
        return -1;
    }
    for (unsigned i = 0; i < ADC_SAMPLES; ++i) {
        if (!adc_convert(&code)) {
            return -1;
        }
        sum += code;
    }
    return (int)((sum + ADC_SAMPLES / 2u) / ADC_SAMPLES);
}

static int adc_millivolts(int raw, int zero_code, int codes_per_reference)
{
    int code = raw + adc_offset - zero_code;
    if (code < 0) {
        code = 0;
    }
    return (code * ADC_REFERENCE_MV + codes_per_reference / 2) / codes_per_reference;
}

int16_t BoardSensors_ReadPressure1Mn(void)
{
    adc_acquire();
    const int raw = adc_read(PRESSURE1_ADC_CHANNEL, ADC_PGA_0);
    adc_release();
    if (raw < 0) {
        return -1;
    }
    /* y[mN] = 172 * (4095 - x) / x, rounded to nearest integer (clamped to int16 range). */
    if (raw == 0) {
        return INT16_MAX;
    }
    const double mn = 172.0 * (double)(PRESSURE_ADC_MAX - raw) / (double)raw;
    if (mn <= 0.0) {
        return 0;
    }
    if (mn >= (double)INT16_MAX) {
        return INT16_MAX;
    }
    return (int16_t)(mn + 0.5);
}

int BoardSensors_ReadPressure2Mn(void)
{
    adc_acquire();
    const int raw = adc_read(PRESSURE2_ADC_CHANNEL, ADC_PGA_0);
    adc_release();
    if (raw < 0) {
        return -1;
    }
    /* y[mN] = 318 * (4095 - x) / x, negative values clamped to 0, rounded to integer. */
    if (raw == 0) {
        return INT16_MAX;
    }
    const double mn = 318.0 * (double)(PRESSURE_ADC_MAX - raw) / (double)raw;
    if (mn <= 0.0) {
        return 0;
    }
    if (mn >= (double)INT16_MAX) {
        return INT16_MAX;
    }
    return (int)(mn + 0.5);
}

BoardBatterySample BoardSensors_ReadBattery(void)
{
    BoardBatterySample sample = {.raw_code = -1, .cell_mv = -1};
    adc_acquire();
    int code = adc_read(BATTERY_ADC_CHANNEL, ADC_PGA_0);
    if (code >= 0 && adc_millivolts(code, 0, 2048) >= 1950) {
        /* Switch to -6 dB range so a full cell does not clip. */
        sample.gain_db = -6;
        code = adc_read(BATTERY_ADC_CHANNEL, ADC_PGA_1_2);
    }
    adc_release();

    sample.raw_code = (int16_t)code;
    if (code < 0) {
        sample.status = BOARD_BATTERY_ADC_TIMEOUT;
    } else if (code == 0 || code == (int)RB_ADC_DATA) {
        sample.status = BOARD_BATTERY_ADC_SATURATED;
    } else {
        const int divider_mv = sample.gain_db == 0 ? adc_millivolts(code, 0, 2048)
                                                   : adc_millivolts(code, 1024, 1024);
        sample.cell_mv = (int16_t)(2 * divider_mv);
        sample.status = BOARD_BATTERY_OK;
    }
    return sample;
}

unsigned BoardSensors_BatteryPercent(int millivolts)
{
    if (millivolts <= 3500) {
        return 0;
    }
    if (millivolts >= 4200) {
        return 100;
    }
    return (unsigned)(((millivolts - 3500) * 100 + 350) / 700);
}
