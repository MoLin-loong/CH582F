#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Boot-stage markers stored in the MCU reset-retention register.
enum { IMU_START = 1, IMU_UPLOAD, IMU_WARMUP, IMU_READY, IMU_FUSED,
       IMU_FAILED = 8 };
void Imu_ReadBiasAtBoot(void);
void Imu_Start(void);
void Imu_Stop(void);
void Imu_Calibrate(void);
typedef enum {
    IMU_CAL_PENDING,
    IMU_CAL_OK,
    IMU_CAL_MOVING,
    IMU_CAL_FLASH,
    IMU_CAL_UNAVAILABLE
} ImuCalibrationResult;

ImuCalibrationResult Imu_TakeCalibrationResult(void);
bool Imu_HasFailed(void);
void Imu_Poll(void);
bool Imu_GetTilt(int16_t *pitch, int16_t *roll);
/* Calibrated gyro bias on the fusion X axis, in 0.001 degrees/s. */
int32_t Imu_GetGyroBiasXMdps(void);

#ifdef WITH_USB_DEBUG
typedef struct {
    uint8_t chip_id;
    uint8_t internal_status;
    int16_t accel[3];
    int16_t gyro[3];
    uint32_t samples;
    uint32_t missed_polls;
    uint32_t spi_timeouts;
    uint32_t sample_age_ms;
    uint8_t stage;
} ImuDebugSample;
bool Imu_GetDebugSample(ImuDebugSample *sample);
#endif

#ifdef __cplusplus
}
#endif

#endif
