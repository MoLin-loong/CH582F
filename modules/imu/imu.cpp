#include <string.h>

#include "CH58x_common.h"
#include "MadgwickAHRS.h"
#include "bmi220_config.h"
#include "bmi270_config.h"
#include "imu.h"

namespace {

constexpr uint32_t kFusionHz = 200;
constexpr float kDpsPerLsb = 2000.0f / 32768.0f;
constexpr uint32_t kPeriod = FREQ_SYS / kFusionHz;
constexpr uint32_t kFreshLimit = FREQ_SYS / 10;
constexpr uint32_t kCs = GPIO_Pin_12;
constexpr uint8_t kChipId = 0x00;
constexpr uint8_t kBmi270Id = 0x24;
constexpr uint8_t kBmi220Id = 0x26;
constexpr uint8_t kFastDivider = FREQ_SYS / 4000000;
constexpr uint8_t kNormalDivider = FREQ_SYS / 1000000;
constexpr uint8_t kStatus = 0x03;
constexpr uint8_t kAccelData = 0x0C;
constexpr uint8_t kInternalStatus = 0x21;
constexpr uint8_t kAccelConf = 0x40;
constexpr uint8_t kInitCtrl = 0x59;
constexpr uint8_t kInitAddr = 0x5B;
constexpr uint8_t kInitData = 0x5E;
constexpr uint8_t kPowerConf = 0x7C;
constexpr uint8_t kPowerCtrl = 0x7D;
constexpr uint8_t kCommand = 0x7E;
constexpr uint8_t kGyroReady = 0x40;
// ACC_CONF and GYR_CONF ODR code 0x9 = 200 Hz. Keep the filters and ranges.
static_assert(kFusionHz == 200, "Match both BMI output rates to the fusion rate");
constexpr uint8_t kMotionConfig[] = {0x99, 0x02, 0xD9, 0x00};
constexpr size_t kConfigChunk = 64;
constexpr size_t kConfigSize = 8192;
static_assert(sizeof(bmi220_config) == kConfigSize, "Invalid BMI220 config size");
static_assert(sizeof(bmi270_config_file_base) == kConfigSize, "Invalid BMI270 config size");
static_assert(kConfigSize % kConfigChunk == 0, "Invalid chunk size");

MadgwickAHRS attitude;
uint8_t chipId;
uint8_t internalStatus;
uint32_t nextSample;
uint32_t lastSample;
uint32_t lastTiltSample;
enum class State { Idle, Identify, Retry, Reset, Configure, Upload, Check, Warmup, Ready, Failed };
State state = State::Idle;
uint32_t nextStep;
size_t configOffset;
unsigned statusChecks;
bool sampleFresh;
bool anglePending;
bool formatRequested;
int16_t pitchCenti;
int16_t rollCenti;
bool tiltReady;
float bias[3];
int32_t gyroBiasXMdps;
#ifdef WITH_USB_DEBUG
ImuDebugSample debugSample;
#endif

// Separate Data Flash blocks, below BLE SNV at 0x7E00.
// V1 stored sums of 500 samples. Keep its divisor when loading existing offsets.
constexpr uint32_t kBiasV1 = 0x42490100u;
constexpr uint32_t kBiasV2 = 0x42490200u;
constexpr uint32_t kBiasSamples = 200;
static_assert(kBiasSamples == kFusionHz, "std must last one second");
constexpr uint32_t kBiasPages[] = {0x5000, 0x6000};
struct BiasRecord {
    uint32_t signature;
    uint32_t sequence;
    int32_t sum[3];
    uint32_t crc;
};
static_assert(sizeof(BiasRecord) == 24, "Unexpected bias layout");
int savedSlot = -1;
uint32_t savedSequence;
bool storageReadable;
BiasRecord biasCache[2];

uint32_t biasCrc(const BiasRecord& record)
{
    const auto *bytes = reinterpret_cast<const uint8_t *>(&record);
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < offsetof(BiasRecord, crc); ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320u : 0u);
        }
    }
    return ~crc;
}

void applyBias(int slot, const BiasRecord& record)
{
    savedSlot = slot;
    savedSequence = record.sequence;
    const uint32_t samples = record.signature == (kBiasV1 | chipId) ? 500 : kBiasSamples;
    for (unsigned i = 0; i < 3; ++i) {
        bias[i] = static_cast<float>(record.sum[i]) / samples;
    }
    // The fusion X axis is the negative sensor Z axis.
    const float mdps = -bias[2] * kDpsPerLsb * 1000.0f;
    gyroBiasXMdps = static_cast<int32_t>(mdps + (mdps < 0 ? -0.5f : 0.5f));
}

void loadBias()
{
    savedSlot = -1;
    savedSequence = 0;
    memset(bias, 0, sizeof(bias));
    gyroBiasXMdps = 0;
    for (int slot = 0; slot < 2; ++slot) {
        const BiasRecord& record = biasCache[slot];
        if ((record.signature != (kBiasV1 | chipId) && record.signature != (kBiasV2 | chipId)) ||
            record.crc != biasCrc(record)) {
            continue;
        }
        if (savedSlot < 0 || static_cast<int32_t>(record.sequence - savedSequence) > 0) {
            applyBias(slot, record);
        }
    }
}

bool saveBias(const int32_t sum[3])
{
    if (!storageReadable) {
        return false;
    }
    const int slot = savedSlot == 0 ? 1 : 0;
    const uint32_t page = kBiasPages[slot];
    BiasRecord record = {kBiasV2 | chipId, savedSequence + 1, {sum[0], sum[1], sum[2]}, 0};
    record.crc = biasCrc(record);
    BiasRecord check;
    if (EEPROM_ERASE(page, EEPROM_PAGE_SIZE) ||
        EEPROM_WRITE(page, &record, sizeof(record)) ||
        EEPROM_READ(page, &check, sizeof(check)) ||
        memcmp(&record, &check, sizeof(record)) != 0) {
        return false;
    }
    biasCache[slot] = record;
    applyBias(slot, record);
    return true;
}

struct Calibration {
    bool active;
    uint32_t start;
    unsigned count;
    int32_t sum[3];
    int16_t firstAccel[3];
    ImuCalibrationResult result;
};
Calibration calibration;

void finishCalibration(ImuCalibrationResult result)
{
    calibration.active = false;
    calibration.result = result;
}

void collectBias(const int16_t accel[3], const int16_t gyro[3])
{
    int64_t norm = 0;
    for (unsigned i = 0; i < 3; ++i) {
        if (!calibration.count) {
            calibration.firstAccel[i] = accel[i];
        }
        const int change = accel[i] - calibration.firstAccel[i];
        // Reject motion above 3 dps or an acceleration change above 0.05 g.
        if (gyro[i] < -49 || gyro[i] > 49 || change < -205 || change > 205) {
            finishCalibration(IMU_CAL_MOVING);
            return;
        }
        norm += int32_t(accel[i]) * accel[i];
        calibration.sum[i] += gyro[i];
    }
    if (norm < 3686 * 3686 || norm > 4506 * 4506) {
        finishCalibration(IMU_CAL_MOVING);
        return;
    }
    if (++calibration.count == kBiasSamples) {
        finishCalibration(saveBias(calibration.sum) ? IMU_CAL_OK : IMU_CAL_FLASH);
    }
}

bool transferByte(uint8_t tx, uint8_t *rx)
{
    if (rx) {
        R8_SPI0_CTRL_MOD |= RB_SPI_FIFO_DIR;
    } else {
        R8_SPI0_CTRL_MOD &= ~RB_SPI_FIFO_DIR;
    }
    R8_SPI0_BUFFER = tx;
    // Bound the wait so a stalled controller cannot block BLE.
    for (unsigned i = 0; i < 2000; ++i) {
        if (R8_SPI0_INT_FLAG & RB_SPI_FREE) {
            if (rx) {
                *rx = R8_SPI0_BUFFER;
            }
            return true;
        }
    }
#ifdef WITH_USB_DEBUG
    ++debugSample.spi_timeouts;
#endif
    return false;
}

bool readRegisters(uint8_t reg, uint8_t *data, size_t length)
{
    uint8_t dummy;
    GPIOA_ResetBits(kCs);
    bool ok = transferByte(reg | 0x80, nullptr) && transferByte(0xFF, &dummy);
    for (size_t i = 0; ok && i < length; ++i) {
        ok = transferByte(0xFF, &data[i]);
    }
    GPIOA_SetBits(kCs);
    return ok;
}

bool writeRegisters(uint8_t reg, const uint8_t *data, size_t length)
{
    GPIOA_ResetBits(kCs);
    bool ok = transferByte(reg, nullptr);
    for (size_t i = 0; ok && i < length; ++i) {
        ok = transferByte(data[i], nullptr);
    }
    GPIOA_SetBits(kCs);
    DelayUs(5);
    return ok;
}

bool writeRegister(uint8_t reg, uint8_t value)
{
    return writeRegisters(reg, &value, 1);
}

bool supportedChip()
{
    return chipId == kBmi270Id || chipId == kBmi220Id;
}

bool selectSpi()
{
    uint8_t discarded;
    if (!readRegisters(kChipId, &discarded, 1)) {
        return false;
    }
    DelayUs(500);
    return readRegisters(kChipId, &chipId, 1) && supportedChip();
}

int16_t readAxis(const uint8_t *bytes)
{
    return static_cast<int16_t>(bytes[0] | (static_cast<uint16_t>(bytes[1]) << 8));
}

} // namespace

// Data Flash uses the ISP library. Do the reads once, before the radio is live.
// Chip ID filtering still happens after each sensor identification.
void Imu_ReadBiasAtBoot(void)
{
    storageReadable = true;
    for (unsigned slot = 0; slot < 2; ++slot) {
        BiasRecord& record = biasCache[slot];
        if (EEPROM_READ(kBiasPages[slot], &record, sizeof(record))) {
            record = {};
            storageReadable = false;
        }
    }
}

void Imu_Start(void)
{
    if (state != State::Idle) {
        return;
    }
    SYS_ResetKeepBuf(IMU_START);
    chipId = internalStatus = 0;
#ifdef WITH_USB_DEBUG
    debugSample = {};
#endif
    GPIOPinRemap(DISABLE, RB_PIN_SPI0);
    GPIOA_SetBits(kCs);
    GPIOA_ModeCfg(kCs | GPIO_Pin_13 | GPIO_Pin_14, GPIO_ModeOut_PP_5mA);
    GPIOA_ModeCfg(GPIO_Pin_15, GPIO_ModeIN_Floating);
    SPI0_MasterDefInit();
    SPI0_DataMode(Mode0_HighBitINFront);
    SPI0_CLKCfg(kFastDivider);
    state = State::Identify;
    nextStep = SYS_GetSysTickCnt() + FREQ_SYS / 200;
}

void Imu_Calibrate(void)
{
    Imu_Start();
    tiltReady = false;
    formatRequested = false;
    calibration = {};
    calibration.active = true;
    calibration.start = SYS_GetSysTickCnt();
}

ImuCalibrationResult Imu_TakeCalibrationResult(void)
{
    const ImuCalibrationResult result = calibration.result;
    calibration.result = IMU_CAL_PENDING;
    return result;
}

bool Imu_HasFailed(void)
{
    return state == State::Failed;
}

void Imu_Stop(void)
{
    calibration = {};
    if (state != State::Idle) {
        /* Suspend the sensor even when stopped mid-initialisation, then shut SPI0 down. */
        writeRegister(kPowerCtrl, 0);
        GPIOA_SetBits(kCs);
        R8_SPI0_CTRL_MOD = RB_SPI_ALL_CLEAR;
    }
    sampleFresh = false;
    anglePending = false;
    tiltReady = false;
    formatRequested = false;
    state = State::Idle;
}

// Yield to TMOS between register sequences and after each 64-byte block.
static void scheduleStep(State next, unsigned delayMs)
{
    state = next;
    nextStep = SYS_GetSysTickCnt() + delayMs * (FREQ_SYS / 1000);
}

static void advanceInit()
{
    if (static_cast<int32_t>(SYS_GetSysTickCnt() - nextStep) < 0) {
        return;
    }
    const State step = state;
    state = State::Failed; // Each successful step schedules its successor.
    switch (step) {
    case State::Identify:
    case State::Retry:
        if (!selectSpi()) {
            if (step == State::Identify) {
                SPI0_CLKCfg(kNormalDivider);
                scheduleStep(State::Retry, 5);
            }
            return;
        }
        if (writeRegister(kCommand, 0xB6)) {
            scheduleStep(State::Reset, 3);
        }
        return;
    case State::Reset: {
        const uint8_t bootId = chipId;
        if (!selectSpi() || chipId != bootId) {
            return;
        }
        if (writeRegister(kPowerConf, chipId == kBmi220Id ? 0x02 : 0x00)) {
            scheduleStep(State::Configure, 1);
        }
        return;
    }
    case State::Configure:
        if (writeRegister(kInitCtrl, 0)) {
            SYS_ResetKeepBuf(IMU_UPLOAD);
            configOffset = 0;
            scheduleStep(State::Upload, 1);
        }
        return;
    case State::Upload: {
        const uint8_t *config = chipId == kBmi220Id ? bmi220_config : bmi270_config_file_base;
        const size_t word = configOffset / 2;
        const uint8_t address[] = {static_cast<uint8_t>(word & 0x0F),
                                   static_cast<uint8_t>(word >> 4)};
        if (!writeRegisters(kInitAddr, address, sizeof(address)) ||
            !writeRegisters(kInitData, config + configOffset, kConfigChunk)) {
            return;
        }
        configOffset += kConfigChunk;
        if (configOffset < kConfigSize) {
            scheduleStep(State::Upload, 1);
        } else if (writeRegister(kInitCtrl, 1)) {
            statusChecks = 0;
            scheduleStep(State::Check, 10);
        }
        return;
    }
    case State::Check: {
        if (!readRegisters(kInternalStatus, &internalStatus, 1)) {
            return;
        }
        if ((internalStatus & 0x0F) != 1) {
            if (++statusChecks < 15) {
                scheduleStep(State::Check, 10);
            }
            return;
        }
        uint8_t readback[sizeof(kMotionConfig)];
        if (!writeRegisters(kAccelConf, kMotionConfig, sizeof(kMotionConfig)) ||
            !readRegisters(kAccelConf, readback, sizeof(readback)) ||
            memcmp(readback, kMotionConfig, sizeof(readback)) != 0 ||
            !writeRegister(kPowerCtrl, 0x06)) {
            return;
        }
        SYS_ResetKeepBuf(IMU_WARMUP);
        scheduleStep(State::Warmup, 150);
        return;
    }
    case State::Warmup:
        loadBias();
        attitude.begin(0.08f);
        lastSample = SYS_GetSysTickCnt();
        nextSample = lastSample + kPeriod;
        state = State::Ready;
        SYS_ResetKeepBuf(IMU_READY);
        return;
    default:
        return;
    }
}

static int16_t toCentidegrees(float angle)
{
    return static_cast<int16_t>(angle * 100.0f + (angle < 0 ? -0.5f : 0.5f));
}

// Keep floating-point angle conversion out of the BLE event handler.
static void prepareTilt()
{
    float roll, pitch;
    attitude.getTiltDegrees(roll, pitch);
    tiltReady = fabsf(pitch) <= 90.01f && fabsf(roll) <= 180.01f;
    if (tiltReady) {
        pitchCenti = toCentidegrees(pitch);
        rollCenti = toCentidegrees(roll);
        lastTiltSample = lastSample;
    }
    anglePending = false;
    formatRequested = false;
}

void Imu_Poll(void)
{
    if (calibration.active && (state == State::Failed ||
        SYS_GetSysTickCnt() - calibration.start > 3 * FREQ_SYS)) {
        finishCalibration(IMU_CAL_UNAVAILABLE);
    }
    if (state == State::Idle || state == State::Failed) {
        return;
    }
    if (state != State::Ready) {
        advanceInit();
        if (state == State::Failed) SYS_ResetKeepBuf(IMU_FAILED);
        return;
    }
    const uint32_t now = SYS_GetSysTickCnt();
    const uint32_t elapsed = now - lastSample;
    if (formatRequested && anglePending && sampleFresh && !calibration.active && elapsed <= kFreshLimit) {
        /* Leave a TMOS turn between fusion and the trigonometric conversion. */
        prepareTilt();
        return;
    }
    if (static_cast<int32_t>(now - nextSample) < 0) {
        return;
    }
    if (elapsed > kFreshLimit) {
        sampleFresh = false;
        tiltReady = false;
    }
    uint8_t status;
    uint8_t bytes[12];
    if (!readRegisters(kStatus, &status, 1) || status == 0xFF || !(status & kGyroReady) ||
        !readRegisters(kAccelData, bytes, sizeof(bytes))) {
#ifdef WITH_USB_DEBUG
        ++debugSample.missed_polls;
#endif
        // Independent sensor and MCU clocks drift. Yield to BLE while waiting
        // for fresh gyro data instead of losing an entire 5 ms period.
        nextSample = now + FREQ_SYS / 4000; // 250 us
        return;
    }
    // Check slightly early. A late BLE event must not shift every later sample.
    nextSample = now + kPeriod - FREQ_SYS / 2000; // 4.5 ms

    int16_t accel[3], gyro[3];
    for (unsigned axis = 0; axis < 3; ++axis) {
        accel[axis] = readAxis(&bytes[axis * 2]);
        gyro[axis] = readAxis(&bytes[6 + axis * 2]);
    }
#ifdef WITH_USB_DEBUG
    memcpy(debugSample.accel, accel, sizeof(accel));
    memcpy(debugSample.gyro, gyro, sizeof(gyro));
    ++debugSample.samples;
#endif
    if (calibration.active) {
        collectBias(accel, gyro);
    }
    // Rotate the fusion frame 180 degrees about Z for nose-up positive pitch.
    // Accel: +Z/-X/+Y. Axial gyro: -Z/+X/-Y after sensor-frame bias removal.
    constexpr float gPerLsb = 8.0f / 32768.0f;
    const float ax = accel[2] * gPerLsb;
    const float ay = -accel[0] * gPerLsb;
    const float az = accel[1] * gPerLsb;
    if (!sampleFresh && !attitude.alignGravity(ax, ay, az)) {
        return;
    }
    const float dt = sampleFresh && elapsed && elapsed <= FREQ_SYS / 100
        ? static_cast<float>(elapsed) / FREQ_SYS : static_cast<float>(kPeriod) / FREQ_SYS;
    attitude.update((bias[2] - gyro[2]) * kDpsPerLsb, (gyro[0] - bias[0]) * kDpsPerLsb,
                    (bias[1] - gyro[1]) * kDpsPerLsb, ax, ay, az, dt);
    if (!sampleFresh) SYS_ResetKeepBuf(IMU_FUSED);
    lastSample = now;
    sampleFresh = true;
    anglePending = true;
}

int32_t Imu_GetGyroBiasXMdps(void)
{
    return gyroBiasXMdps;
}

bool Imu_GetTilt(int16_t *pitch, int16_t *roll)
{
    formatRequested = true;
    if (!tiltReady || !sampleFresh || SYS_GetSysTickCnt() - lastTiltSample > kFreshLimit) {
        return false;
    }
    *pitch = pitchCenti;
    *roll = rollCenti;
    return true;
}

#ifdef WITH_USB_DEBUG
bool Imu_GetDebugSample(ImuDebugSample *sample)
{
    if (state == State::Idle) {
        return false;
    }
    *sample = debugSample;
    sample->chip_id = chipId;
    sample->internal_status = internalStatus;
    sample->stage = static_cast<uint8_t>(state);
    sample->sample_age_ms = debugSample.samples == 0 ? UINT32_MAX :
                            (SYS_GetSysTickCnt() - lastSample) / (FREQ_SYS / 1000u);
    return true;
}
#endif
