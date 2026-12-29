#pragma once

#include <math.h>

// 六轴 Madgwick 姿态滤波器。
// 使用加速度计提供重力方向修正横滚角和俯仰角。
class MadgwickAHRS
{
public:
    void begin(float beta = 0.08f)
    {
        beta_ = beta;
        reset();
    }

    void reset()
    {
        q0_ = 1.0f;
        q1_ = 0.0f;
        q2_ = 0.0f;
        q3_ = 0.0f;
    }

    // Initialize tilt from gravity. Use the larger half-angle component
    // so that a board starting upside down also has a nonzero quaternion.
    bool alignGravity(float ax, float ay, float az)
    {
        const float norm = sqrtf(ax * ax + ay * ay + az * az);
        if (norm < 0.75f || norm > 1.25f) {
            return false;
        }
        if (az >= 0.0f) {
            q0_ = norm + az;
            q1_ = ay;
            q2_ = -ax;
            q3_ = 0.0f;
        } else {
            q0_ = ay;
            q1_ = norm - az;
            q2_ = 0.0f;
            q3_ = ax;
        }
        normalizeQuaternion();
        return true;
    }

    void update(float gxDps, float gyDps, float gzDps,
                float axG, float ayG, float azG, float dtSeconds)
    {
        if (dtSeconds <= 0.0f) {
            return;
        }

        const float degToRad = 0.01745329251994329577f;
        const float gx = gxDps * degToRad;
        const float gy = gyDps * degToRad;
        const float gz = gzDps * degToRad;

        float qDot0 = 0.5f * (-q1_ * gx - q2_ * gy - q3_ * gz);
        float qDot1 = 0.5f * (q0_ * gx + q2_ * gz - q3_ * gy);
        float qDot2 = 0.5f * (q0_ * gy - q1_ * gz + q3_ * gx);
        float qDot3 = 0.5f * (q0_ * gz + q1_ * gy - q2_ * gx);

        const float accelNorm = sqrtf(axG * axG + ayG * ayG + azG * azG);
        if (accelNorm > 0.2f) {
            const float invAccelNorm = 1.0f / accelNorm;
            axG *= invAccelNorm;
            ayG *= invAccelNorm;
            azG *= invAccelNorm;

            // 抑制较强的线性加速度干扰。加速度模长接近 1g 时使用完整修正，
            // 偏离 1g 超过 0.25g 时将修正权重衰减到 0。
            const float accelError = fabsf(accelNorm - 1.0f);
            float correctionWeight = 1.0f - (accelError / 0.25f);
            if (correctionWeight < 0.0f) {
                correctionWeight = 0.0f;
            }

            if (correctionWeight > 0.0f) {
                const float _2q0 = 2.0f * q0_;
                const float _2q1 = 2.0f * q1_;
                const float _2q2 = 2.0f * q2_;
                const float _2q3 = 2.0f * q3_;
                const float _4q0 = 4.0f * q0_;
                const float _4q1 = 4.0f * q1_;
                const float _4q2 = 4.0f * q2_;
                const float _8q1 = 8.0f * q1_;
                const float _8q2 = 8.0f * q2_;

                float s0 = _4q0 * q2_ * q2_ + _2q2 * axG
                         + _4q0 * q1_ * q1_ - _2q1 * ayG;
                float s1 = _4q1 * q3_ * q3_ - _2q3 * axG
                         + 4.0f * q0_ * q0_ * q1_ - _2q0 * ayG
                         - _4q1 + _8q1 * q1_ * q1_
                         + _8q1 * q2_ * q2_ + _4q1 * azG;
                float s2 = 4.0f * q0_ * q0_ * q2_ + _2q0 * axG
                         + _4q2 * q3_ * q3_ - _2q3 * ayG
                         - _4q2 + _8q2 * q1_ * q1_
                         + _8q2 * q2_ * q2_ + _4q2 * azG;
                float s3 = 4.0f * q1_ * q1_ * q3_ - _2q1 * axG
                         + 4.0f * q2_ * q2_ * q3_ - _2q2 * ayG;

                const float stepNorm = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
                if (stepNorm > 0.0f) {
                    const float invStepNorm = 1.0f / stepNorm;
                    s0 *= invStepNorm;
                    s1 *= invStepNorm;
                    s2 *= invStepNorm;
                    s3 *= invStepNorm;

                    const float correction = beta_ * correctionWeight;
                    qDot0 -= correction * s0;
                    qDot1 -= correction * s1;
                    qDot2 -= correction * s2;
                    qDot3 -= correction * s3;
                }
            }
        }

        q0_ += qDot0 * dtSeconds;
        q1_ += qDot1 * dtSeconds;
        q2_ += qDot2 * dtSeconds;
        q3_ += qDot3 * dtSeconds;

        normalizeQuaternion();
    }

    void getTiltDegrees(float& roll, float& pitch) const
    {
        const float radToDeg = 57.2957795130823208768f;
        const float argument = clamp(2.0f * (q0_ * q2_ - q3_ * q1_), -1.0f, 1.0f);
        roll = atan2f(2.0f * (q0_ * q1_ + q2_ * q3_),
                      1.0f - 2.0f * (q1_ * q1_ + q2_ * q2_)) * radToDeg;
        pitch = asinf(argument) * radToDeg;
    }

private:
    void normalizeQuaternion()
    {
        const float quaternionNorm = sqrtf(q0_ * q0_ + q1_ * q1_
                                         + q2_ * q2_ + q3_ * q3_);
        if (quaternionNorm > 0.0f)
        {
            const float invQuaternionNorm = 1.0f / quaternionNorm;
            q0_ *= invQuaternionNorm;
            q1_ *= invQuaternionNorm;
            q2_ *= invQuaternionNorm;
            q3_ *= invQuaternionNorm;
        }
    }

    static float clamp(float value, float low, float high)
    {
        if (value < low) {
            return low;
        }
        if (value > high) {
            return high;
        }
        return value;
    }

    float beta_ = 0.08f;
    float q0_ = 1.0f;
    float q1_ = 0.0f;
    float q2_ = 0.0f;
    float q3_ = 0.0f;
};
