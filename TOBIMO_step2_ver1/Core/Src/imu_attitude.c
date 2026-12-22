#include "imu_attitude.h"
#include <math.h>

/* LSM9DS1: ±2 g, ±245 dps. Gravity vector is in chip coordinates. */
#define ACCEL_G_PER_LSB 0.000061f
#define GYRO_DPS_PER_LSB 0.00875f
#define RAD_PER_DEG 0.01745329252f
#define FILTER_TAU_S 0.5f
#define REFERENCE_X_BIAS_LSB (-122.442f)

static float norm(const float v[3])
{
    return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}

void imu_attitude_reset(ImuAttitude *state)
{
    *state = (ImuAttitude){0};
    state->accel_bias_lsb[0] = REFERENCE_X_BIAS_LSB;
}

void imu_attitude_calibrate(ImuAttitude *state, bool level)
{
    const float bias[3] = {state->accel_bias_lsb[0], state->accel_bias_lsb[1],
                           state->accel_bias_lsb[2]};
    imu_attitude_reset(state);
    for (unsigned i = 0; i < 3; ++i) state->accel_bias_lsb[i] = bias[i];
    state->level_calibration = level;
}

void imu_attitude_update(ImuAttitude *state, const int16_t accel[3],
                         const int16_t gyro[3], uint32_t now_ms)
{
    float a[3], rate[3];
    for (unsigned i = 0; i < 3; ++i) {
        state->accel_raw[i] = accel[i];
        a[i] = (accel[i] - state->accel_bias_lsb[i]) * ACCEL_G_PER_LSB;
        rate[i] = gyro[i] * GYRO_DPS_PER_LSB;
    }
    const float length = norm(a);
    const bool accel_ok = length >= 0.85f && length <= 1.15f;
    const uint32_t elapsed = now_ms - state->last_ms;
    state->last_ms = now_ms;
    if (!state->calibrated) {
        bool stable = true;
        if (state->calibration_count) {
            float difference[3];
            for (unsigned i = 0; i < 3; ++i) difference[i] = a[i] - state->accel_first[i];
            stable = norm(difference) <= 0.04f;
        }
        const bool near_level = fabsf(a[0]) < 0.15f && fabsf(a[1]) < 0.15f && a[2] > 0.85f;
        if (!accel_ok || !stable || norm(rate) > 5.0f || elapsed > 75u ||
            (state->level_calibration && !near_level)) {
            state->calibration_count = 0;
            for (unsigned i = 0; i < 3; ++i) {
                state->bias_sum[i] = 0;
                state->accel_sum[i] = 0;
            }
            return;
        }
        for (unsigned i = 0; i < 3; ++i) {
            if (!state->calibration_count) state->accel_first[i] = a[i];
            state->bias_sum[i] += rate[i];
            state->accel_sum[i] += accel[i];
        }
        if (++state->calibration_count < IMU_CALIBRATION_SAMPLES) return;
        for (unsigned i = 0; i < 3; ++i) {
            state->gyro_bias[i] = state->bias_sum[i] / IMU_CALIBRATION_SAMPLES;
            if (state->level_calibration) {
                const float expected_lsb = i == 2 ? 1.0f / ACCEL_G_PER_LSB : 0.0f;
                state->accel_bias_lsb[i] = state->accel_sum[i] / IMU_CALIBRATION_SAMPLES - expected_lsb;
                a[i] = (accel[i] - state->accel_bias_lsb[i]) * ACCEL_G_PER_LSB;
            }
        }
        state->level_calibration = false;
        state->calibrated = true;
    }
    for (unsigned i = 0; i < 3; ++i) {
        state->gyro_dps[i] = rate[i] - state->gyro_bias[i];
        state->accel_g[i] = a[i];
    }
    const float corrected_length = norm(a);
    if (elapsed > 75u) state->valid = false;
    if (!state->valid) {
        if (!accel_ok) return;
        for (unsigned i = 0; i < 3; ++i) state->gravity[i] = a[i] / corrected_length;
        state->valid = true;
        state->accel_used = true;
    } else if (elapsed) {
        const float dt = elapsed * 0.001f;
        const float *g = state->gravity;
        const float x = state->gyro_dps[0] * RAD_PER_DEG;
        const float y = state->gyro_dps[1] * RAD_PER_DEG;
        const float z = state->gyro_dps[2] * RAD_PER_DEG;
        /* A stationary world vector rotates by -omega in sensor coordinates. */
        float predicted[3] = {g[0] + dt*(z*g[1]-y*g[2]),
                              g[1] + dt*(x*g[2]-z*g[0]),
                              g[2] + dt*(y*g[0]-x*g[1])};
        float scale = norm(predicted);
        const float weight = accel_ok ? dt / (FILTER_TAU_S + dt) : 0.0f;
        for (unsigned i = 0; i < 3; ++i) {
            predicted[i] /= scale;
            if (accel_ok) predicted[i] += weight * (a[i]/corrected_length - predicted[i]);
        }
        scale = norm(predicted);
        for (unsigned i = 0; i < 3; ++i) state->gravity[i] = predicted[i] / scale;
        state->accel_used = accel_ok;
    }
    state->roll_deg = atan2f(state->gravity[1], state->gravity[2]) / RAD_PER_DEG;
    state->pitch_deg = atan2f(-state->gravity[0], hypotf(state->gravity[1], state->gravity[2])) / RAD_PER_DEG;
}
