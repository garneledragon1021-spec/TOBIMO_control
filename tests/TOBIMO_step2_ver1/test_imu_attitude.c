#include "imu_attitude.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    ImuAttitude state;
    imu_attitude_reset(&state);
    const int16_t level[] = {-122, 0, 16393};
    const int16_t bias[] = {20, -10, 30};
    uint32_t now = 0;
    for (unsigned i = 0; i < 100; ++i) {
        now += IMU_SAMPLE_MS;
        imu_attitude_update(&state, level, bias, now);
    }
    assert(state.valid && state.calibrated);
    assert(fabsf(state.roll_deg) < 0.01f && fabsf(state.pitch_deg) < 0.01f);
    assert(fabsf(state.gyro_dps[0]) < 0.001f);
    const int16_t tilted[] = {-8319, 0, 14197}; /* pitch +30 deg, fixed X bias */
    for (unsigned i = 0; i < 400; ++i) {
        now += IMU_SAMPLE_MS;
        imu_attitude_update(&state, tilted, bias, now);
    }
    assert(fabsf(state.pitch_deg - 30.0f) < 0.1f);
    const int16_t dynamic[] = {-122, 0, 8000};
    const int16_t rotate[] = {20, 1020, 30};
    now += 10;
    imu_attitude_update(&state, dynamic, rotate, now);
    assert(!state.accel_used && state.pitch_deg > 30.0f);
    now += 100;
    imu_attitude_update(&state, dynamic, rotate, now);
    assert(!state.valid);
    now += 10;
    imu_attitude_update(&state, level, bias, now);
    assert(state.valid && fabsf(state.pitch_deg) < 0.01f);
    imu_attitude_reset(&state);
    now = 0;
    for (unsigned i = 0; i < 200; ++i) {
        now += 10;
        imu_attitude_update(&state, level, rotate, now);
    }
    assert(!state.calibrated);
    /* Level calibration removes all measured accelerometer offsets. */
    imu_attitude_calibrate(&state, true);
    const int16_t biased_level[] = {-300, 420, 16100};
    for (unsigned i = 0; i < IMU_CALIBRATION_SAMPLES + 1; ++i) {
        now += IMU_SAMPLE_MS;
        imu_attitude_update(&state, biased_level, bias, now);
    }
    assert(state.valid && fabsf(state.pitch_deg) < 0.01f && fabsf(state.roll_deg) < 0.01f);
    assert(fabsf(state.accel_bias_lsb[0] + 300.0f) < 0.01f);
    assert(fabsf(state.accel_bias_lsb[1] - 420.0f) < 0.01f);
    assert(fabsf(state.accel_g[2] - 1.0f) < 0.001f);
    imu_attitude_calibrate(&state, false);
    assert(fabsf(state.accel_bias_lsb[0] + 300.0f) < 0.01f);
    puts("IMU attitude tests passed");
}
