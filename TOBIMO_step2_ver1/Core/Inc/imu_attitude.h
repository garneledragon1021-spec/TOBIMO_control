#ifndef IMU_ATTITUDE_H
#define IMU_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

enum { IMU_CALIBRATION_SAMPLES = 100, IMU_SAMPLE_MS = 20 };

typedef struct {
    float gravity[3];
    float gyro_bias[3];
    float bias_sum[3];
    float accel_bias_lsb[3];
    float accel_sum[3];
    float accel_first[3];
    float accel_g[3];
    int16_t accel_raw[3];
    float gyro_dps[3];
    float roll_deg, pitch_deg;
    uint32_t last_ms;
    unsigned calibration_count;
    bool calibrated, valid, accel_used, level_calibration;
} ImuAttitude;

void imu_attitude_reset(ImuAttitude *state);
void imu_attitude_calibrate(ImuAttitude *state, bool level);
void imu_attitude_update(ImuAttitude *state, const int16_t accel[3],
                         const int16_t gyro[3], uint32_t now_ms);

#endif
