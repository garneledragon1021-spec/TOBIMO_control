#ifndef IMU_ATTITUDE_H
#define IMU_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float gravity[3];
    float gyro_bias[3];
    float bias_sum[3];
    float gyro_dps[3];
    float roll_deg, pitch_deg;
    uint32_t last_ms;
    unsigned calibration_count;
    bool calibrated, valid, accel_used;
} ImuAttitude;

void imu_attitude_reset(ImuAttitude *state);
void imu_attitude_update(ImuAttitude *state, const int16_t accel[3],
                         const int16_t gyro[3], uint32_t now_ms);

#endif
