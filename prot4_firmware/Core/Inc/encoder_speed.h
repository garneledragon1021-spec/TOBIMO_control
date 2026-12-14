#ifndef PROT4_ENCODER_SPEED_H
#define PROT4_ENCODER_SPEED_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int64_t window_counts;
    uint32_t counter_mask;
    uint32_t previous_count;
    uint32_t window_started_at;
    uint16_t counts_per_rev;
    int32_t rpm_x10;
    bool valid;
} EncoderSpeed;

void encoder_speed_init(EncoderSpeed *speed, uint16_t counts_per_rev, uint32_t counter_mask,
                        uint32_t count, uint32_t now);
bool encoder_speed_update(EncoderSpeed *speed, uint32_t count, uint32_t now);

#endif
