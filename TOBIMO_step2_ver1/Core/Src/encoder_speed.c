#include "encoder_speed.h"

/* maxon EC車輪のモーター軸RPMを、A/B相カウントの20 ms窓から求める。 */
enum { ENCODER_WINDOW_MS = 20 };

void encoder_speed_init(EncoderSpeed *speed, uint16_t counts_per_rev, uint32_t counter_mask,
                        uint32_t count, uint32_t now)
{
    *speed = (EncoderSpeed){
        .counter_mask = counter_mask,
        .previous_count = count,
        .window_started_at = now,
        .counts_per_rev = counts_per_rev,
    };
}

bool encoder_speed_update(EncoderSpeed *speed, uint32_t count, uint32_t now)
{
    if (!speed->counts_per_rev) {
        return false;
    }

    if (count != speed->previous_count) {
        /* Resolve the signed change at each read, including timer wrap in either direction. */
        const uint32_t delta = (count - speed->previous_count) & speed->counter_mask;
        speed->window_counts += delta <= speed->counter_mask / 2
            ? (int64_t)delta : (int64_t)delta - speed->counter_mask - 1;
        speed->previous_count = count;
    }

    const uint32_t elapsed_ms = now - speed->window_started_at;
    if (elapsed_ms < ENCODER_WINDOW_MS) {
        return false;
    }

    /* 60 seconds per minute, 1,000 ms per second and 10 display units per RPM. */
    const int64_t scaled_counts = speed->window_counts * 600000;
    const int64_t divisor = (int64_t)speed->counts_per_rev * elapsed_ms;
    const int64_t rpm_x10 = (scaled_counts + (scaled_counts < 0 ? -divisor / 2 : divisor / 2)) / divisor;
    speed->rpm_x10 = rpm_x10 > INT32_MAX ? INT32_MAX : rpm_x10 < INT32_MIN ? INT32_MIN : (int32_t)rpm_x10;
    speed->valid = true;
    speed->window_counts = 0;
    speed->window_started_at = now;
    return true;
}
