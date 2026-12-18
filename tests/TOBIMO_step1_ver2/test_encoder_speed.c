#include "encoder_speed.h"

#include <assert.h>
#include <stdio.h>

static void samples_the_actual_elapsed_time(void)
{
    EncoderSpeed speed;
    encoder_speed_init(&speed, 1000, UINT32_MAX, 100, 0);
    assert(!encoder_speed_update(&speed, 200, 10));
    assert(!speed.valid);
    assert(encoder_speed_update(&speed, 600, 25));
    assert(speed.valid && speed.rpm_x10 == 12000);
    assert(encoder_speed_update(&speed, 600, 45));
    assert(speed.rpm_x10 == 0);
}

static void handles_forward_and_reverse_wrap_on_each_timer(void)
{
    EncoderSpeed speed;
    encoder_speed_init(&speed, 1000, UINT16_MAX, 65530, 0);
    assert(encoder_speed_update(&speed, 14, 20));
    assert(speed.valid && speed.rpm_x10 == 600);
    assert(encoder_speed_update(&speed, 65530, 40));
    assert(speed.rpm_x10 == -600);

    encoder_speed_init(&speed, 1000, UINT32_MAX, UINT32_MAX - 9, UINT32_MAX - 9);
    assert(encoder_speed_update(&speed, 10, 10));
    assert(speed.valid && speed.rpm_x10 == 600);
    assert(encoder_speed_update(&speed, UINT32_MAX - 9, 30));
    assert(speed.rpm_x10 == -600);
}

static void adds_successive_deltas_across_a_full_timer_turn(void)
{
    EncoderSpeed speed;
    encoder_speed_init(&speed, 10000, UINT16_MAX, 0, 0);
    assert(!encoder_speed_update(&speed, 20000, 5));
    assert(!encoder_speed_update(&speed, 40000, 10));
    assert(!encoder_speed_update(&speed, 60000, 15));
    assert(encoder_speed_update(&speed, 14464, 20));
    assert(speed.valid && speed.rpm_x10 == 240000);
}

static void requires_cpr_and_rounds_signed_results(void)
{
    EncoderSpeed speed;
    encoder_speed_init(&speed, 0, UINT32_MAX, 10, 0);
    assert(!encoder_speed_update(&speed, 11, 20));
    assert(!speed.valid);
    encoder_speed_init(&speed, 4096, UINT32_MAX, 11, 20);
    assert(!encoder_speed_update(&speed, 12, 39));
    assert(encoder_speed_update(&speed, 12, 40));
    assert(speed.valid && speed.rpm_x10 == 7);
    assert(encoder_speed_update(&speed, 11, 60));
    assert(speed.rpm_x10 == -7);
}

static void independent_left_and_right_interrupt_samples(void)
{
    EncoderSpeed left, right;
    encoder_speed_init(&left, 2048, UINT32_MAX, 100, 0);
    encoder_speed_init(&right, 2048, UINT16_MAX, 5, 0);
    for (uint32_t ms = 1; ms <= 20; ++ms) {
        (void)encoder_speed_update(&left, 100 + ms * 16, ms);
        (void)encoder_speed_update(&right, (5 - ms * 8) & UINT16_MAX, ms);
    }
    assert(left.valid && right.valid);
    assert(left.rpm_x10 == 4688 && right.rpm_x10 == -2344);
    encoder_speed_init(&left, 1024, UINT32_MAX, 420, 20);
    assert(!left.valid && right.valid && right.counts_per_rev == 2048);
}

int main(void)
{
    samples_the_actual_elapsed_time();
    handles_forward_and_reverse_wrap_on_each_timer();
    adds_successive_deltas_across_a_full_timer_turn();
    requires_cpr_and_rounds_signed_results();
    independent_left_and_right_interrupt_samples();
    puts("5 encoder speed tests passed");
}
