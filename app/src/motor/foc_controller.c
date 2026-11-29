/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>

#include <zephyr/kernel.h>

#include "foc_controller.h"
#include "pwm_timer.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define TWO_PI (2.0f * M_PI)

/* Open-loop update thread: 1 kHz */
#define OPEN_LOOP_PERIOD_MS  1
#define OPEN_LOOP_STACK_SIZE 2048
#define OPEN_LOOP_PRIORITY   5

static struct open_loop_config g_open_loop = {
    .enabled = false,
    .frequency_hz = 1.0f,
    .amplitude_pct = 5.0f,
    .angle_rad = 0.0f
};

const struct open_loop_config *foc_get_open_loop_config(void)
{
    return &g_open_loop;
}

int foc_open_loop_start(float frequency_hz, float amplitude_pct)
{
    if (amplitude_pct <= 0.0f || frequency_hz == 0.0f) {
        foc_open_loop_stop();
        return 0;
    }

    if (amplitude_pct > OPEN_LOOP_MAX_AMP_PCT) {
        amplitude_pct = OPEN_LOOP_MAX_AMP_PCT;
    }

    g_open_loop.frequency_hz = frequency_hz;
    g_open_loop.amplitude_pct = amplitude_pct;
    g_open_loop.enabled = true;

    pwm_timer_enable_outputs();

    return 0;
}

void foc_open_loop_stop(void)
{
    g_open_loop.enabled = false;
    pwm_timer_stop_outputs();
}

void foc_open_loop_update(float delta_time_s)
{
    if (!g_open_loop.enabled) {
        return;
    }

    /* Advance electrical angle */
    g_open_loop.angle_rad += TWO_PI * g_open_loop.frequency_hz * delta_time_s;
    if (g_open_loop.angle_rad >= TWO_PI) {
        g_open_loop.angle_rad -= TWO_PI;
    } else if (g_open_loop.angle_rad < 0.0f) {
        g_open_loop.angle_rad += TWO_PI;
    }

    /* Sinusoidal phase voltage generation */
    float v_a = sinf(g_open_loop.angle_rad);
    float v_b = sinf(g_open_loop.angle_rad - (TWO_PI / 3.0f));
    float v_c = sinf(g_open_loop.angle_rad + (TWO_PI / 3.0f));

    /* Scale amplitude with 50% DC offset */
    float offset = 50.0f;
    float scale = g_open_loop.amplitude_pct / 2.0f;

    float duty_a = offset + (v_a * scale);
    float duty_b = offset + (v_b * scale);
    float duty_c = offset + (v_c * scale);

    pwm_timer_set_duty_pct(duty_a, duty_b, duty_c);
}

static void open_loop_thread_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    while (1) {
        if (g_open_loop.enabled) {
            foc_open_loop_update(OPEN_LOOP_PERIOD_MS / 1000.0f);
        }
        k_msleep(OPEN_LOOP_PERIOD_MS);
    }
}

K_THREAD_DEFINE(open_loop_tid, OPEN_LOOP_STACK_SIZE, open_loop_thread_entry,
                NULL, NULL, NULL, OPEN_LOOP_PRIORITY, 0, 0);
