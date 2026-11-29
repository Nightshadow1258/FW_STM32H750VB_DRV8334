/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Shell commands for open-loop motor control ("spin ...").
 */

#include <stdlib.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "foc_controller.h"

static int cmd_spin_start(const struct shell *sh, size_t argc, char **argv)
{
    if (argc < 3) {
        shell_error(sh, "Usage: spin start <freq_hz> <amp_pct>");
        shell_print(sh, "Example: spin start 2.0 10.0   (2 Hz electrical, 10%% amplitude)");
        return -EINVAL;
    }

    float freq = strtof(argv[1], NULL);
    float amp = strtof(argv[2], NULL);

    if (amp > OPEN_LOOP_MAX_AMP_PCT) {
        shell_warn(sh, "Amplitude limited to %.1f%% for current protection", (double)OPEN_LOOP_MAX_AMP_PCT);
    }

    int err = foc_open_loop_start(freq, amp);
    if (err == 0 && amp > 0.0f && freq != 0.0f) {
        shell_print(sh, "Spinning open loop: Freq = %.2f Hz, Amplitude = %.1f%%",
                    (double)freq, (double)amp);
    } else {
        shell_print(sh, "Open-loop drive stopped");
    }

    return 0;
}

static int cmd_spin_stop(const struct shell *sh, size_t argc, char **argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    foc_open_loop_stop();
    shell_print(sh, "Open-loop drive disabled and PWM outputs cleared");

    return 0;
}

static int cmd_spin_status(const struct shell *sh, size_t argc, char **argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    const struct open_loop_config *cfg = foc_get_open_loop_config();

    shell_print(sh, "================ Open-Loop State ================");
    shell_print(sh, "Status    : %s", cfg->enabled ? "ACTIVE" : "DISABLED");
    shell_print(sh, "Frequency : %.2f Hz", (double)cfg->frequency_hz);
    shell_print(sh, "Amplitude : %.1f%%", (double)cfg->amplitude_pct);
    shell_print(sh, "Angle     : %.2f rad", (double)cfg->angle_rad);
    shell_print(sh, "=================================================");

    return 0;
}

/* Subcommand hierarchy under "spin" namespace */
SHELL_STATIC_SUBCMD_SET_CREATE(sub_spin,
    SHELL_CMD_ARG(start, NULL, "Start open loop spin\nUsage: spin start <freq_hz> <amp_pct>", cmd_spin_start, 3, 0),
    SHELL_CMD(stop, NULL, "Stop open loop spin", cmd_spin_stop),
    SHELL_CMD(status, NULL, "Display active open loop parameters", cmd_spin_status),
    SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(spin, &sub_spin, "Open Loop Motor Control Commands", NULL);
