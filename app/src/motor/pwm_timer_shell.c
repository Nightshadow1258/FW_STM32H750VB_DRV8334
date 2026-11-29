/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Shell commands for the TIM1 PWM ("pwm ...").
 */

#include <stdlib.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <zephyr/shell/shell.h>

#include "pwm_timer.h"

static int cmd_pwm_set(const struct shell *sh, size_t argc, char **argv)
{
    if (argc < 4) {
        shell_error(sh, "Usage: pwm set <duty_a_pct> <duty_b_pct> <duty_c_pct>");
        return -EINVAL;
    }

    uint32_t duty_a = strtoul(argv[1], NULL, 10);
    uint32_t duty_b = strtoul(argv[2], NULL, 10);
    uint32_t duty_c = strtoul(argv[3], NULL, 10);

    if (duty_a > PWM_TIMER_MAX_DUTY_PCT) duty_a = PWM_TIMER_MAX_DUTY_PCT;
    if (duty_b > PWM_TIMER_MAX_DUTY_PCT) duty_b = PWM_TIMER_MAX_DUTY_PCT;
    if (duty_c > PWM_TIMER_MAX_DUTY_PCT) duty_c = PWM_TIMER_MAX_DUTY_PCT;

    TIM_TypeDef *const tim1 = pwm_timer_get_instance();

    pwm_timer_set_duty_pct((float)duty_a, (float)duty_b, (float)duty_c);
    pwm_timer_enable_outputs();

    uint32_t arr = LL_TIM_GetAutoReload(tim1);
    uint32_t compare_a = LL_TIM_OC_GetCompareCH1(tim1);
    uint32_t compare_b = LL_TIM_OC_GetCompareCH2(tim1);
    uint32_t compare_c = LL_TIM_OC_GetCompareCH3(tim1);

    shell_print(sh, "PWM Duty set: A=%u%% (%u/%u), B=%u%% (%u/%u), C=%u%% (%u/%u)",
                duty_a, compare_a, arr,
                duty_b, compare_b, arr,
                duty_c, compare_c, arr);

    return 0;
}

static int cmd_pwm_stop(const struct shell *sh, size_t argc, char **argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    pwm_timer_stop_outputs();
    shell_print(sh, "PWM Outputs Disabled (MOE cleared)");

    return 0;
}

static int cmd_pwm_dump(const struct shell *sh, size_t argc, char **argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    TIM_TypeDef *const tim1 = pwm_timer_get_instance();

    shell_print(sh, "================ TIM1 Register Dump ================");
    shell_print(sh, "Base Address : 0x%08X", (uint32_t)tim1);
    shell_print(sh, "----------------------------------------------------");

    shell_print(sh, "CR1          : 0x%08X (CEN=%d, CMS=%d)",
                tim1->CR1,
                (tim1->CR1 & TIM_CR1_CEN) ? 1 : 0,
                (tim1->CR1 >> TIM_CR1_CMS_Pos) & 0x03);
    shell_print(sh, "CR2          : 0x%08X", tim1->CR2);
    shell_print(sh, "SMCR         : 0x%08X", tim1->SMCR);
    shell_print(sh, "DIER         : 0x%08X", tim1->DIER);
    shell_print(sh, "SR           : 0x%08X (UIF=%d, BIF=%d)",
                tim1->SR,
                (tim1->SR & TIM_SR_UIF) ? 1 : 0,
                (tim1->SR & TIM_SR_BIF) ? 1 : 0);

    shell_print(sh, "CCMR1        : 0x%08X (OC1M=%d, OC2M=%d)",
                tim1->CCMR1,
                (tim1->CCMR1 >> TIM_CCMR1_OC1M_Pos) & 0x07,
                (tim1->CCMR1 >> TIM_CCMR1_OC2M_Pos) & 0x07);
    shell_print(sh, "CCMR2        : 0x%08X (OC3M=%d)",
                tim1->CCMR2,
                (tim1->CCMR2 >> TIM_CCMR2_OC3M_Pos) & 0x07);
    shell_print(sh, "CCER         : 0x%08X", tim1->CCER);

    shell_print(sh, "CNT          : %u (0x%08X)", tim1->CNT, tim1->CNT);
    shell_print(sh, "PSC          : %u", tim1->PSC);
    shell_print(sh, "ARR          : %u", tim1->ARR);

    shell_print(sh, "CCR1         : %u", tim1->CCR1);
    shell_print(sh, "CCR2         : %u", tim1->CCR2);
    shell_print(sh, "CCR3         : %u", tim1->CCR3);

    shell_print(sh, "BDTR         : 0x%08X (MOE=%u, AOE=%u, DTG=%u)",
                tim1->BDTR,
                (unsigned int)((tim1->BDTR & TIM_BDTR_MOE_Msk) >> TIM_BDTR_MOE_Pos),
                (unsigned int)((tim1->BDTR & TIM_BDTR_AOE_Msk) >> TIM_BDTR_AOE_Pos),
                (unsigned int)(tim1->BDTR & TIM_BDTR_DTG_Msk));

    shell_print(sh, "====================================================");

    return 0;
}

static int cmd_pwm_freq(const struct shell *sh, size_t argc, char **argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    const struct device *const clk_dev = DEVICE_DT_GET(DT_NODELABEL(rcc));
    uint32_t rate = 0;

    struct stm32_pclken pclken = {
        .bus = DT_CLOCKS_CELL_BY_IDX(DT_NODELABEL(timers1), 0, bus),
        .enr = DT_CLOCKS_CELL_BY_IDX(DT_NODELABEL(timers1), 0, bits)
    };

    if (clock_control_get_rate(clk_dev, (clock_control_subsys_t)&pclken, &rate) == 0) {
        shell_print(sh, "TIM1 Input Clock Rate: %u Hz", rate);
    } else {
        shell_error(sh, "Failed to fetch TIM1 clock rate from RCC");
    }

    return 0;
}

/* Register Subcommands under "pwm" root command */
SHELL_STATIC_SUBCMD_SET_CREATE(sub_pwm,
    SHELL_CMD_ARG(set, NULL, "Set PWM duty (0..90%%)\nUsage: pwm set <A> <B> <C>", cmd_pwm_set, 4, 0),
    SHELL_CMD(stop, NULL, "Disable PWM outputs (Clear MOE)", cmd_pwm_stop),
    SHELL_CMD(dump, NULL, "Dump TIM1 core registers", cmd_pwm_dump),
    SHELL_CMD(freq, NULL, "Print TIM1 clock frequency", cmd_pwm_freq),
    SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(pwm, &sub_pwm, "PWM Driver Management Commands", NULL);