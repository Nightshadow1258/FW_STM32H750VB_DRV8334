/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Shell commands for ADC / current sense debugging.
 */

#include <stdlib.h>

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/shell/shell.h>

#include <stm32h7xx_hal.h>

#include "adc_manager.h"


static int cmd_dump_adc_channel(const struct shell *sh, size_t argc, char **argv)
{
    if (argc < 3)
    {
        shell_error(sh, "Usage: dump_adc <adc_num 1-3> <channel_num 0-19>");
        return -EINVAL;
    }

    uint8_t adc_num = (uint8_t)strtoul(argv[1], NULL, 10);
    uint32_t channel = (uint32_t)strtoul(argv[2], NULL, 10);
    ADC_TypeDef *adc = NULL;

    switch (adc_num)
    {
    case 1:
        adc = ADC1;
        break;
    case 2:
        adc = ADC2;
        break;
    case 3:
        adc = ADC3;
        break;
    default:
        shell_error(sh, "Invalid ADC instance: %d", adc_num);
        return -EINVAL;
    }

    shell_print(sh, "======================================================");
    shell_print(sh, "       FULL DEBUG REPORT FOR ADC%d (Channel %u)", adc_num, (unsigned int)channel);
    shell_print(sh, "======================================================");

    shell_print(sh, "\n[COMMON REGISTERS]");
    shell_print(sh, "  ADC12_CCR : 0x%08X", (unsigned int)ADC12_COMMON->CCR);
    shell_print(sh, "  ADC3_CCR : 0x%08X", (unsigned int)ADC3_COMMON->CCR);

    shell_print(sh, "\n[CONTROL & STATUS]");
    shell_print(sh, "  ISR       : 0x%08X", (unsigned int)adc->ISR);
    shell_print(sh, "  IER       : 0x%08X", (unsigned int)adc->IER);
    shell_print(sh, "  CR        : 0x%08X", (unsigned int)adc->CR);

    shell_print(sh, "\n[CONFIGURATION]");
    shell_print(sh, "  CFGR      : 0x%08X", (unsigned int)adc->CFGR);
    shell_print(sh, "  CFGR2     : 0x%08X", (unsigned int)adc->CFGR2);

    shell_print(sh, "\n[SAMPLING TIME REGISTERS]");
    shell_print(sh, "  SMPR1     : 0x%08X", (unsigned int)adc->SMPR1);
    shell_print(sh, "  SMPR2     : 0x%08X", (unsigned int)adc->SMPR2);

    shell_print(sh, "\n[WATCHDOG THRESHOLD REGISTERS]");
    shell_print(sh, "  LTR1      : 0x%08X", (unsigned int)adc->LTR1);
    shell_print(sh, "  HTR1      : 0x%08X", (unsigned int)adc->HTR1);
    shell_print(sh, "  LTR2      : 0x%08X", (unsigned int)adc->LTR2);
    shell_print(sh, "  HTR2      : 0x%08X", (unsigned int)adc->HTR2);
    shell_print(sh, "  LTR3      : 0x%08X", (unsigned int)adc->LTR3);
    shell_print(sh, "  HTR3      : 0x%08X", (unsigned int)adc->HTR3);

    shell_print(sh, "\n[REGULAR SEQUENCE REGISTERS]");
    shell_print(sh, "  SQR1      : 0x%08X", (unsigned int)adc->SQR1);
    shell_print(sh, "  SQR2      : 0x%08X", (unsigned int)adc->SQR2);
    shell_print(sh, "  SQR3      : 0x%08X", (unsigned int)adc->SQR3);
    shell_print(sh, "  SQR4      : 0x%08X", (unsigned int)adc->SQR4);

    shell_print(sh, "\n[INJECTED SEQUENCE REGISTERS]");
    shell_print(sh, "  JSQR      : 0x%08X", (unsigned int)adc->JSQR);

    shell_print(sh, "\n[OFFSET REGISTERS]");
    shell_print(sh, "  OFR1      : 0x%08X", (unsigned int)adc->OFR1);
    shell_print(sh, "  OFR2      : 0x%08X", (unsigned int)adc->OFR2);
    shell_print(sh, "  OFR3      : 0x%08X", (unsigned int)adc->OFR3);
    shell_print(sh, "  OFR4      : 0x%08X", (unsigned int)adc->OFR4);

    shell_print(sh, "\n[DATA REGISTERS]");
    shell_print(sh, "  DR        : %u (0x%04X)", (unsigned int)adc->DR, (unsigned int)adc->DR);
    shell_print(sh, "  JDR1      : %u (0x%04X)", (unsigned int)adc->JDR1, (unsigned int)adc->JDR1);
    shell_print(sh, "  JDR2      : %u (0x%04X)", (unsigned int)adc->JDR2, (unsigned int)adc->JDR2);
    shell_print(sh, "  JDR3      : %u (0x%04X)", (unsigned int)adc->JDR3, (unsigned int)adc->JDR3);
    shell_print(sh, "  JDR4      : %u (0x%04X)", (unsigned int)adc->JDR4, (unsigned int)adc->JDR4);

    shell_print(sh, "\n[DIFFERENTIAL & CALIBRATION]");
    shell_print(sh, "  DIFSEL    : 0x%08X", (unsigned int)adc->DIFSEL);
    shell_print(sh, "  CALFACT   : 0x%08X", (unsigned int)adc->CALFACT);
    shell_print(sh, "  CALFACT2  : 0x%08X", (unsigned int)adc->CALFACT2);
    shell_print(sh, "======================================================\n");

    return 0;
}

SHELL_CMD_REGISTER(dump_adc, NULL, "Dump hardware registers for an ADC and channel", cmd_dump_adc_channel);

static int shell_check_adc_freq(const struct shell *sh, size_t argc, char **argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    /* 1. Get Clock Source selection from RCC */
    uint32_t d3ccipr = RCC->D3CCIPR;
    uint32_t adc_sel = (d3ccipr & RCC_D3CCIPR_ADCSEL) >> RCC_D3CCIPR_ADCSEL_Pos;

    const char *source_name = "UNKNOWN";
    uint32_t f_source = 0;

    switch (adc_sel)
    {
    case 0:
        source_name = "PLL2_P";
        {
            /* Read HSE frequency from devicetree (e.g. 16 MHz) */
            uint32_t hse_freq = DT_PROP(DT_NODELABEL(clk_hse), clock_frequency);

            /* Read PLL2 Dividers from hardware */
            uint32_t divm2 = (RCC->PLLCKSELR & RCC_PLLCKSELR_DIVM2) >> RCC_PLLCKSELR_DIVM2_Pos;
            uint32_t divn2 = ((RCC->PLL2DIVR & RCC_PLL2DIVR_N2) >> RCC_PLL2DIVR_N2_Pos) + 1;
            uint32_t divp2 = ((RCC->PLL2DIVR & RCC_PLL2DIVR_P2) >> RCC_PLL2DIVR_P2_Pos) + 1;

            if (divm2 > 0)
            {
                f_source = ((hse_freq / divm2) * divn2) / divp2;
            }
        }
        break;

    case 1:
        source_name = "PLL3_R";
        {
            uint32_t hse_freq = DT_PROP(DT_NODELABEL(clk_hse), clock_frequency);
            uint32_t divm3 = (RCC->PLLCKSELR & RCC_PLLCKSELR_DIVM3) >> RCC_PLLCKSELR_DIVM3_Pos;
            uint32_t divn3 = ((RCC->PLL3DIVR & RCC_PLL3DIVR_N3) >> RCC_PLL3DIVR_N3_Pos) + 1;
            uint32_t divr3 = ((RCC->PLL3DIVR & RCC_PLL3DIVR_R3) >> RCC_PLL3DIVR_R3_Pos) + 1;

            if (divm3 > 0)
            {
                f_source = ((hse_freq / divm3) * divn3) / divr3;
            }
        }
        break;

    case 2:
        source_name = "PER_CLK (HSI/HSE/CSI)";
        f_source = 16000000U; /* Default HSI */
        break;

    default:
        break;
    }

    /* 2. Read ADC prescaler from ADC12_COMMON */
    uint32_t ccr = ADC12_COMMON->CCR;
    uint32_t presc_val = (ccr & ADC_CCR_PRESC) >> ADC_CCR_PRESC_Pos;

    static const uint8_t div_map[] = {1, 2, 4, 6, 8, 10, 12, 16, 32};
    uint32_t divider = (presc_val < ARRAY_SIZE(div_map)) ? div_map[presc_val] : 1;

    /* 3. Compute final f_ADC */
    uint32_t f_adc = f_source / divider;

    /* Read PLL2 Configuration Registers */
    uint32_t pllckselr = RCC->PLLCKSELR;
    uint32_t pll2divr = RCC->PLL2DIVR;
    uint32_t pll2fracr = RCC->PLL2FRACR;

    uint32_t divm2 = (pllckselr & RCC_PLLCKSELR_DIVM2) >> RCC_PLLCKSELR_DIVM2_Pos;
    uint32_t divn2 = ((pll2divr & RCC_PLL2DIVR_N2) >> RCC_PLL2DIVR_N2_Pos) + 1;
    uint32_t divp2 = ((pll2divr & RCC_PLL2DIVR_P2) >> RCC_PLL2DIVR_P2_Pos) + 1;
    uint32_t fracn2 = (pll2fracr & RCC_PLL2FRACR_FRACN2) >> RCC_PLL2FRACR_FRACN2_Pos;

    shell_print(sh, "--- PLL2 RAW REGISTER DUMP ---");
    shell_print(sh, "DIVM2  : %u", divm2);
    shell_print(sh, "DIVN2  : %u", divn2);
    shell_print(sh, "DIVP2  : %u", divp2);
    shell_print(sh, "FRACN2 : %u", fracn2);

    shell_print(sh, "--- ADC CLOCK DIAGNOSTICS ---");
    shell_print(sh, "ADC Clock Source : %s (ADCSEL = %u)", source_name, adc_sel);
    shell_print(sh, "Raw Source Freq  : %u Hz (%u MHz)", f_source, f_source / 1000000U);
    shell_print(sh, "ADC Prescaler    : Div %u (PRESC = 0x%X)", divider, presc_val);
    shell_print(sh, "Actual f_ADC     : %u Hz (%u.%02u MHz)",
                f_adc, f_adc / 1000000U, (f_adc % 1000000U) / 10000U);

    if (f_adc > 50000000U)
    {
        shell_error(sh, "WARNING: f_ADC exceeds maximum hardware limit (50 MHz)!");
    }

    return 0;
}

SHELL_CMD_REGISTER(check_adc_freq, NULL, "Check ADC clock frequency", shell_check_adc_freq);

static int cmd_calibrate_offsets(const struct shell *sh, size_t argc, char **argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    shell_print(sh, "Sampling %u zero-current samples per phase (bridge must be off)...",
                CONFIG_APP_CURRENT_OFFSET_AVG);

    int ret = adc_manager_calibrate_offsets();
    if (ret == -EINVAL)
    {
        shell_error(sh, "CALIBRATION FAILED: Raw reading out of bounds [1150mV - 2150mV]!");
        return ret;
    }
    else if (ret == -EILSEQ)
    {
        shell_error(sh, "CALIBRATION FAILED: Excessive offset imbalance between phases (>100mV)!");
        return ret;
    }
    else if (ret == -EBUSY)
    {
        shell_error(sh, "CALIBRATION FAILED: bridge is on, 'motor stop' first");
        return ret;
    }
    else if (ret < 0)
    {
        shell_error(sh, "CALIBRATION FAILED: ADC interrupt not running (Error %d)", ret);
        return ret;
    }

    uint16_t offsets[ADC_MANAGER_NUM_PHASES];
    adc_manager_get_offsets(offsets);

    uint32_t mv_a = adc_manager_raw_to_mv(offsets[0]);
    uint32_t mv_b = adc_manager_raw_to_mv(offsets[1]);
    uint32_t mv_c = adc_manager_raw_to_mv(offsets[2]);

    shell_print(sh, "==========================================");
    shell_print(sh, "     CURRENT OFFSET CALIBRATION SUCCESS   ");
    shell_print(sh, "==========================================");
    shell_print(sh, "Phase A Offset : %u raw (%u mV)", offsets[0], mv_a);
    shell_print(sh, "Phase B Offset : %u raw (%u mV)", offsets[1], mv_b);
    shell_print(sh, "Phase C Offset : %u raw (%u mV)", offsets[2], mv_c);
    shell_print(sh, "==========================================\n");

    return 0;
}

SHELL_CMD_REGISTER(calibrate_offsets, NULL, "Calibrate zero-current ADC offsets", cmd_calibrate_offsets);

static int cmd_capture_adc_csv(const struct shell *sh, size_t argc, char **argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    const uint16_t total_samples = 1000;

    /* Print CSV Header */
    shell_print(sh, "SOA (raw), SOB (raw), SOC (raw)");

    for (uint16_t i = 0; i < total_samples; i++)
    {
        /* Wait for next DMA write / Timer trigger cycle */
        k_busy_wait(25);


        uint16_t raw[ADC_MANAGER_NUM_PHASES];
        adc_manager_get_raw(raw);

        /* Print CSV row */
        shell_print(sh, "%u, %u, %u", raw[0], raw[1], raw[2]);
    }

    /* Optional small delay (e.g. 1ms) if you want time-spaced sampling */
    /* k_msleep(1); */

return 0;
}

/* Register the command with the Zephyr Shell */
SHELL_CMD_ARG_REGISTER(capture_adc_csv, NULL,
                       "Capture 1000 ADC raw samples in CSV format",
                       cmd_capture_adc_csv, 1, 0);
