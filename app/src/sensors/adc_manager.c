/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/linker/devicetree_regions.h>
#include <zephyr/toolchain.h>

#include <stm32h7xx_hal.h>
#include <stm32h7xx_hal_adc_ex.h>
#include <stm32h7xx_hal_dma.h>

#include "adc_manager.h"

#define ADC_BUFFER_SIZE 1

#define DMA_NOCACHE  Z_GENERIC_SECTION(LINKER_DT_NODE_REGION_NAME(DT_NODELABEL(sram3)))

static uint16_t adc1_dma_buffer[ADC_BUFFER_SIZE] DMA_NOCACHE __aligned(32);
static uint16_t adc2_dma_buffer[ADC_BUFFER_SIZE] DMA_NOCACHE __aligned(32);
static uint16_t adc3_dma_buffer[ADC_BUFFER_SIZE] DMA_NOCACHE __aligned(32);

static struct motor_currents_sample g_latest_currents;

#define OFFSET_RAW_MIN 22837U /* ~1150 mV */
#define OFFSET_RAW_MAX 42698U /* ~2150 mV */

static bool g_offsets_calibrated = false;

PINCTRL_DT_DEFINE(DT_NODELABEL(adc1));
static ADC_HandleTypeDef hadc1;
static DMA_HandleTypeDef hdma_adc1;

PINCTRL_DT_DEFINE(DT_NODELABEL(adc2));
static ADC_HandleTypeDef hadc2;
static DMA_HandleTypeDef hdma_adc2;

PINCTRL_DT_DEFINE(DT_NODELABEL(adc3));
static ADC_HandleTypeDef hadc3;
static DMA_HandleTypeDef hdma_adc3;

static int manual_adc_dma_init(DMA_HandleTypeDef *hdma,
                        ADC_HandleTypeDef *hadc,
                        DMA_Stream_TypeDef *stream_instance,
                        uint32_t request)
{
    /* 1. Enable DMA Clocks */
    if (stream_instance >= DMA1_Stream0 && stream_instance <= DMA1_Stream7)
    {
        __HAL_RCC_DMA1_CLK_ENABLE();
    }
    else if (stream_instance >= DMA2_Stream0 && stream_instance <= DMA2_Stream7)
    {
        __HAL_RCC_DMA2_CLK_ENABLE();
    }

    /* 2. Configure DMA Stream */
    hdma->Instance = stream_instance;
    hdma->Init.Request = request;
    hdma->Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma->Init.PeriphInc = DMA_PINC_DISABLE;
    hdma->Init.MemInc = DMA_MINC_ENABLE;
    hdma->Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma->Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma->Init.Mode = DMA_CIRCULAR;
    hdma->Init.Priority = DMA_PRIORITY_HIGH;
    hdma->Init.FIFOMode = DMA_FIFOMODE_DISABLE;

    if (HAL_DMA_Init(hdma) != HAL_OK)
    {
        return -1;
    }

    /* Link DMA handle to ADC handle */
    __HAL_LINKDMA(hadc, DMA_Handle, *hdma);

    return 0;
}

static int manual_adc_init(ADC_HandleTypeDef *hadc,
                    ADC_TypeDef *instance,
                    const struct pinctrl_dev_config *pcfg,
                    uint32_t channel)
{
    int ret;

    /* 1. Apply Pin Control from DTS */
    if (pcfg != NULL)
    {
        ret = pinctrl_apply_state(pcfg, PINCTRL_STATE_DEFAULT);
        if (ret < 0)
        {
            return ret;
        }
    }

    /* 2. Enable ADC Clock */
    if (instance == ADC1 || instance == ADC2)
    {
        __HAL_RCC_ADC12_CLK_ENABLE();
    }
#ifdef ADC3
    else if (instance == ADC3)
    {
        __HAL_RCC_ADC3_CLK_ENABLE();
    }
#endif

    /* Force Single Ended mode on selected channel */
    if (channel < 32)
    {
        instance->DIFSEL &= ~(1U << channel);
    }

    /* 3. Configure ADC Instance */
    hadc->Instance = instance;
    hadc->Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc->Init.Resolution = ADC_RESOLUTION_16B;
    hadc->Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc->Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc->Init.LowPowerAutoWait = DISABLE;
    hadc->Init.ContinuousConvMode = DISABLE;
    hadc->Init.NbrOfConversion = 1;
    hadc->Init.DiscontinuousConvMode = DISABLE;

    hadc->Init.ExternalTrigConv = ADC_EXTERNALTRIG_T1_TRGO;
    hadc->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;

    hadc->Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
    hadc->Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    hadc->Init.OversamplingMode = DISABLE;

    if (HAL_ADC_Init(hadc) != HAL_OK)
    {
        return -1;
    }

    hadc->Instance->CR &= ~ADC_CR_DEEPPWD; /* Exit Deep Power Down */
    hadc->Instance->CR |= ADC_CR_ADVREGEN; /* Enable ADC Internal Regulator */

    /* Wait for LDO startup time */
    k_busy_wait(20);

    /* 4. Voltage Regulator and Calibration */
    if (HAL_ADCEx_Calibration_Start(hadc, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK)
    {
        return -2;
    }

    /* 5. Channel Configuration */
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = channel;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_32CYCLES_5;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    sConfig.SingleDiff = ADC_SINGLE_ENDED;

    if (HAL_ADC_ConfigChannel(hadc, &sConfig) != HAL_OK)
    {
        return -3;
    }

    return 0;
}

int adc_manager_start(void)
{
    int ret = -1;
    /* 1. Complete ADC1 hardware configuration */
    const struct pinctrl_dev_config *pcfg1 = PINCTRL_DT_DEV_CONFIG_GET(DT_NODELABEL(adc1));
    ret = manual_adc_init(&hadc1, ADC1, pcfg1, ADC_CHANNEL_9); /* Example: Channel 9 for Phase A current */
    if (ret < 0)
    {
        return ret;
    }
    const struct pinctrl_dev_config *pcfg2 = PINCTRL_DT_DEV_CONFIG_GET(DT_NODELABEL(adc2));
    ret = manual_adc_init(&hadc2, ADC2, pcfg2, ADC_CHANNEL_5); /* Example: Channel 5 for Phase B current */
    if (ret < 0)
    {
        return ret;
    }

    const struct pinctrl_dev_config *pcfg3 = PINCTRL_DT_DEV_CONFIG_GET(DT_NODELABEL(adc3));
    ret = manual_adc_init(&hadc3, ADC3, pcfg3, ADC_CHANNEL_1); /* Example: Channel 1 for Phase C current */
    if (ret < 0)
    {
        return ret;
    }

    /* 2. Initialize DMA2 Stream 0 */
    ret = manual_adc_dma_init(&hdma_adc1, &hadc1, DMA2_Stream0, DMA_REQUEST_ADC1);
    if (ret < 0)
    {
        return ret;
    }

    /* 2. Initialize DMA2 Stream 0 */
    ret = manual_adc_dma_init(&hdma_adc2, &hadc2, DMA2_Stream1, DMA_REQUEST_ADC2);
    if (ret < 0)
    {
        return ret;
    }

    /* 2. Initialize DMA2 Stream 0 */
    ret = manual_adc_dma_init(&hdma_adc3, &hadc3, DMA2_Stream2, DMA_REQUEST_ADC3);
    if (ret < 0)
    {
        return ret;
    }

    /* 3. Disable active CPU interrupts on ADC line */
    irq_disable(DT_IRQN(DT_NODELABEL(adc1)));
    irq_disable(DT_IRQN(DT_NODELABEL(adc2)));
    irq_disable(DT_IRQN(DT_NODELABEL(adc3)));

    /* 4. Start ADC in Circular DMA mode with 8-sample buffer size */
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc1_dma_buffer, ADC_BUFFER_SIZE) != HAL_OK)
    {
        return -4;
    }

    if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc2_dma_buffer, ADC_BUFFER_SIZE) != HAL_OK)
    {
        return -4;
    }

    if (HAL_ADC_Start_DMA(&hadc3, (uint32_t *)adc3_dma_buffer, ADC_BUFFER_SIZE) != HAL_OK)
    {
        return -4;
    }

    return 0;
}

int adc_manager_calibrate_offsets(void)
{
    uint32_t sum_a = 0;
    uint32_t sum_b = 0;
    uint32_t sum_c = 0;

    /* Ensure DMA circular sampling is active */
    if ((hadc1.Instance->CR & ADC_CR_ADSTART) == 0)
    {
        return -EAGAIN;
    }

    for (uint32_t i = 0; i < ADC_MANAGER_CALIB_SAMPLES; i++)
    {
        /* Wait for next DMA write / Timer trigger cycle */
        k_busy_wait(50);

        sum_a += adc1_dma_buffer[0];
        sum_b += adc2_dma_buffer[0];
        sum_c += adc3_dma_buffer[0];
    }

    uint16_t avg_a = (uint16_t)(sum_a / ADC_MANAGER_CALIB_SAMPLES);
    uint16_t avg_b = (uint16_t)(sum_b / ADC_MANAGER_CALIB_SAMPLES);
    uint16_t avg_c = (uint16_t)(sum_c / ADC_MANAGER_CALIB_SAMPLES);

    /* Sanity Check 1: Symmetric offset window check [1.15V to 2.15V] */
    if (avg_a < OFFSET_RAW_MIN || avg_a > OFFSET_RAW_MAX ||
        avg_b < OFFSET_RAW_MIN || avg_b > OFFSET_RAW_MAX ||
        avg_c < OFFSET_RAW_MIN || avg_c > OFFSET_RAW_MAX)
    {
        g_offsets_calibrated = false;
        return -EINVAL;
    }

    /* Sanity Check 2: Phase-to-phase imbalance check (max 100mV spread between sense lines) */
    uint16_t max_val = avg_a > avg_b ? (avg_a > avg_c ? avg_a : avg_c) : (avg_b > avg_c ? avg_b : avg_c);
    uint16_t min_val = avg_a < avg_b ? (avg_a < avg_c ? avg_a : avg_c) : (avg_b < avg_c ? avg_b : avg_c);
    if ((max_val - min_val) > 1986U) /* 1986 counts = ~100 mV */
    {
        g_offsets_calibrated = false;
        return -EILSEQ;
    }

    /* Store offsets in global structure */
    g_latest_currents.raw_offset_a = avg_a;
    g_latest_currents.raw_offset_b = avg_b;
    g_latest_currents.raw_offset_c = avg_c;
    g_offsets_calibrated = true;

    return 0;
}


bool adc_manager_offsets_valid(void)
{
    return g_offsets_calibrated;
}

void adc_manager_get_raw(uint16_t out[ADC_MANAGER_NUM_PHASES])
{
    out[0] = adc1_dma_buffer[0];
    out[1] = adc2_dma_buffer[0];
    out[2] = adc3_dma_buffer[0];
}

void adc_manager_get_offsets(uint16_t out[ADC_MANAGER_NUM_PHASES])
{
    out[0] = g_latest_currents.raw_offset_a;
    out[1] = g_latest_currents.raw_offset_b;
    out[2] = g_latest_currents.raw_offset_c;
}

int adc_manager_read_single(uint8_t adc_num, uint32_t *out)
{
    ADC_HandleTypeDef *hadc;

    switch (adc_num)
    {
    case 1: hadc = &hadc1; break;
    case 2: hadc = &hadc2; break;
    case 3: hadc = &hadc3; break;
    default: return -EINVAL;
    }

    HAL_ADC_Start(hadc);
    if (HAL_ADC_PollForConversion(hadc, 10) != HAL_OK)
    {
        return -EIO;
    }
    *out = HAL_ADC_GetValue(hadc);
    return 0;
}
