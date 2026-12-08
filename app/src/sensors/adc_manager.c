/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/linker/section_tags.h>
#include <zephyr/sys/util.h>

#include <stm32h7xx_hal.h>
#include <stm32h7xx_hal_adc_ex.h>

#include "adc_manager.h"
#include "board_info.h"
#include "drv8334.h"
#include "pwm_timer.h"

/*
 * Positive current = into the motor. With low-side shunts the CSA sees the
 * current that leaves the motor through the low-side FET, hence -1. Check
 * with 'motor ident': a positive voltage on phase A must give i_a > 0.
 */
#define CURRENT_SIGN (-1.0f)

/* Plausibility window of a zero-current sample: 1.15..2.15 V (VREF/2 nominal) */
#define OFFSET_RAW_MIN 22837U
#define OFFSET_RAW_MAX 42698U
/* Max spread between the phase offsets: ~100 mV */
#define OFFSET_MAX_SPREAD 1986U
/* Consecutive rejected zero-current samples that latch an offset fault */
#define OFFSET_REJECT_LIMIT 64U

#define OFFSET_AVG   CONFIG_APP_CURRENT_OFFSET_AVG
#define OFFSET_SHIFT LOG2(OFFSET_AVG)
BUILD_ASSERT(IS_POWER_OF_TWO(OFFSET_AVG), "APP_CURRENT_OFFSET_AVG must be a power of 2");

#define OFFSET_MIN_TICKS CONFIG_APP_CURRENT_OFFSET_MIN_TICKS

#define ADC3_IRQN DT_IRQN(DT_NODELABEL(adc3))

PINCTRL_DT_DEFINE(DT_NODELABEL(adc1));
PINCTRL_DT_DEFINE(DT_NODELABEL(adc2));
PINCTRL_DT_DEFINE(DT_NODELABEL(adc3));

static ADC_HandleTypeDef hadc1;
static ADC_HandleTypeDef hadc2;
static ADC_HandleTypeDef hadc3;

/* State used by the ISR: in DTCM, zero wait states */
static struct {
	uint16_t ring[ADC_MANAGER_NUM_PHASES][OFFSET_AVG];
	uint32_t sum[ADC_MANAGER_NUM_PHASES];
	uint32_t idx;
	uint32_t fill;
	uint32_t rejected_in_row;
	uint16_t offset[ADC_MANAGER_NUM_PHASES];
	float amps_per_count;
	struct phase_currents latest;
	struct adc_manager_stats stats;
} isr_state __dtcm_bss_section;

static volatile adc_manager_current_hook_t current_hook __dtcm_bss_section;
static volatile bool reset_request __dtcm_bss_section;
static volatile bool tracking __dtcm_bss_section;
static volatile bool calibrated __dtcm_bss_section;
static volatile bool offset_fault __dtcm_bss_section;

/* ---------------------------------------------------------------------- */
/* Interrupt (zero latency: no kernel calls in here)                      */
/* ---------------------------------------------------------------------- */

static __itcm_section void offset_feed(const uint16_t raw[ADC_MANAGER_NUM_PHASES])
{
	if (reset_request) {
		memset(isr_state.ring, 0, sizeof(isr_state.ring));
		memset(isr_state.sum, 0, sizeof(isr_state.sum));
		isr_state.idx = 0;
		isr_state.fill = 0;
		isr_state.rejected_in_row = 0;
		reset_request = false;
	}

	for (int p = 0; p < ADC_MANAGER_NUM_PHASES; p++) {
		if (raw[p] < OFFSET_RAW_MIN || raw[p] > OFFSET_RAW_MAX) {
			isr_state.stats.offset_rejected++;
			if (++isr_state.rejected_in_row >= OFFSET_REJECT_LIMIT) {
				offset_fault = true;
			}
			return;
		}
	}
	isr_state.rejected_in_row = 0;

	/* Frozen: only a (re)calibration fills the average */
	if (!tracking && isr_state.fill >= OFFSET_AVG) {
		return;
	}

	const uint32_t i = isr_state.idx;

	for (int p = 0; p < ADC_MANAGER_NUM_PHASES; p++) {
		isr_state.sum[p] += raw[p];
		isr_state.sum[p] -= isr_state.ring[p][i];
		isr_state.ring[p][i] = raw[p];
	}
	isr_state.idx = (i + 1U) & (OFFSET_AVG - 1U);

	if (isr_state.fill < OFFSET_AVG) {
		isr_state.fill++;
	}
	if (isr_state.fill >= OFFSET_AVG) {
		for (int p = 0; p < ADC_MANAGER_NUM_PHASES; p++) {
			isr_state.offset[p] = (uint16_t)(isr_state.sum[p] >> OFFSET_SHIFT);
		}
	}

	isr_state.stats.offset_updates++;
	isr_state.stats.samples_since_offset = 0;
}

/* Valley sample with the bridge on: are all high-side on-times long enough? */
static __itcm_section bool valley_sample_valid(void)
{
	uint32_t ccr[3];

	pwm_timer_get_duty_ticks(ccr);
	return ccr[0] >= OFFSET_MIN_TICKS && ccr[1] >= OFFSET_MIN_TICKS &&
	       ccr[2] >= OFFSET_MIN_TICKS;
}

static __itcm_section void current_path(const uint16_t raw[ADC_MANAGER_NUM_PHASES])
{
	struct phase_currents *pc = &isr_state.latest;
	const float k = isr_state.amps_per_count;

	for (int p = 0; p < ADC_MANAGER_NUM_PHASES; p++) {
		pc->raw[p] = raw[p];
		pc->i[p] = (float)((int32_t)raw[p] - (int32_t)isr_state.offset[p]) * k;
	}
	pc->offsets_valid = calibrated && !offset_fault && isr_state.fill >= OFFSET_AVG;

	isr_state.stats.current_samples++;
	isr_state.stats.samples_since_offset++;

	adc_manager_current_hook_t hook = current_hook;

	if (hook != NULL) {
		hook(pc);
	}
}

static __itcm_section void adc3_isr(void)
{
	const uint32_t t0 = DWT->CYCCNT;

	/* All three ADCs start on the same trigger with the same timing */
	if ((ADC1->ISR & ADC_ISR_EOC) == 0U || (ADC2->ISR & ADC_ISR_EOC) == 0U) {
		isr_state.stats.not_in_sync++;
	}

	/*
	 * Reading DR clears EOC (and the ADC3 interrupt request).
	 * Index = phase = TIM1 channel - 1: A = ADC3 (PC3_C), B = ADC2 (PB1),
	 * C = ADC1 (PB0), see adc_manager_start().
	 */
	const uint16_t raw[ADC_MANAGER_NUM_PHASES] = {
		(uint16_t)ADC3->DR, (uint16_t)ADC2->DR, (uint16_t)ADC1->DR,
	};
	const bool bridge_on = (TIM1->BDTR & TIM_BDTR_MOE) != 0U;

	if (!pwm_timer_counting_down()) {
		/* Valley: high-sides on, zero shunt current */
		if (!bridge_on || valley_sample_valid()) {
			offset_feed(raw);
		} else {
			isr_state.stats.offset_skipped++;
		}

		const uint32_t dt = DWT->CYCCNT - t0;

		if (dt > isr_state.stats.max_cycles_offset) {
			isr_state.stats.max_cycles_offset = dt;
		}
		return;
	}

	/* Peak: low-sides on, phase currents in the shunts */
	if (!bridge_on) {
		offset_feed(raw); /* bridge off: this one is a zero sample too */
	}
	current_path(raw);

	const uint32_t dt = DWT->CYCCNT - t0;

	if (dt > isr_state.stats.max_cycles_current) {
		isr_state.stats.max_cycles_current = dt;
	}
}

/* ---------------------------------------------------------------------- */
/* Setup                                                                  */
/* ---------------------------------------------------------------------- */

static int adc_init(ADC_HandleTypeDef *hadc, ADC_TypeDef *instance,
		    const struct pinctrl_dev_config *pcfg, uint32_t channel)
{
	int ret = pinctrl_apply_state(pcfg, PINCTRL_STATE_DEFAULT);

	if (ret < 0) {
		return ret;
	}

	if (instance == ADC1 || instance == ADC2) {
		__HAL_RCC_ADC12_CLK_ENABLE();
	} else {
		__HAL_RCC_ADC3_CLK_ENABLE();
	}

	/* Single ended on the selected channel */
	instance->DIFSEL &= ~(1U << channel);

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
	/* The ISR reads DR directly, no DMA */
	hadc->Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
	hadc->Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
	hadc->Init.OversamplingMode = DISABLE;

	if (HAL_ADC_Init(hadc) != HAL_OK) {
		return -EIO;
	}

	hadc->Instance->CR &= ~ADC_CR_DEEPPWD;
	hadc->Instance->CR |= ADC_CR_ADVREGEN;
	k_busy_wait(20); /* LDO start-up */

	if (HAL_ADCEx_Calibration_Start(hadc, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK) {
		return -EIO;
	}

	ADC_ChannelConfTypeDef ch = {
		.Channel = channel,
		.Rank = ADC_REGULAR_RANK_1,
		.SamplingTime = ADC_SAMPLETIME_32CYCLES_5,
		.SingleDiff = ADC_SINGLE_ENDED,
		.OffsetNumber = ADC_OFFSET_NONE,
	};

	if (HAL_ADC_ConfigChannel(hadc, &ch) != HAL_OK) {
		return -EIO;
	}

	return 0;
}

static void cycle_counter_init(void)
{
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->LAR = 0xC5ACCE55; /* unlock (Cortex-M7) */
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

int adc_manager_start(void)
{
	int ret;

	cycle_counter_init();
	tracking = true;
	adc_manager_update_scale();

	/*
	 * Schematic: phase A = PC3_C (ADC3 INP1), B = PB1 (ADC2 INP5),
	 * C = PB0 (ADC1 INP9). Phase A/B/C is driven by TIM1 CH1/CH2/CH3
	 * (checked with voltage vectors at 0/120/240 deg). The ISR stores the
	 * results by phase, so ADC3 goes to index 0 and ADC1 to index 2.
	 */
	ret = adc_init(&hadc1, ADC1, PINCTRL_DT_DEV_CONFIG_GET(DT_NODELABEL(adc1)), ADC_CHANNEL_9);
	if (ret == 0) {
		ret = adc_init(&hadc2, ADC2, PINCTRL_DT_DEV_CONFIG_GET(DT_NODELABEL(adc2)),
			       ADC_CHANNEL_5);
	}
	if (ret == 0) {
		ret = adc_init(&hadc3, ADC3, PINCTRL_DT_DEV_CONFIG_GET(DT_NODELABEL(adc3)),
			       ADC_CHANNEL_1);
	}
	if (ret < 0) {
		return ret;
	}

	/* ADC1/ADC2 share an interrupt line we do not use */
	irq_disable(DT_IRQN(DT_NODELABEL(adc1)));

	IRQ_DIRECT_CONNECT(ADC3_IRQN, 0, adc3_isr, IRQ_ZERO_LATENCY);

	/* Armed for the TIM1 TRGO trigger */
	if (HAL_ADC_Start(&hadc1) != HAL_OK || HAL_ADC_Start(&hadc2) != HAL_OK ||
	    HAL_ADC_Start(&hadc3) != HAL_OK) {
		return -EIO;
	}

	ADC3->ISR = ADC_ISR_EOC; /* write 1 to clear */
	ADC3->IER |= ADC_IER_EOCIE;
	irq_enable(ADC3_IRQN);

	return 0;
}

void adc_manager_set_current_hook(adc_manager_current_hook_t hook)
{
	current_hook = hook;
}

/* ---------------------------------------------------------------------- */
/* Offsets                                                                */
/* ---------------------------------------------------------------------- */

int adc_manager_calibrate_offsets(void)
{
	if (pwm_timer_outputs_enabled()) {
		return -EBUSY; /* needs zero current: bridge off */
	}

	const uint32_t rejected_before = isr_state.stats.offset_rejected;

	calibrated = false;
	offset_fault = false;
	reset_request = true;

	/* 40 kHz with the bridge off: OFFSET_AVG samples take < 1 ms */
	for (int ms = 0; ms < 20; ms++) {
		k_msleep(1);
		if (!reset_request && isr_state.fill >= OFFSET_AVG) {
			break;
		}
	}

	if (reset_request || isr_state.fill < OFFSET_AVG) {
		/* The ISR ran but threw the samples away: outside the window */
		return isr_state.stats.offset_rejected != rejected_before ? -EINVAL
									    : -ETIMEDOUT;
	}

	uint16_t off[ADC_MANAGER_NUM_PHASES];
	uint16_t lo = UINT16_MAX;
	uint16_t hi = 0;

	adc_manager_get_offsets(off);
	for (int p = 0; p < ADC_MANAGER_NUM_PHASES; p++) {
		lo = MIN(lo, off[p]);
		hi = MAX(hi, off[p]);
	}
	if (hi - lo > OFFSET_MAX_SPREAD) {
		return -EILSEQ;
	}

	calibrated = true;
	return 0;
}

bool adc_manager_offsets_valid(void)
{
	return calibrated && !offset_fault;
}

bool adc_manager_offset_fault(void)
{
	return offset_fault;
}

void adc_manager_set_offset_tracking(bool enable)
{
	tracking = enable;
}

bool adc_manager_offset_tracking(void)
{
	return tracking;
}

void adc_manager_update_scale(void)
{
	const float gain = board_info_amp_gain(DRV8334_CSA_GAIN_VV);
	const float shunt = board_info_shunt_ohm();
	const float volts_per_count = (ADC_MANAGER_VREF_MV / 1000.0f) / ADC_MANAGER_FULL_SCALE;

	isr_state.amps_per_count = CURRENT_SIGN * volts_per_count / (gain * shunt);
}

float adc_manager_amps_per_count(void)
{
	return isr_state.amps_per_count;
}

/* ---------------------------------------------------------------------- */
/* Readout                                                                */
/* ---------------------------------------------------------------------- */

void adc_manager_get_raw(uint16_t out[ADC_MANAGER_NUM_PHASES])
{
	memcpy(out, isr_state.latest.raw, sizeof(isr_state.latest.raw));
}

void adc_manager_get_currents(float out[ADC_MANAGER_NUM_PHASES])
{
	memcpy(out, isr_state.latest.i, sizeof(isr_state.latest.i));
}

void adc_manager_get_offsets(uint16_t out[ADC_MANAGER_NUM_PHASES])
{
	memcpy(out, isr_state.offset, sizeof(isr_state.offset));
}

void adc_manager_get_stats(struct adc_manager_stats *out)
{
	*out = isr_state.stats;
}

void adc_manager_reset_stats(void)
{
	/* Not atomic against the ISR: counters may lose one increment */
	memset(&isr_state.stats, 0, sizeof(isr_state.stats));
}

uint32_t adc_manager_heartbeat(void)
{
	return isr_state.stats.current_samples;
}

void adc_manager_irq_enable(bool enable)
{
	if (enable) {
		irq_enable(ADC3_IRQN);
	} else {
		irq_disable(ADC3_IRQN);
	}
}
