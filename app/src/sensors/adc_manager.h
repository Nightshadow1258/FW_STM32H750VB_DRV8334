/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Phase current sensing: ADC1/2/3 sampled simultaneously on TIM1 TRGO,
 *       results written by circular DMA.
 *
 * Phase A = ADC1 CH9, Phase B = ADC2 CH5, Phase C = ADC3 CH1.
 */

#ifndef ADC_MANAGER_H_
#define ADC_MANAGER_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ADC_MANAGER_VREF_MV       3300U
#define ADC_MANAGER_FULL_SCALE    65535U /* 16 bit resolution */
#define ADC_MANAGER_CALIB_SAMPLES 64U
#define ADC_MANAGER_NUM_PHASES    3U

/**
 * @brief Latest raw and converted phase current data.
 */
struct motor_currents_sample {
	uint16_t raw_a;
	uint16_t raw_b;
	uint16_t raw_c;
	uint16_t raw_offset_a;
	uint16_t raw_offset_b;
	uint16_t raw_offset_c;
	float i_a;
	float i_b;
	float i_c;
};

static inline uint32_t adc_manager_raw_to_mv(uint16_t raw)
{
	return ((uint32_t)raw * ADC_MANAGER_VREF_MV) / ADC_MANAGER_FULL_SCALE;
}

/**
 * @brief Configure ADC1/2/3 + DMA2 streams 0..2 and start circular
 *        DMA conversions triggered by TIM1 TRGO.
 *
 * @return 0 on success, negative error code otherwise.
 */
int adc_manager_start(void);

/**
 * @brief Average the zero-current readings and store them as offsets.
 *        PWM and ADC DMA must be running.
 *
 * @return 0 on success,
 *         -EAGAIN ADC not running,
 *         -EINVAL offset outside [1150 mV, 2150 mV],
 *         -EILSEQ phase-to-phase imbalance > 100 mV.
 */
int adc_manager_calibrate_offsets(void);

/** @brief True after a successful offset calibration. */
bool adc_manager_offsets_valid(void);

/** @brief Copy the latest raw DMA values (A, B, C). */
void adc_manager_get_raw(uint16_t out[ADC_MANAGER_NUM_PHASES]);

/** @brief Copy the calibrated zero-current offsets (A, B, C). */
void adc_manager_get_offsets(uint16_t out[ADC_MANAGER_NUM_PHASES]);

/**
 * @brief Software-triggered polled conversion (debug only).
 *
 * @param adc_num ADC instance 1..3.
 * @param out     Conversion result.
 * @return 0 on success, -EINVAL bad instance, -EIO on timeout.
 */
int adc_manager_read_single(uint8_t adc_num, uint32_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ADC_MANAGER_H_ */
