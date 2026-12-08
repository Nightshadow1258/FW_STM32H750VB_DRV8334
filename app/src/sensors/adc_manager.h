/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Phase current measurement (ADC1/2/3, low-side shunts, DRV8334 CSAs).
 *
 * TIM1 runs center aligned and triggers all three ADCs at every update
 * event, twice per PWM period (40 kHz). The end of conversion of ADC3 raises
 * a zero-latency interrupt that reads all three results:
 *
 *   - valley (CNT = 0, counting up): all high-side FETs on, no current in
 *     the low-side shunts -> zero-current sample, updates the offsets
 *   - peak (CNT = ARR, counting down): all low-side FETs on -> phase
 *     current sample, converted to A and handed to the registered hook
 *     (the 20 kHz control loop)
 *
 * The offset of each phase is the moving average of the last
 * CONFIG_APP_CURRENT_OFFSET_AVG valid zero-current samples. A valley sample
 * is only used when every high-side on-time covers dead time, CSA settling
 * and ADC sampling (CCR >= CONFIG_APP_CURRENT_OFFSET_MIN_TICKS). With the
 * bridge off (MOE = 0) every sample is a zero-current sample.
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
#define ADC_MANAGER_NUM_PHASES    3U

/* One phase current sample (peak of the PWM period) */
struct phase_currents {
	float i[ADC_MANAGER_NUM_PHASES];        /* A, positive = into the motor */
	uint16_t raw[ADC_MANAGER_NUM_PHASES];   /* ADC counts */
	bool offsets_valid;                     /* false: i[] is not usable yet */
};

/**
 * @brief Control loop entry, called from the zero-latency ADC interrupt at
 *        20 kHz. It must not call kernel services (no k_*, no logging).
 */
typedef void (*adc_manager_current_hook_t)(const struct phase_currents *pc);

/* ISR statistics, read with adc_manager_get_stats() */
struct adc_manager_stats {
	uint32_t current_samples;   /* peak samples (also the control heartbeat) */
	uint32_t offset_updates;    /* valley samples used for the offsets */
	uint32_t offset_skipped;    /* valley samples skipped: on-time too short */
	uint32_t offset_rejected;   /* samples outside the plausibility window */
	uint32_t not_in_sync;       /* ADC1/2 not finished when ADC3 was */
	uint32_t max_cycles_offset; /* worst ISR run time, offset path, CPU cycles */
	uint32_t max_cycles_current;/* worst ISR run time, current path incl. hook */
	uint32_t samples_since_offset; /* current samples since the last offset update */
};

static inline uint32_t adc_manager_raw_to_mv(uint16_t raw)
{
	return ((uint32_t)raw * ADC_MANAGER_VREF_MV) / ADC_MANAGER_FULL_SCALE;
}

/**
 * @brief Configure the ADCs, start the triggered conversions and enable the
 *        interrupt. Call after the PWM timer runs.
 */
int adc_manager_start(void);

/** @brief Register the 20 kHz control hook (NULL to remove). */
void adc_manager_set_current_hook(adc_manager_current_hook_t hook);

/**
 * @brief Measure the zero-current offsets from scratch. The bridge must be
 *        off (MOE = 0) and the CSAs enabled. Fills the moving average and
 *        checks the window (1.15..2.15 V) and the phase-to-phase spread.
 *
 * @return 0, -EBUSY if the bridge is on, -ETIMEDOUT if the ISR does not
 *         run, -EINVAL/-EILSEQ if the offsets are implausible.
 */
int adc_manager_calibrate_offsets(void);

/** @brief True once a calibration succeeded and no offset fault occurred. */
bool adc_manager_offsets_valid(void);

/**
 * @brief True if the tracked offset left the plausibility window
 *        (latched until the next successful calibration).
 */
bool adc_manager_offset_fault(void);

/** @brief Enable (default) or freeze the real-time offset tracking. */
void adc_manager_set_offset_tracking(bool enable);
bool adc_manager_offset_tracking(void);

/** @brief Recompute A/count from shunt, gain and VREF (thread context). */
void adc_manager_update_scale(void);
float adc_manager_amps_per_count(void);

/** @brief Raw ADC values of the last current (peak) sample. */
void adc_manager_get_raw(uint16_t out[ADC_MANAGER_NUM_PHASES]);

/** @brief Last phase currents in A (peak sample). */
void adc_manager_get_currents(float out[ADC_MANAGER_NUM_PHASES]);

/** @brief Active offsets in ADC counts. */
void adc_manager_get_offsets(uint16_t out[ADC_MANAGER_NUM_PHASES]);

void adc_manager_get_stats(struct adc_manager_stats *out);
void adc_manager_reset_stats(void);

/** @brief Number of current samples so far (control loop heartbeat). */
uint32_t adc_manager_heartbeat(void);

/** @brief Disable/enable the ADC interrupt (watchdog test only). */
void adc_manager_irq_enable(bool enable);

#ifdef __cplusplus
}
#endif

#endif /* ADC_MANAGER_H_ */
