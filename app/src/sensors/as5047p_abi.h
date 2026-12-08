/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file AS5047P ABI (incremental A/B/Index) interface.
 *
 * A/B are decoded in hardware by the timer behind the "qdec" devicetree
 * node (TIM2). The index pulse resets the counter from a GPIO interrupt.
 */

#ifndef AS5047P_ABI_H
#define AS5047P_ABI_H

#include <stdint.h>

#include <zephyr/devicetree.h>
#include <soc.h>
#include <arm_math.h>

/* Counts per mechanical revolution of the ABI counter (qdec node) */
#define AS5047P_ABI_COUNTS_PER_REV DT_PROP(DT_NODELABEL(qdec), st_counts_per_revolution)

/**
 * @brief Raw ABI position 0..COUNTS_PER_REV-1, read straight from the timer
 *        counter: no sensor API, safe in any ISR, a few cycles.
 */
static inline uint32_t as5047p_abi_counts(void)
{
	const TIM_TypeDef *tim = (const TIM_TypeDef *)DT_REG_ADDR(DT_PARENT(DT_NODELABEL(qdec)));

	/* The qdec driver sets ARR + 1 to a multiple of COUNTS_PER_REV */
	return tim->CNT % AS5047P_ABI_COUNTS_PER_REV;
}

/**
 * @brief Mechanical angle in rad (0..2pi) of an ABI position, with the
 *        MPS linearization applied. ISR safe (float only, no locks).
 */
float as5047p_abi_mech_angle_rad(uint32_t counts);

/**
 * @brief Set up the qdec device and the index pulse interrupt.
 * @return 0 on success, -ENODEV if the qdec device is not ready.
 */
int as5047p_abi_init(void);

/**
 * @brief Preload the ABI counter with the absolute SPI angle so that the
 *        incremental position starts at the true mechanical angle.
 *        Requires as5047p_init() and as5047p_set_abi_4096().
 */
void as5047p_abi_sync_from_spi(void);

/** @brief Current ABI angle in degrees (0 if the fetch fails). */
double as5047p_abi_read_deg(void);

/**
 * @brief Apply the stored MPS linearization LUT (see mps_calib.h)
 *        to a raw angle.
 * @param raw_angle_deg Angle in degrees, 0..360.
 * @return Corrected angle wrapped to 0..360.
 */
float32_t as5047p_apply_linear_correction(float32_t raw_angle_deg);

#endif /* AS5047P_ABI_H */
