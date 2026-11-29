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

#include <arm_math.h>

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
