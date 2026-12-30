/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file AS5047P characterization capture.
 *
 * A rising edge on the "meas_trigger" GPIO, or "mps capture", starts a
 * capture of CONFIG_APP_AS5047P_CALIB_SAMPLES samples (ABI angle + SPI
 * angle) at CONFIG_APP_AS5047P_CALIB_INTERVAL_US; start and end are reported
 * on the shell. Sample count and interval must match the capture of the
 * STM32F405_DRV8424_Stepper project, whose "start_process" drives the trigger
 * and records the same run. "mps capdump" prints it as CSV (including the currently
 * stored linearization) for offline evaluation;
 * the resulting LUT is stored with the "mps" shell commands (mps_calib.h).
 *
 * Enabled with CONFIG_APP_AS5047P_CALIB.
 */

#ifndef AS5047P_CALIB_H
#define AS5047P_CALIB_H

#ifdef CONFIG_APP_AS5047P_CALIB

/**
 * @brief Arm the measurement trigger interrupt.
 *        Call after as5047p_init() and as5047p_abi_init().
 */
int as5047p_calib_init(void);

#else

static inline int as5047p_calib_init(void)
{
	return 0;
}

#endif /* CONFIG_APP_AS5047P_CALIB */

#endif /* AS5047P_CALIB_H */
