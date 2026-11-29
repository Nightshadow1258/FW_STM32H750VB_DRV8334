/*
 * Copyright (c) 2026 Paul Reisch
 *
 * SPDX-License-Identifier: Apache-2.0
 */
 
/**
 * @file MPS (AS5047P) calibration data stored in the QSPI flash.
 *
 * Holds the 32-segment linearization lookup table. Without a valid record,
 * the table is all zeros (no correction) and a warning is logged.
 */
 
#ifndef MPS_CALIB_H_
#define MPS_CALIB_H_
 
#include <stdbool.h>
 
#define MPS_LUT_SIZE 32
 
/*
 * Stored layout. If you change this struct, increase MPS_CALIB_VERSION in
 * mps_calib.c, otherwise old records would be misread.
 */
struct mps_calib {
	float lut[MPS_LUT_SIZE]; /* correction in degrees per segment */
};
 
/**
 * @brief Load the calibration from flash. Falls back to zero correction
 *        (and logs a warning) if no valid record exists.
 *        Call after param_store_init().
 */
int mps_calib_init(void);
 
/**
 * @brief Active lookup table (MPS_LUT_SIZE entries).
 *
 * Safe to call from the control loop: saving a new calibration swaps the
 * table atomically, a reader never sees a half-updated table.
 */
const float *mps_calib_lut(void);
 
/** @brief True if the active table comes from a valid flash record. */
bool mps_calib_valid(void);
 
#endif /* MPS_CALIB_H_ */
 