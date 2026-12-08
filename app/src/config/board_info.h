/*
 * Copyright (c) 2026 Paul Reisch
 *
 * SPDX-License-Identifier: Apache-2.0
 */
 
/**
 * @file Board information (factory data) stored in the QSPI flash.
 *
 * Stored: serial number, hardware revision and hardware variant data that
 * the firmware needs for correct scaling (shunt, amplifier gain, supply
 * range). Read live, never stored: firmware version, build info, MCU UID.
 *
 * Writing requires "info unlock" first, to prevent accidental changes.
 */
 
#ifndef BOARD_INFO_H_
#define BOARD_INFO_H_
 
#include <stdbool.h>
#include <stdint.h>
 
#define BOARD_INFO_SERIAL_LEN 24
 
/*
 * Stored layout. If you change this struct, increase BOARD_INFO_VERSION in
 * board_info.c, otherwise old records would be misread.
 */
struct board_info {
	char serial[BOARD_INFO_SERIAL_LEN]; /* zero terminated */
	uint8_t hw_major;
	uint8_t hw_minor;
	uint8_t reserved[2];
	float shunt_mohm;   /* current shunt resistance in mOhm */
	float amp_gain;     /* current sense amplifier gain in V/V */
	float vbus_min_v;   /* allowed supply range in V */
	float vbus_max_v;
	float vbus_nom_v;   /* nominal bus voltage in V (no VBUS sense on HW 1.0) */
};

/* Defaults used while a value is 0 (not set) */
#define BOARD_INFO_DEFAULT_SHUNT_MOHM 1.0f  /* BVN-M-R001 */
#define BOARD_INFO_DEFAULT_VBUS_NOM_V 12.0f
 
/**
 * @brief Load the board info from flash. Falls back to defaults (and logs a
 *        warning) if no valid record exists. Call after param_store_init().
 */
int board_info_init(void);
 
/** @brief Active board info (stored values or defaults). */
const struct board_info *board_info_get(void);
 
/** @brief True if the active values come from a valid flash record. */
bool board_info_valid(void);

/** @brief Shunt resistance in Ohm: stored value, or the 1 mOhm default. */
float board_info_shunt_ohm(void);

/**
 * @brief Current amplifier gain in V/V: stored value, or @p fallback (the
 *        gain programmed into the gate driver) when none is stored.
 */
float board_info_amp_gain(float fallback);

/** @brief Nominal bus voltage in V: stored value, or the 12 V default. */
float board_info_vbus_nom(void);
 
#endif /* BOARD_INFO_H_ */
 