/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file AS5047P magnetic position sensor - SPI register driver.
 *
 * The SPI bus (spi3) and the chip select (as5047p_cs) come from the
 * devicetree and are owned by this module. Call as5047p_init() once
 * before any other function.
 *
 * ABI (incremental) output handling: see as5047p_abi.h.
 * Characterization capture:          see as5047p_calib.h.
 */

#ifndef AS5047P_H
#define AS5047P_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Register addresses (datasheet DS000324 v2-00, figures 18 and 25).
 * Other addresses do not exist: reading one sets ERRFL.INVCOMM. */
#define AS5047P_REG_ERRFL     0x0001
#define AS5047P_REG_PROG      0x0003
#define AS5047P_REG_ZPOSM     0x0016
#define AS5047P_REG_ZPOSL     0x0017
#define AS5047P_REG_SETTINGS1 0x0018
#define AS5047P_REG_SETTINGS2 0x0019
#define AS5047P_REG_DIAAGC    0x3FFC
#define AS5047P_REG_MAG       0x3FFD
#define AS5047P_REG_ANGLEUNC  0x3FFE
#define AS5047P_REG_ANGLECOM  0x3FFF

/* ERRFL bits, cleared by reading the register */
#define AS5047P_ERRFL_PARERR  0x0004 /* parity error */
#define AS5047P_ERRFL_INVCOMM 0x0002 /* invalid register address */
#define AS5047P_ERRFL_FRERR   0x0001 /* SPI framing error */

/* SETTINGS1 bits */
#define AS5047P_SETTINGS1_PWMON      0x0080 /* PWM output enable */
#define AS5047P_SETTINGS1_DATASELECT 0x0040 /* 0x3FFF returns: 0 = DAEC, 1 = CORDIC angle */
#define AS5047P_SETTINGS1_ABIBIN     0x0020 /* ABI steps: 0 = decimal, 1 = binary */
#define AS5047P_SETTINGS1_DAECDIS    0x0010 /* dynamic angle error compensation off */
#define AS5047P_SETTINGS1_UVW_ABI    0x0008 /* 0 = ABI, 1 = UVW operating */
#define AS5047P_SETTINGS1_DIR        0x0004 /* rotation direction */

/* SETTINGS2 fields */
#define AS5047P_SETTINGS2_ABIRES 0x00E0 /* ABI resolution */
#define AS5047P_SETTINGS2_HYS    0x0018 /* hysteresis */
#define AS5047P_SETTINGS2_UVWPP  0x0007 /* UVW pole pairs - 1 */

/* DIAAGC bits */
#define AS5047P_DIAAGC_MAGL 0x0800 /* field too low, AGC = 0xFF */
#define AS5047P_DIAAGC_MAGH 0x0400 /* field too high, AGC = 0x00 */
#define AS5047P_DIAAGC_COF  0x0200 /* CORDIC overflow: angle not reliable */
#define AS5047P_DIAAGC_LF   0x0100 /* internal offset compensation finished */
#define AS5047P_DIAAGC_AGC  0x00FF /* automatic gain control value */

/* SPI Command Bits */
#define AS5047P_CMD_READ 0x4000
#define AS5047P_CMD_WRITE 0x0000
#define AS5047P_CMD_PARITY_MASK 0x8000

#define AS5047P_MAX_SPI_FREQ 10000000 /* 10 MHz max */
#define AS5047P_POWER_UP_DELAY_MS 10  /* Power-up stabilization delay */

#define AS5047P_DATA_MASK  0x3FFF /* 14 data bits */
#define AS5047P_ERROR_FLAG 0x4000

/** @brief Check SPI bus and CS GPIO, configure CS inactive. */
int as5047p_init(void);

/** @brief Read a register; returns the raw 16-bit frame (parity, EF, data). */
uint16_t as5047p_read_reg(uint16_t reg);

/**
 * @brief Read a register and check the answer.
 * @param data 14 data bits.
 * @param ef   Error flag of the frame: an error since the last ERRFL read (may be NULL).
 * @return 0, the negative error of spi_transceive(), or -EBADMSG on a parity
 *         error. A dead sensor (all 0 or all 1) has valid parity: the caller
 *         must check the data, e.g. DIAAGC is never 0 or 0x3FFF.
 */
int as5047p_read_checked(uint16_t reg, uint16_t *data, bool *ef);

/** @brief Write a register (14 data bits). */
int as5047p_write_reg(uint16_t reg, uint16_t data);

/** @brief Compensated angle (ANGLECOM), 14 bit, 0..16383. */
uint16_t as5047p_read_angle_raw(void);

/** @brief Compensated angle in degrees, 0..360. */
float as5047p_get_angle_degrees(void);

/** @brief Configure the ABI output for 4096 steps / 1024 pulses per rev. */
int as5047p_set_abi_4096(void);

struct as5047p_reg_map {
	uint16_t addr;
	const char *name;
};

/** @brief All registers of the sensor, ERRFL first. */
extern const struct as5047p_reg_map as5047p_regs[];
extern const size_t as5047p_num_regs;

/** @brief Print all registers to the console. */
void as5047p_dump_registers(void);

#endif /* AS5047P_H */
