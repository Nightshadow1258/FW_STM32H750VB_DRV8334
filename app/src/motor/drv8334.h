/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file TI DRV8334 three-phase smart gate driver - SPI driver.
 *
 * Shell commands ("gdu ..."): see drv8334_shell.c.
 */

#ifndef DRV8334_H
#define DRV8334_H

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>

/* SPI Protocol Definitions */
#define DRV8334_READ_BIT                0x8000
#define DRV8334_WRITE_BIT               0x0000
#define DRV8334_ADDR_MASK               0x7800
#define DRV8334_DATA_MASK               0x07FF

/* ================= STATUS REGISTERS (0x00 - 0x05) ================= */
#define DRV8334_REG_IC_STAT1            0x00
#define DRV8334_REG_IC_STAT2            0x01
#define DRV8334_REG_IC_STAT3            0x02
#define DRV8334_REG_IC_STAT4            0x03
#define DRV8334_REG_IC_STAT5            0x04
#define DRV8334_REG_IC_STAT6            0x05

/* ================= CONTROL REGISTERS (0x1A - 0x48) ================= */
#define DRV8334_REG_IC_CTRL1            0x1A
#define DRV8334_REG_IC_CTRL2            0x1B
#define DRV8334_REG_IC_CTRL3            0x1C
#define DRV8334_REG_GD_CTRL1            0x1E
#define DRV8334_REG_GD_CTRL2            0x1F
#define DRV8334_REG_GD_CTRL3            0x21
#define DRV8334_REG_GD_CTRL3B           0x22
#define DRV8334_REG_GD_CTRL4            0x23
#define DRV8334_REG_GD_CTRL5            0x24
#define DRV8334_REG_GD_CTRL6            0x25
#define DRV8334_REG_GD_CTRL7            0x26
#define DRV8334_REG_CSA_CTRL            0x29
#define DRV8334_REG_MON_CTRL1           0x2B
#define DRV8334_REG_MON_CTRL2           0x2C
#define DRV8334_REG_MON_CTRL3           0x2D
#define DRV8334_REG_MON_CTRL4           0x2E
#define DRV8334_REG_MON_CTRL5           0x2F
#define DRV8334_REG_MON_CTRL6           0x30
#define DRV8334_REG_DIAG_CTRL1          0x33
#define DRV8334_REG_SPI_TEST            0x36
#define DRV8334_REG_OTP_USR             0x48

/* Configuration Masks (Example) */
#define DRV8334_GDRV_CTRL_1_PWM_6X      0x0000
#define DRV8334_GDRV_CTRL_1_PWM_3X      0x0020

/* IC_CTRL2 (0x1B) fields */
#define DRV8334_IC_CTRL2_ENABLE_DRV     BIT(15) /* INHx/INLx control the gates */
#define DRV8334_IC_CTRL2_CSA_EN         BIT(11) /* CSA on (SOx Hi-Z when off) */
#define DRV8334_IC_CTRL2_LOCK_UNLOCK    (0x3U << 1)
#define DRV8334_IC_CTRL2_CLR_FLT        BIT(0)  /* self clearing */

/* CSA_CTRL (0x29) fields: AREF_DIV (bit 15), gain codes A/B/C (11:8, 7:4, 3:0) */
#define DRV8334_CSA_AREF_DIV_8          BIT(15) /* 0 = output centred at VREF/2 */
#define DRV8334_CSA_GAIN_A(code)        (((code) & 0xFU) << 8)
#define DRV8334_CSA_GAIN_B(code)        (((code) & 0xFU) << 4)
#define DRV8334_CSA_GAIN_C(code)        ((code) & 0xFU)
/* Gain codes: 0=5, 1=10, 2=12, 3=16, 4=20, 5=23, 6=25, 7=30, 8=40 V/V */
#define DRV8334_CSA_GAIN_CODE_40        0x8U

/* Gain used on this board: 40 V/V, with 1 mOhm shunts about +-41 A full scale */
#define DRV8334_CSA_GAIN_CODE           DRV8334_CSA_GAIN_CODE_40
#define DRV8334_CSA_GAIN_VV             40.0f

/* IC_STAT1 (0x00) fields */
#define DRV8334_IC_STAT1_FAULT          BIT(14)
#define DRV8334_IC_STAT1_WARN           BIT(13)

#define DRV8334_NUM_STAT_REGS           6 /* IC_STAT1..IC_STAT6 */

struct drv8334_config {
    struct spi_dt_spec spi;
    struct gpio_dt_spec nsleep;
    struct gpio_dt_spec drvoff;
    struct gpio_dt_spec nfault;
};

/** Board instance, built from the "drv8334" devicetree node. */
extern const struct drv8334_config drv_cfg;

/**
 * @brief Wake the device, write the register configuration, enable the
 *        current sense amplifiers and the gate driver (DRVOFF low).
 *
 * Waits the 100 us the CSAs need before their outputs may be sampled.
 *
 * @return 0, or the first SPI/register error.
 */
int drv8334_init(const struct drv8334_config *cfg);

int drv8334_reg_write(const struct drv8334_config *cfg, uint8_t addr, uint16_t data);
int drv8334_reg_read(const struct drv8334_config *cfg, uint8_t addr, uint16_t *data);

/** @brief Enable (true) or disable (false) the gate driver via DRVOFF. */
void drv8334_set_enabled(const struct drv8334_config *cfg, bool enable);

/**
 * @brief Bring the gate driver back after a shutdown: DRVOFF low, then
 *        IC_CTRL2 with ENABLE_DRV, CSA_EN and CLR_FLT. The device clears
 *        ENABLE_DRV whenever DRVOFF was high, so this is needed after every
 *        fault trip. Thread context only (SPI).
 */
int drv8334_enable_driver(const struct drv8334_config *cfg);

/** @brief Read IC_STAT1..IC_STAT6. Thread context only (SPI). */
int drv8334_read_status(const struct drv8334_config *cfg,
			uint16_t stat[DRV8334_NUM_STAT_REGS]);

/**
 * @brief Level of the nFAULT line (true = fault). The pin is used as the
 *        TIM1 break input, it is only read here, never reconfigured.
 */
bool drv8334_nfault_active(const struct drv8334_config *cfg);

#endif /* DRV8334_H */
