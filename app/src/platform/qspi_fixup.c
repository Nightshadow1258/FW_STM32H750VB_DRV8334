/*
 * Copyright (c) 2026 Paul Reisch
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file QUADSPI cleanup after MCUboot.
 *
 * MCUboot leaves the QUADSPI peripheral in memory-mapped mode. In that mode
 * the peripheral stays BUSY, and HAL_QSPI_Init() in the flash driver runs
 * into a timeout ("Flash device not ready"). A reset of the peripheral via
 * the RCC ends memory-mapped mode cleanly.
 *
 * This runs in PRE_KERNEL_1, well before the flash driver (POST_KERNEL).
 */

#include <stdint.h>

#include <zephyr/init.h>
#include <zephyr/sys/util.h>
#include <stm32_ll_bus.h>

/* QUADSPI memory-mapped window on the STM32H7 */
#define QSPI_MM_START 0x90000000UL
#define QSPI_MM_END   0xA0000000UL

static int qspi_reset_after_mcuboot(void)
{
	uintptr_t self = (uintptr_t)&qspi_reset_after_mcuboot;

	/*
	 * Safety net: if this image ever runs from the QSPI window again (XIP),
	 * resetting the peripheral would pull the code out from under the CPU.
	 * Skip the reset in that case.
	 */
	if (self >= QSPI_MM_START && self < QSPI_MM_END) {
		return 0;
	}

	LL_AHB3_GRP1_ForceReset(LL_AHB3_GRP1_PERIPH_QSPI);
	LL_AHB3_GRP1_ReleaseReset(LL_AHB3_GRP1_PERIPH_QSPI);

	return 0;
}

SYS_INIT(qspi_reset_after_mcuboot, PRE_KERNEL_1, 0);