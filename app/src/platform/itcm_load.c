/*
 * Copyright (c) 2026 Paul Reisch
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Load the .itcm section (control ISR code) into ITCM.
 *
 * Zephyr copies .itcm only in XIP builds (arch/common/xip.c). This image is
 * loaded into AXI RAM by MCUboot (CONFIG_XIP=n), so nobody copies it and the
 * first jump into ITCM executes garbage. Copy it here, before any interrupt
 * that runs from ITCM is enabled. (.dtcm_bss is zeroed by z_bss_zero().)
 */

#include <string.h>

#include <zephyr/init.h>
#include <zephyr/linker/linker-defs.h>
#include <cmsis_core.h>

static int itcm_load(void)
{
	memcpy(&__itcm_start, &__itcm_load_start, (size_t)&__itcm_size);
	__DSB();
	__ISB();
	return 0;
}

SYS_INIT(itcm_load, EARLY, 0);
