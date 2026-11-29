/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Shell commands for the AS5047P (MPS) sensor.
 *
 * Added to the "mps" command group created in config/mps_calib.c:
 *   mps angle [count] [interval_ms]
 */

#include <errno.h>
#include <stdlib.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "as5047p.h"
#include "as5047p_abi.h"

#define ANGLE_MAX_COUNT       10000
#define ANGLE_DEFAULT_INT_MS  100

static int parse_ulong(const struct shell *sh, const char *s, unsigned long max,
		       unsigned long *out)
{
	char *end;
	unsigned long v = strtoul(s, &end, 10);

	if (*s == '\0' || *end != '\0' || v == 0 || v > max) {
		shell_error(sh, "Invalid value '%s' (1..%lu)", s, max);
		return -EINVAL;
	}
	*out = v;
	return 0;
}

static void print_angle(const struct shell *sh)
{
	uint16_t frame = as5047p_read_reg(AS5047P_REG_ANGLECOM);
	uint16_t raw = frame & AS5047P_DATA_MASK;
	float spi_deg = (float)raw * (360.0f / 16384.0f);
	float abi_deg = (float)as5047p_abi_read_deg();
	float lin_deg = as5047p_apply_linear_correction(abi_deg);

	shell_print(sh, "SPI %5u raw  %8.3f deg | ABI %8.3f deg | ABI lin %8.3f deg",
		    raw, (double)spi_deg, (double)abi_deg, (double)lin_deg);

	if (frame & AS5047P_ERROR_FLAG) {
		/* Reading ERRFL also clears the error flag */
		uint16_t errfl = as5047p_read_reg(AS5047P_REG_ERRFL) & AS5047P_DATA_MASK;

		shell_warn(sh, "  error flag set, ERRFL = 0x%04X", errfl);
	}
}

static int cmd_angle(const struct shell *sh, size_t argc, char **argv)
{
	unsigned long count = 1;
	unsigned long interval_ms = ANGLE_DEFAULT_INT_MS;

	if (argc > 1 && parse_ulong(sh, argv[1], ANGLE_MAX_COUNT, &count) < 0) {
		return -EINVAL;
	}
	if (argc > 2 && parse_ulong(sh, argv[2], 60000, &interval_ms) < 0) {
		return -EINVAL;
	}

	for (unsigned long i = 0; i < count; i++) {
		if (i > 0) {
			k_msleep(interval_ms);
		}
		print_angle(sh);
	}

	return 0;
}

SHELL_SUBCMD_ADD((mps), angle, NULL,
		 "Read current angle (SPI, ABI, linearized ABI)\n"
		 "Usage: mps angle [count] [interval_ms]   (default 1, 100 ms)",
		 cmd_angle, 1, 2);
