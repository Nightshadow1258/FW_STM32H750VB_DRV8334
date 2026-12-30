/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Shell commands for the AS5047P (MPS) sensor.
 *
 * Added to the "mps" command group created in config/mps_calib.c:
 *   mps angle [count] [interval_ms]
 *   mps regs
 *   mps magnet [seconds]
 */

#include <errno.h>
#include <stdlib.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "as5047p.h"
#include "as5047p_abi.h"

#define ANGLE_MAX_COUNT       10000
#define ANGLE_DEFAULT_INT_MS  100

#define MAGNET_MAX_S          120
#define MAGNET_SAMPLE_MS      5
#define MAGNET_PRINT_MS       500
#define MAGNET_SECTORS        16 /* one turn, to check that all of it was seen */
/* Not from the datasheet: warn before the AGC reaches its end (0 or 255) */
#define MAGNET_AGC_MARGIN     25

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

/* ---------------------------------------------------------------------- */
/* Register dump                                                          */
/* ---------------------------------------------------------------------- */

static void decode_reg(const struct shell *sh, uint16_t addr, uint16_t v)
{
	switch (addr) {
	case AS5047P_REG_ERRFL:
		if (v != 0) {
			shell_warn(sh, "             %s%s%s(now cleared)",
				   (v & AS5047P_ERRFL_PARERR) ? "PARERR " : "",
				   (v & AS5047P_ERRFL_INVCOMM) ? "INVCOMM " : "",
				   (v & AS5047P_ERRFL_FRERR) ? "FRERR " : "");
		}
		break;
	case AS5047P_REG_SETTINGS1:
		shell_print(sh, "             DIR %d, %s, DAEC %s, ABI %s, PWM %s",
			    (v & AS5047P_SETTINGS1_DIR) != 0,
			    (v & AS5047P_SETTINGS1_UVW_ABI) ? "UVW output" : "ABI output",
			    (v & AS5047P_SETTINGS1_DAECDIS) ? "off" : "on",
			    (v & AS5047P_SETTINGS1_ABIBIN) ? "binary" : "decimal",
			    (v & AS5047P_SETTINGS1_PWMON) ? "on" : "off");
		break;
	case AS5047P_REG_SETTINGS2:
		shell_print(sh, "             ABIRES %u, HYS %u, UVW pole pairs %u",
			    (v & AS5047P_SETTINGS2_ABIRES) >> 5, (v & AS5047P_SETTINGS2_HYS) >> 3,
			    MIN((v & AS5047P_SETTINGS2_UVWPP) + 1, 7));
		break;
	case AS5047P_REG_DIAAGC:
		shell_print(sh, "             MAGL %d, MAGH %d, COF %d, LF %d, AGC %u",
			    (v & AS5047P_DIAAGC_MAGL) != 0, (v & AS5047P_DIAAGC_MAGH) != 0,
			    (v & AS5047P_DIAAGC_COF) != 0, (v & AS5047P_DIAAGC_LF) != 0,
			    v & AS5047P_DIAAGC_AGC);
		break;
	case AS5047P_REG_ANGLEUNC:
	case AS5047P_REG_ANGLECOM:
		shell_print(sh, "             %.3f deg", (double)v * (360.0 / 16384.0));
		break;
	default:
		break;
	}
}

static int cmd_regs(const struct shell *sh, size_t argc, char **argv)
{
	int result = 0;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	for (size_t i = 0; i < as5047p_num_regs; i++) {
		const struct as5047p_reg_map *r = &as5047p_regs[i];
		uint16_t v;
		bool ef;
		int ret = as5047p_read_checked(r->addr, &v, &ef);

		if (ret != 0) {
			shell_error(sh, "%-9s 0x%04X: %s (%d)", r->name, r->addr,
				    ret == -EBADMSG ? "parity error" : "SPI error", ret);
			result = ret;
			continue;
		}
		shell_print(sh, "%-9s 0x%04X = 0x%04X%s", r->name, r->addr, v,
			    ef ? "  (error flag)" : "");
		decode_reg(sh, r->addr, v);
	}
	return result;
}

/* ---------------------------------------------------------------------- */
/* Magnet diagnostics                                                     */
/* ---------------------------------------------------------------------- */

struct magnet_reading {
	uint16_t diaagc;
	uint16_t mag;
	uint16_t angle;
};

static int read_magnet(const struct shell *sh, struct magnet_reading *m)
{
	int ret = as5047p_read_checked(AS5047P_REG_DIAAGC, &m->diaagc, NULL);

	if (ret == 0) {
		ret = as5047p_read_checked(AS5047P_REG_MAG, &m->mag, NULL);
	}
	if (ret == 0) {
		ret = as5047p_read_checked(AS5047P_REG_ANGLECOM, &m->angle, NULL);
	}
	if (ret != 0) {
		shell_error(sh, "Reading the sensor failed: %d (%s)", ret,
			    ret == -EBADMSG ? "parity error" : "SPI error");
		return ret;
	}
	/* Data line stuck: both patterns have valid parity */
	if (m->diaagc == 0 || m->diaagc == AS5047P_DATA_MASK) {
		shell_error(sh, "DIAAGC = 0x%04X: sensor not answering (supply, SPI wiring)",
			    m->diaagc);
		return -ENODEV;
	}
	return 0;
}

static void print_magnet(const struct shell *sh, const struct magnet_reading *m)
{
	shell_print(sh, "angle %7.2f deg | AGC %3u | MAG %5u%s%s%s%s",
		    (double)m->angle * (360.0 / 16384.0), m->diaagc & AS5047P_DIAAGC_AGC, m->mag,
		    (m->diaagc & AS5047P_DIAAGC_MAGL) ? " | MAGL: too weak" : "",
		    (m->diaagc & AS5047P_DIAAGC_MAGH) ? " | MAGH: too strong" : "",
		    (m->diaagc & AS5047P_DIAAGC_COF) ? " | COF: overflow" : "",
		    (m->diaagc & AS5047P_DIAAGC_LF) ? "" : " | LF = 0: not ready");
}

/* flags: DIAAGC error bits seen, lf_ok: LF was always set */
static void print_verdict(const struct shell *sh, uint16_t flags, bool lf_ok, uint16_t agc_min,
			  uint16_t agc_max)
{
	bool ok = true;

	if (!lf_ok) {
		shell_error(sh, "=> LF = 0: offset compensation not finished, values not valid");
		ok = false;
	}
	if (flags & AS5047P_DIAAGC_COF) {
		shell_error(sh, "=> CORDIC overflow: angle not reliable");
		ok = false;
	}
	if (flags & AS5047P_DIAAGC_MAGL) {
		shell_error(sh, "=> Field too weak: magnet too far away, off center, or missing");
		ok = false;
	}
	if (flags & AS5047P_DIAAGC_MAGH) {
		shell_error(sh, "=> Field too strong: magnet too close");
		ok = false;
	}
	if (!ok) {
		return;
	}
	if (agc_max > AS5047P_DIAAGC_AGC - MAGNET_AGC_MARGIN) {
		shell_warn(sh, "=> In range, but close to 'too weak': move the magnet closer");
	} else if (agc_min < MAGNET_AGC_MARGIN) {
		shell_warn(sh, "=> In range, but close to 'too strong': increase the air gap");
	} else {
		shell_print(sh, "=> Field strength OK (no sensor flags, AGC not near its limits)");
	}
}

static int cmd_magnet(const struct shell *sh, size_t argc, char **argv)
{
	struct magnet_reading m;
	unsigned long seconds = 0;

	if (argc > 1 && parse_ulong(sh, argv[1], MAGNET_MAX_S, &seconds) < 0) {
		return -EINVAL;
	}

	int ret = read_magnet(sh, &m);

	if (ret != 0) {
		return ret;
	}

	uint16_t agc_min = m.diaagc & AS5047P_DIAAGC_AGC, agc_max = agc_min;

	if (seconds == 0) {
		print_magnet(sh, &m);
		print_verdict(sh, m.diaagc, (m.diaagc & AS5047P_DIAAGC_LF) != 0, agc_min, agc_max);
		shell_print(sh, "Centering: 'mps magnet 10' and turn the shaft slowly by hand");
		return 0;
	}

	uint16_t mag_min = m.mag, mag_max = m.mag;
	uint16_t flags = 0;
	uint32_t sectors = 0;
	bool lf_ok = true;
	const int64_t end = k_uptime_get() + (int64_t)seconds * MSEC_PER_SEC;
	int64_t next_print = 0;

	shell_print(sh, "Turn the shaft slowly by hand, at least one full turn (%lu s) ...",
		    seconds);

	while (k_uptime_get() < end) {
		ret = read_magnet(sh, &m);
		if (ret != 0) {
			return ret;
		}

		const uint16_t agc = m.diaagc & AS5047P_DIAAGC_AGC;

		agc_min = MIN(agc_min, agc);
		agc_max = MAX(agc_max, agc);
		mag_min = MIN(mag_min, m.mag);
		mag_max = MAX(mag_max, m.mag);
		flags |= m.diaagc;
		lf_ok = lf_ok && (m.diaagc & AS5047P_DIAAGC_LF);
		sectors |= BIT(m.angle * MAGNET_SECTORS / 16384U);

		if (k_uptime_get() >= next_print) {
			next_print = k_uptime_get() + MAGNET_PRINT_MS;
			print_magnet(sh, &m);
		}
		k_msleep(MAGNET_SAMPLE_MS);
	}

	const unsigned int seen = __builtin_popcount(sectors);

	shell_print(sh, "AGC  min %u  max %u  (spread %u)", agc_min, agc_max, agc_max - agc_min);
	shell_print(sh, "MAG  min %u  max %u  (spread %u)", mag_min, mag_max, mag_max - mag_min);
	shell_print(sh, "Turn covered: %u of %u sectors", seen, MAGNET_SECTORS);
	print_verdict(sh, flags, lf_ok, agc_min, agc_max);
	if (seen < MAGNET_SECTORS) {
		shell_warn(sh, "=> Not a full turn: spread says nothing about centering yet");
	} else {
		shell_print(sh, "=> Centering: a centered, untilted magnet keeps AGC and MAG nearly "
				"constant. Adjust for the smallest spread.");
	}
	return 0;
}

SHELL_SUBCMD_ADD((mps), regs, NULL, "Dump all AS5047P registers", cmd_regs, 0, 0);
SHELL_SUBCMD_ADD((mps), magnet, NULL,
		 "Check the magnet (field strength flags, AGC, magnitude)\n"
		 "Usage: mps magnet [seconds]   (with time: monitor while turning the shaft)",
		 cmd_magnet, 1, 1);
SHELL_SUBCMD_ADD((mps), angle, NULL,
		 "Read current angle (SPI, ABI, linearized ABI)\n"
		 "Usage: mps angle [count] [interval_ms]   (default 1, 100 ms)",
		 cmd_angle, 1, 2);
