/*
 * Copyright (c) 2026 Paul Reisch
 *
 * SPDX-License-Identifier: Apache-2.0
 */
 
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
 
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/atomic.h>
 
#include "mps_calib.h"
#include "param_store.h"
 
LOG_MODULE_REGISTER(mps_calib, LOG_LEVEL_INF);
 
#define MPS_CALIB_MAGIC   0x4353504Du /* "MPSC" */
#define MPS_CALIB_VERSION 1
 
/*
 * Table measured with the characterization script, previously hard-coded in
 * as5047p.c. Only used by 'mps legacy' to migrate it into flash once.
 */
static const float legacy_lut[MPS_LUT_SIZE] = {
	0.000404f,   -2.431294f,  -5.089021f,  -8.636107f,
	-11.983723f, -15.152644f, -18.250239f, -20.732734f,
	-21.619773f, -20.150077f, -16.291087f, -10.822303f,
	-5.028875f,  -0.220283f,  2.687999f,   3.375851f,
	2.072639f,   -0.660724f,  -4.194493f,  -8.019444f,
	-11.800608f, -15.30694f,  -18.288365f, -20.393309f,
	-21.194315f, -20.32789f,  -17.686035f, -13.558797f,
	-8.648572f,  -3.951602f,  -0.551477f,  0.803817f,
};
 
/*
 * Two tables: the control loop reads tables[active_idx], a new calibration
 * is copied into the other one and then the index is switched atomically.
 */
static struct mps_calib tables[2];
static atomic_t active_idx = ATOMIC_INIT(0);
 
static struct mps_calib edit; /* modified by the shell, written on save */
static bool valid;
static bool dirty;
 
static void apply(const struct mps_calib *c)
{
	int next = !atomic_get(&active_idx);
 
	tables[next] = *c;
	atomic_set(&active_idx, next);
}
 
static const struct mps_calib *active(void)
{
	return &tables[atomic_get(&active_idx)];
}
 
int mps_calib_init(void)
{
	struct mps_calib loaded;
	int rc = param_store_read(PARAM_ID_MPS_CALIB, MPS_CALIB_MAGIC,
				  MPS_CALIB_VERSION, &loaded, sizeof(loaded));
 
	if (rc == 0) {
		valid = true;
		LOG_INF("MPS calibration loaded");
	} else {
		memset(&loaded, 0, sizeof(loaded));
		valid = false;
		LOG_WRN("No valid MPS calibration in flash (%d), running WITHOUT correction", rc);
	}
 
	apply(&loaded);
	edit = loaded;
	dirty = false;
 
	return 0;
}
 
const float *mps_calib_lut(void)
{
	return active()->lut;
}
 
bool mps_calib_valid(void)
{
	return valid;
}
 
/* ---------------------------------------------------------------------- */
/* Shell                                                                  */
/* ---------------------------------------------------------------------- */
 
static int parse_float(const char *s, float *out)
{
	char *end;
	float v;
 
	errno = 0;
	v = strtof(s, &end);
	if (end == s || *end != '\0' || errno != 0 || !isfinite(v)) {
		return -EINVAL;
	}
 
	*out = v;
	return 0;
}
 
static int parse_index(const char *s, unsigned long *out)
{
	char *end;
	unsigned long v = strtoul(s, &end, 10);
 
	if (end == s || *end != '\0' || v >= MPS_LUT_SIZE) {
		return -EINVAL;
	}
 
	*out = v;
	return 0;
}
 
static void print_table(const struct shell *sh, const struct mps_calib *c)
{
	for (int i = 0; i < MPS_LUT_SIZE; i += 4) {
		shell_print(sh, "[%2d] %10.6f  %10.6f  %10.6f  %10.6f", i,
			    (double)c->lut[i], (double)c->lut[i + 1],
			    (double)c->lut[i + 2], (double)c->lut[i + 3]);
	}
}
 
static int cmd_show(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
 
	shell_print(sh, "--- Active MPS LUT (%s) ---",
		    valid ? "from flash" : "NO CALIBRATION, zero correction");
	print_table(sh, active());
 
	if (dirty) {
		shell_warn(sh, "--- Pending changes (not saved) ---");
		print_table(sh, &edit);
	}
 
	return 0;
}
 
static int cmd_set(const struct shell *sh, size_t argc, char **argv)
{
	unsigned long idx;
	float v;
 
	ARG_UNUSED(argc);
 
	if (parse_index(argv[1], &idx)) {
		shell_error(sh, "Index must be 0..%d", MPS_LUT_SIZE - 1);
		return -EINVAL;
	}
	if (parse_float(argv[2], &v)) {
		shell_error(sh, "Invalid value '%s'", argv[2]);
		return -EINVAL;
	}
 
	edit.lut[idx] = v;
	dirty = true;
	return 0;
}
 
/* mps setn <start> <v0> [v1 ...]: set consecutive entries in one command */
static int cmd_setn(const struct shell *sh, size_t argc, char **argv)
{
	unsigned long start;
	size_t count = argc - 2;
	struct mps_calib tmp = edit;
 
	if (parse_index(argv[1], &start)) {
		shell_error(sh, "Start index must be 0..%d", MPS_LUT_SIZE - 1);
		return -EINVAL;
	}
	if (start + count > MPS_LUT_SIZE) {
		shell_error(sh, "Too many values: %u from index %lu (max index %d)",
			    (unsigned int)count, start, MPS_LUT_SIZE - 1);
		return -EINVAL;
	}
 
	/* Parse everything first, only apply if all values are valid */
	for (size_t i = 0; i < count; i++) {
		if (parse_float(argv[2 + i], &tmp.lut[start + i])) {
			shell_error(sh, "Invalid value '%s'", argv[2 + i]);
			return -EINVAL;
		}
	}
 
	edit = tmp;
	dirty = true;
	shell_print(sh, "Set %u entries from index %lu", (unsigned int)count, start);
	return 0;
}
 
static int cmd_clear(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
 
	memset(&edit, 0, sizeof(edit));
	dirty = true;
	shell_print(sh, "Pending table set to zero correction");
	return 0;
}
 
static int cmd_legacy(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
 
	memcpy(edit.lut, legacy_lut, sizeof(edit.lut));
	dirty = true;
	shell_print(sh, "Legacy table loaded into pending changes, run 'mps save' to store it");
	return 0;
}
 
/* Print a command that recreates the active table, handy as a backup */
static int cmd_dump(const struct shell *sh, size_t argc, char **argv)
{
	const struct mps_calib *c = active();
 
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
 
	shell_fprintf(sh, SHELL_NORMAL, "mps setn 0");
	for (int i = 0; i < MPS_LUT_SIZE; i++) {
		shell_fprintf(sh, SHELL_NORMAL, " %.6f", (double)c->lut[i]);
	}
	shell_fprintf(sh, SHELL_NORMAL, "\n");
 
	return 0;
}
 
static int cmd_save(const struct shell *sh, size_t argc, char **argv)
{
	int rc;
 
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
 
	rc = param_store_write(PARAM_ID_MPS_CALIB, MPS_CALIB_MAGIC,
			       MPS_CALIB_VERSION, &edit, sizeof(edit));
	if (rc) {
		shell_error(sh, "Save failed (%d)", rc);
		return rc;
	}
 
	apply(&edit);
	valid = true;
	dirty = false;
	shell_print(sh, "MPS calibration saved and active");
	return 0;
}
 
static int cmd_revert(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
 
	edit = *active();
	dirty = false;
	shell_print(sh, "Pending changes discarded");
	return 0;
}
 
/*
 * Extendable set: other modules add their own "mps" subcommands with
 * SHELL_SUBCMD_ADD((mps), ...), e.g. "mps angle" in sensors/as5047p_shell.c.
 */
SHELL_SUBCMD_SET_CREATE(sub_mps, (mps));

SHELL_SUBCMD_ADD((mps), show, NULL, "Show active (and pending) LUT", cmd_show, 0, 0);
SHELL_SUBCMD_ADD((mps), set, NULL, "Set one entry: mps set <index> <value>",
		 cmd_set, 3, 0);
SHELL_SUBCMD_ADD((mps), setn, NULL,
		 "Set entries from <start>: mps setn <start> <v0> [v1 ...]",
		 cmd_setn, 3, MPS_LUT_SIZE - 1);
SHELL_SUBCMD_ADD((mps), clear, NULL, "Set pending table to zero", cmd_clear, 0, 0);
SHELL_SUBCMD_ADD((mps), legacy, NULL, "Load the old hard-coded table into pending",
		 cmd_legacy, 0, 0);
SHELL_SUBCMD_ADD((mps), dump, NULL, "Print a 'mps setn' command for the active table",
		 cmd_dump, 0, 0);
SHELL_SUBCMD_ADD((mps), save, NULL, "Write pending table to flash and activate it",
		 cmd_save, 0, 0);
SHELL_SUBCMD_ADD((mps), revert, NULL, "Discard pending changes", cmd_revert, 0, 0);

SHELL_CMD_REGISTER(mps, &sub_mps, "MPS (AS5047P) sensor and calibration", cmd_show);
 