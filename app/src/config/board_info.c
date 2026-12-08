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
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/version.h>
 
#if __has_include(<app_version.h>)
#include <app_version.h>
#endif
 
#include "board_info.h"
#include "param_store.h"
 
LOG_MODULE_REGISTER(board_info, LOG_LEVEL_INF);
 
#define BOARD_INFO_MAGIC   0x464E4942u /* "BINF" */
#define BOARD_INFO_VERSION 2

/* Version 1 layout (before vbus_nom_v), migrated on load */
struct board_info_v1 {
	char serial[BOARD_INFO_SERIAL_LEN];
	uint8_t hw_major;
	uint8_t hw_minor;
	uint8_t reserved[2];
	float shunt_mohm;
	float amp_gain;
	float vbus_min_v;
	float vbus_max_v;
};
 
#define MCUBOOT_IMAGE_MAGIC 0x96f3b83du
 
static struct board_info active; /* used by the firmware */
static struct board_info edit;   /* modified by the shell, written on save */
static bool valid;
static bool dirty;
static bool unlocked;
 
static void set_defaults(struct board_info *bi)
{
	memset(bi, 0, sizeof(*bi));
	strncpy(bi->serial, "UNSET", sizeof(bi->serial) - 1);
	bi->shunt_mohm = BOARD_INFO_DEFAULT_SHUNT_MOHM;
	bi->vbus_nom_v = BOARD_INFO_DEFAULT_VBUS_NOM_V;
}

/* Old record: copy the common fields, new fields get their defaults */
static int read_v1(struct board_info *bi)
{
	struct board_info_v1 old;
	int rc = param_store_read(PARAM_ID_BOARD_INFO, BOARD_INFO_MAGIC, 1,
				  &old, sizeof(old));

	if (rc == 0) {
		set_defaults(bi);
		memcpy(bi, &old, sizeof(old)); /* v1 is a prefix of v2 */
		LOG_WRN("Board info record v1 migrated: save it again to keep the new fields");
	}
	return rc;
}
 
int board_info_init(void)
{
	int rc = param_store_read(PARAM_ID_BOARD_INFO, BOARD_INFO_MAGIC,
				  BOARD_INFO_VERSION, &active, sizeof(active));

	if (rc == -EPROTO || rc == -EMSGSIZE) {
		rc = read_v1(&active);
	}
 
	if (rc == 0) {
		active.serial[sizeof(active.serial) - 1] = '\0';
		valid = true;
		LOG_INF("Board %s, HW %u.%u", active.serial,
			active.hw_major, active.hw_minor);
	} else {
		set_defaults(&active);
		valid = false;
		LOG_WRN("No valid board info in flash (%d), using defaults", rc);
	}
 
	edit = active;
	dirty = false;
 
	return 0;
}
 
const struct board_info *board_info_get(void)
{
	return &active;
}
 
bool board_info_valid(void)
{
	return valid;
}

float board_info_shunt_ohm(void)
{
	float mohm = active.shunt_mohm > 0.0f ? active.shunt_mohm
					      : BOARD_INFO_DEFAULT_SHUNT_MOHM;

	return mohm * 1e-3f;
}

float board_info_amp_gain(float fallback)
{
	return active.amp_gain > 0.0f ? active.amp_gain : fallback;
}

float board_info_vbus_nom(void)
{
	return active.vbus_nom_v > 0.0f ? active.vbus_nom_v
					: BOARD_INFO_DEFAULT_VBUS_NOM_V;
}
 
/* ---------------------------------------------------------------------- */
/* Live information                                                       */
/* ---------------------------------------------------------------------- */
 
/* Version of the signed image in slot 0, from its MCUboot header */
static int read_slot0_version(char *buf, size_t len)
{
	struct {
		uint32_t magic;
		uint32_t load_addr;
		uint16_t hdr_size;
		uint16_t protect_tlv_size;
		uint32_t img_size;
		uint32_t flags;
		uint8_t major;
		uint8_t minor;
		uint16_t revision;
		uint32_t build_num;
	} __packed hdr;
	const struct flash_area *fa;
	int rc;
 
	rc = flash_area_open(FIXED_PARTITION_ID(slot0_partition), &fa);
	if (rc) {
		return rc;
	}
 
	rc = flash_area_read(fa, 0, &hdr, sizeof(hdr));
	flash_area_close(fa);
	if (rc) {
		return rc;
	}
 
	if (hdr.magic != MCUBOOT_IMAGE_MAGIC) {
		return -ENOENT;
	}
 
	snprintk(buf, len, "%u.%u.%u+%u", hdr.major, hdr.minor,
		 hdr.revision, hdr.build_num);
	return 0;
}
 
static void print_uid(const struct shell *sh)
{
	uint8_t uid[16];
	char hex[2 * sizeof(uid) + 1];
	ssize_t n = hwinfo_get_device_id(uid, sizeof(uid));
 
	if (n <= 0) {
		shell_print(sh, "MCU UID       : n/a (%d)", (int)n);
		return;
	}
 
	for (ssize_t i = 0; i < n; i++) {
		snprintk(&hex[2 * i], 3, "%02X", uid[i]);
	}
	shell_print(sh, "MCU UID       : %s", hex);
}
 
/* ---------------------------------------------------------------------- */
/* Shell                                                                  */
/* ---------------------------------------------------------------------- */
 
static void print_stored(const struct shell *sh, const struct board_info *bi)
{
	shell_print(sh, "Serial        : %s", bi->serial);
	shell_print(sh, "HW revision   : %u.%u", bi->hw_major, bi->hw_minor);
	shell_print(sh, "Shunt         : %.3f mOhm", (double)bi->shunt_mohm);
	shell_print(sh, "Amp gain      : %.3f V/V", (double)bi->amp_gain);
	shell_print(sh, "Supply range  : %.1f ... %.1f V",
		    (double)bi->vbus_min_v, (double)bi->vbus_max_v);
	shell_print(sh, "Supply nominal: %.1f V", (double)bi->vbus_nom_v);
	if (bi->amp_gain <= 0.0f) {
		shell_print(sh, "                (gain 0: the gate driver setting is used)");
	}
}
 
static int cmd_show(const struct shell *sh, size_t argc, char **argv)
{
	char slot0_ver[24];
 
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
 
	shell_print(sh, "--- Board (flash) ---");
	print_stored(sh, &active);
	shell_print(sh, "Record        : %s", valid ? "valid" : "MISSING, defaults in use");
 
	if (dirty) {
		shell_warn(sh, "--- Pending changes (not saved) ---");
		print_stored(sh, &edit);
	}
	if (unlocked) {
		shell_warn(sh, "Board info is UNLOCKED");
	}
 
	shell_print(sh, "--- Firmware ---");
#ifdef APP_VERSION_STRING
	shell_print(sh, "App version   : %s", APP_VERSION_STRING);
#endif
#ifdef APP_BUILD_VERSION
	shell_print(sh, "App build     : %s", STRINGIFY(APP_BUILD_VERSION));
#endif
	if (read_slot0_version(slot0_ver, sizeof(slot0_ver)) == 0) {
		shell_print(sh, "Slot 0 image  : %s", slot0_ver);
	}
	shell_print(sh, "Zephyr        : %s", KERNEL_VERSION_STRING);
	shell_print(sh, "Built         : %s %s", __DATE__, __TIME__);
 
	shell_print(sh, "--- Chip ---");
	print_uid(sh);
 
	return 0;
}
 
static bool check_unlocked(const struct shell *sh)
{
	if (!unlocked) {
		shell_error(sh, "Board info is locked, run 'info unlock' first");
		return false;
	}
	return true;
}
 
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
 
static int cmd_unlock(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
 
	unlocked = true;
	shell_warn(sh, "Board info unlocked. Change values with 'info set ...', then 'info save'.");
	return 0;
}
 
static int cmd_lock(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
 
	unlocked = false;
	shell_print(sh, "Board info locked");
	return 0;
}
 
static int cmd_set_serial(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
 
	if (!check_unlocked(sh)) {
		return -EACCES;
	}
	if (strlen(argv[1]) >= sizeof(edit.serial)) {
		shell_error(sh, "Serial too long (max %u characters)",
			    (unsigned int)(sizeof(edit.serial) - 1));
		return -EINVAL;
	}
 
	memset(edit.serial, 0, sizeof(edit.serial));
	strncpy(edit.serial, argv[1], sizeof(edit.serial) - 1);
	dirty = true;
	return 0;
}
 
static int cmd_set_hw(const struct shell *sh, size_t argc, char **argv)
{
	char *end;
	unsigned long major, minor;
 
	ARG_UNUSED(argc);
 
	if (!check_unlocked(sh)) {
		return -EACCES;
	}
 
	major = strtoul(argv[1], &end, 10);
	if (end == argv[1] || *end != '.') {
		goto invalid;
	}
	minor = strtoul(end + 1, &end, 10);
	if (*end != '\0' || major > UINT8_MAX || minor > UINT8_MAX) {
		goto invalid;
	}
 
	edit.hw_major = (uint8_t)major;
	edit.hw_minor = (uint8_t)minor;
	dirty = true;
	return 0;
 
invalid:
	shell_error(sh, "Use <major>.<minor>, e.g. 1.0");
	return -EINVAL;
}
 
static int cmd_set_shunt(const struct shell *sh, size_t argc, char **argv)
{
	float v;
 
	ARG_UNUSED(argc);
 
	if (!check_unlocked(sh)) {
		return -EACCES;
	}
	if (parse_float(argv[1], &v) || v <= 0.0f) {
		shell_error(sh, "Invalid shunt value (mOhm, > 0)");
		return -EINVAL;
	}
 
	edit.shunt_mohm = v;
	dirty = true;
	return 0;
}
 
static int cmd_set_gain(const struct shell *sh, size_t argc, char **argv)
{
	float v;
 
	ARG_UNUSED(argc);
 
	if (!check_unlocked(sh)) {
		return -EACCES;
	}
	if (parse_float(argv[1], &v) || v <= 0.0f) {
		shell_error(sh, "Invalid gain (V/V, > 0)");
		return -EINVAL;
	}
 
	edit.amp_gain = v;
	dirty = true;
	return 0;
}
 
static int cmd_set_vbus(const struct shell *sh, size_t argc, char **argv)
{
	float vmin, vmax, vnom = edit.vbus_nom_v;
 
	if (!check_unlocked(sh)) {
		return -EACCES;
	}
	if (parse_float(argv[1], &vmin) || parse_float(argv[2], &vmax) ||
	    (argc > 3 && parse_float(argv[3], &vnom)) ||
	    vmin < 0.0f || vmax <= vmin || vnom < vmin || vnom > vmax) {
		shell_error(sh, "Use: info set vbus <min> <max> [nominal] (V, min <= nominal <= max)");
		return -EINVAL;
	}
 
	edit.vbus_min_v = vmin;
	edit.vbus_max_v = vmax;
	edit.vbus_nom_v = vnom;
	dirty = true;
	return 0;
}
 
static int cmd_save(const struct shell *sh, size_t argc, char **argv)
{
	int rc;
 
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
 
	if (!check_unlocked(sh)) {
		return -EACCES;
	}
 
	rc = param_store_write(PARAM_ID_BOARD_INFO, BOARD_INFO_MAGIC,
			       BOARD_INFO_VERSION, &edit, sizeof(edit));
	if (rc) {
		shell_error(sh, "Save failed (%d)", rc);
		return rc;
	}
 
	active = edit;
	valid = true;
	dirty = false;
	unlocked = false;
	shell_print(sh, "Board info saved, locked again");
	return 0;
}
 
static int cmd_revert(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
 
	edit = active;
	dirty = false;
	shell_print(sh, "Pending changes discarded");
	return 0;
}
 
SHELL_STATIC_SUBCMD_SET_CREATE(sub_info_set,
	SHELL_CMD_ARG(serial, NULL, "Serial number: info set serial <text>",
		      cmd_set_serial, 2, 0),
	SHELL_CMD_ARG(hw, NULL, "HW revision: info set hw <major>.<minor>",
		      cmd_set_hw, 2, 0),
	SHELL_CMD_ARG(shunt, NULL, "Shunt resistance: info set shunt <mOhm>",
		      cmd_set_shunt, 2, 0),
	SHELL_CMD_ARG(gain, NULL, "Current amp gain: info set gain <V/V>",
		      cmd_set_gain, 2, 0),
	SHELL_CMD_ARG(vbus, NULL,
		      "Supply range: info set vbus <min V> <max V> [nominal V]",
		      cmd_set_vbus, 3, 1),
	SHELL_SUBCMD_SET_END
);
 
SHELL_STATIC_SUBCMD_SET_CREATE(sub_info,
	SHELL_CMD(show, NULL, "Show board, firmware and chip info", cmd_show),
	SHELL_CMD(unlock, NULL, "Allow changes to the board info", cmd_unlock),
	SHELL_CMD(lock, NULL, "Lock the board info again", cmd_lock),
	SHELL_CMD(set, &sub_info_set, "Change a value (needs unlock)", NULL),
	SHELL_CMD(save, NULL, "Write pending changes to flash (needs unlock)", cmd_save),
	SHELL_CMD(revert, NULL, "Discard pending changes", cmd_revert),
	SHELL_SUBCMD_SET_END
);
 
SHELL_CMD_REGISTER(info, &sub_info, "Board information", cmd_show);
 