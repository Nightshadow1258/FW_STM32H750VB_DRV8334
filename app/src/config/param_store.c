/*
 * Copyright (c) 2026 Paul Reisch
 *
 * SPDX-License-Identifier: Apache-2.0
 */
 
#include <errno.h>
#include <string.h>
 
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/kvss/nvs.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/crc.h>
 
#include "param_store.h"
 
LOG_MODULE_REGISTER(param_store, LOG_LEVEL_INF);
 
/*
 * Number of flash sectors used by NVS. Must stay the same as in the old
 * storage_manager.c (8), otherwise NVS will not find the existing data.
 */
#define PARAM_STORE_SECTOR_COUNT 8
 
struct record_hdr {
	uint32_t magic;
	uint16_t version;
	uint16_t len;
} __packed;
 
#define CRC_SIZE   sizeof(uint32_t)
#define MAX_RECORD (sizeof(struct record_hdr) + PARAM_STORE_MAX_PAYLOAD + CRC_SIZE)
 
static struct nvs_fs fs;
static bool mounted;
static K_MUTEX_DEFINE(store_lock);
 
/* Shared scratch buffer, protected by store_lock */
static uint8_t scratch[MAX_RECORD] __aligned(4);
 
int param_store_init(void)
{
	struct flash_pages_info info;
	int rc;
 
	fs.flash_device = FIXED_PARTITION_DEVICE(storage_partition);
	if (!device_is_ready(fs.flash_device)) {
		LOG_ERR("Flash device %s not ready", fs.flash_device->name);
		return -ENODEV;
	}
 
	fs.offset = FIXED_PARTITION_OFFSET(storage_partition);
 
	rc = flash_get_page_info_by_offs(fs.flash_device, fs.offset, &info);
	if (rc) {
		LOG_ERR("Unable to get flash page info (%d)", rc);
		return rc;
	}
 
	fs.sector_size = info.size;
	fs.sector_count = PARAM_STORE_SECTOR_COUNT;
 
	rc = nvs_mount(&fs);
	if (rc) {
		LOG_ERR("NVS mount failed (%d)", rc);
		return rc;
	}
 
	mounted = true;
	LOG_INF("NVS mounted: %u sectors of %u bytes at offset 0x%lx",
		fs.sector_count, fs.sector_size, (long)fs.offset);
 
	return 0;
}
 
int param_store_read(uint16_t id, uint32_t magic, uint16_t version,
		     void *payload, size_t len)
{
	const size_t total = sizeof(struct record_hdr) + len + CRC_SIZE;
	struct record_hdr hdr;
	uint32_t crc_stored;
	ssize_t rc;
 
	if (!mounted) {
		return -EAGAIN;
	}
	if (len > PARAM_STORE_MAX_PAYLOAD) {
		return -EINVAL;
	}
 
	k_mutex_lock(&store_lock, K_FOREVER);
 
	rc = nvs_read(&fs, id, scratch, total);
	if (rc < 0) {
		goto out; /* -ENOENT if the record does not exist */
	}
	if ((size_t)rc != total) {
		rc = -EMSGSIZE;
		goto out;
	}
 
	memcpy(&hdr, scratch, sizeof(hdr));
	if (hdr.magic != magic) {
		rc = -EBADMSG;
		goto out;
	}
	if (hdr.version != version) {
		rc = -EPROTO;
		goto out;
	}
	if (hdr.len != len) {
		rc = -EMSGSIZE;
		goto out;
	}
 
	memcpy(&crc_stored, scratch + sizeof(hdr) + len, CRC_SIZE);
	if (crc32_ieee(scratch, sizeof(hdr) + len) != crc_stored) {
		rc = -EBADMSG;
		goto out;
	}
 
	memcpy(payload, scratch + sizeof(hdr), len);
	rc = 0;
 
out:
	k_mutex_unlock(&store_lock);
	return (int)rc;
}
 
int param_store_write(uint16_t id, uint32_t magic, uint16_t version,
		      const void *payload, size_t len)
{
	const size_t total = sizeof(struct record_hdr) + len + CRC_SIZE;
	const struct record_hdr hdr = {
		.magic = magic,
		.version = version,
		.len = (uint16_t)len,
	};
	uint32_t crc;
	ssize_t rc;
 
	if (!mounted) {
		return -EAGAIN;
	}
	if (len > PARAM_STORE_MAX_PAYLOAD) {
		return -EINVAL;
	}
 
	k_mutex_lock(&store_lock, K_FOREVER);
 
	memcpy(scratch, &hdr, sizeof(hdr));
	memcpy(scratch + sizeof(hdr), payload, len);
	crc = crc32_ieee(scratch, sizeof(hdr) + len);
	memcpy(scratch + sizeof(hdr) + len, &crc, CRC_SIZE);
 
	/* Returns the number of bytes written, or 0 if the data was unchanged */
	rc = nvs_write(&fs, id, scratch, total);
 
	k_mutex_unlock(&store_lock);
 
	if (rc < 0) {
		LOG_ERR("Writing record 0x%04x failed (%d)", id, (int)rc);
		return (int)rc;
	}
 
	return 0;
}
 
int param_store_delete(uint16_t id)
{
	int rc;
 
	if (!mounted) {
		return -EAGAIN;
	}
 
	k_mutex_lock(&store_lock, K_FOREVER);
	rc = nvs_delete(&fs, id);
	k_mutex_unlock(&store_lock);
 
	return rc;
}
 