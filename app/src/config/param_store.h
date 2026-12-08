/*
 * Copyright (c) 2026 Paul Reisch
 *
 * SPDX-License-Identifier: Apache-2.0
 */
 
/**
 * @file Persistent parameter storage on the QSPI "storage" partition (NVS).
 *
 * Every record is stored as [header][payload][crc32]. The header holds a
 * magic number, a layout version and the payload length, so a record that
 * was written by an older firmware with a different struct layout is
 * rejected instead of being misinterpreted.
 */
 
#ifndef PARAM_STORE_H_
#define PARAM_STORE_H_
 
#include <stddef.h>
#include <stdint.h>
 
/*
 * NVS record IDs. Keep them stable: changing an ID orphans the stored data.
 * Leave gaps so new records can be grouped later.
 */
#define PARAM_ID_BOARD_INFO     0x0001  /* factory data, see board_info.h */
#define PARAM_ID_MPS_CALIB      0x0100  /* MPS (AS5047P) calibration LUT */
#define PARAM_ID_MOTOR_PARAMS   0x0200  /* motor parameters, see motor_params.h */
 
/* Largest payload a single record may hold */
#define PARAM_STORE_MAX_PAYLOAD 256
 
/**
 * @brief Mount the NVS file system on the storage partition.
 *
 * @return 0 on success, negative errno otherwise.
 */
int param_store_init(void);
 
/**
 * @brief Read and verify a record.
 *
 * @return 0 on success,
 *         -ENOENT   record does not exist,
 *         -EBADMSG  wrong magic or CRC mismatch,
 *         -EPROTO   layout version mismatch,
 *         -EMSGSIZE stored length differs from @p len,
 *         -EAGAIN   storage not mounted,
 *         other negative errno on flash errors.
 */
int param_store_read(uint16_t id, uint32_t magic, uint16_t version,
		     void *payload, size_t len);
 
/**
 * @brief Write a record (header, payload and CRC).
 *
 * Blocks while the flash is written, up to tens of ms if NVS has to erase a
 * sector. Never call it from the control loop or an ISR.
 *
 * @return 0 on success (also when the data was unchanged), negative errno
 *         otherwise.
 */
int param_store_write(uint16_t id, uint32_t magic, uint16_t version,
		      const void *payload, size_t len);
 
/**
 * @brief Delete a record.
 *
 * @return 0 on success, negative errno otherwise.
 */
int param_store_delete(uint16_t id);
 
#endif /* PARAM_STORE_H_ */
 