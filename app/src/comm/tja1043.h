/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file NXP TJA1043 CAN transceiver and the CAN controller behind it.
 *
 * Frames are received with the regular Zephyr API on cfg->can
 * (can_add_rx_filter_msgq() and friends).
 *
 * ERR_N has to be polled: PD4 shares EXTI line 4 with the encoder index
 * input (PB4), so it cannot be used as an interrupt.
 *
 * Shell commands ("can ..."): see tja1043_shell.c.
 */

#ifndef TJA1043_H
#define TJA1043_H

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/gpio.h>

#define TJA1043_MIN_BITRATE         40000   /* Limited by the TXD dominant time-out */
#define TJA1043_MAX_BITRATE         1000000
#define TJA1043_MAX_BITRATE_DATA    5000000

struct tja1043_config {
    const struct device *can;
    struct gpio_dt_spec en;
    struct gpio_dt_spec standby;
    struct gpio_dt_spec err;
    struct gpio_dt_spec wake;
};

enum tja1043_mode {
    TJA1043_MODE_STANDBY,
    TJA1043_MODE_LISTEN_ONLY,
    TJA1043_MODE_NORMAL,
    TJA1043_MODE_SLEEP,
};

/** Internal flag currently visible on ERR_N (datasheet table 6). */
enum tja1043_flag {
    TJA1043_FLAG_WAKE,           /* Standby, Sleep */
    TJA1043_FLAG_PWON,           /* Listen-only, not coming from Normal */
    TJA1043_FLAG_LOCAL_FAILURE,  /* Listen-only, coming from Normal */
    TJA1043_FLAG_WAKE_SOURCE,    /* Normal, nothing transmitted yet */
    TJA1043_FLAG_BUS_FAILURE,    /* Normal, after transmitting */
};

struct tja1043_status {
    enum tja1043_mode mode;      /* Last commanded mode */
    enum tja1043_flag flag;
    bool err_active;             /* ERR_N is low: "flag" is set */
    bool started;                /* CAN controller is running */
    bool fd;
    uint32_t bitrate;
    uint32_t bitrate_data;
    uint32_t tx_ok;
    uint32_t tx_err;
    uint32_t state_changes;
};

/** Board instance, built from the "tja1043" devicetree node. */
extern const struct tja1043_config can_cfg;

/**
 * @brief Configure the pins, report the power-on and wake-up flags and
 *        join the bus (Normal mode, controller started).
 */
int tja1043_init(const struct tja1043_config *cfg);

/**
 * @brief Change the transceiver mode.
 *
 * The CAN controller is stopped before entering Standby or Sleep.
 *
 * @return 0 on success, -EBUSY if Sleep was refused because of a pending
 *         wake-up (the device is then in Standby), other negative error.
 */
int tja1043_set_mode(const struct tja1043_config *cfg, enum tja1043_mode mode);

/** @brief Enter Normal mode and start the CAN controller. */
int tja1043_start(const struct tja1043_config *cfg);

/** @brief Stop the CAN controller and enter Standby. */
int tja1043_stop(const struct tja1043_config *cfg);

/**
 * @brief Change the bitrate. A running controller is restarted.
 *
 * @param bitrate      Nominal (arbitration phase) bitrate in bit/s.
 * @param bitrate_data Data phase bitrate in bit/s, 0 for classic CAN.
 */
int tja1043_set_bitrate(const struct tja1043_config *cfg, uint32_t bitrate,
                        uint32_t bitrate_data);

/**
 * @brief Queue a frame. The result ends up in the tx_ok/tx_err counters.
 *
 * Without another node to acknowledge, a frame is repeated until the
 * controller is stopped.
 *
 * @return 0 if queued, -ENETDOWN if not in Normal mode or not started,
 *         -EAGAIN if all TX buffers stayed full, other negative error.
 */
int tja1043_send(const struct tja1043_config *cfg, const struct can_frame *frame,
                 k_timeout_t timeout);

/** @brief Check if ERR_N is asserted. @return 1, 0 or negative error. */
int tja1043_err_active(const struct tja1043_config *cfg);

/**
 * @brief Read the local failure flag. Leaves the bus for a moment and
 *        clears the flag if the failure is gone.
 *
 * @return 1 if set, 0 if clear, -EPERM if not in Normal mode, other
 *         negative error.
 */
int tja1043_read_local_failure(const struct tja1043_config *cfg);

/**
 * @brief Send a pulse on WAKE.
 *
 * WAKE switches at VBAT - 2.5 V, so the 3.3 V GPIO only has an effect
 * with VBAT (VDC on this board) below about 5 V.
 */
int tja1043_wake_pulse(const struct tja1043_config *cfg);

/**
 * @brief Internal loopback test of the CAN controller. The transceiver
 *        stays in Standby, so nothing reaches the bus.
 */
int tja1043_loopback_test(const struct tja1043_config *cfg);

int tja1043_get_status(const struct tja1043_config *cfg, struct tja1043_status *status);

#endif /* TJA1043_H */
