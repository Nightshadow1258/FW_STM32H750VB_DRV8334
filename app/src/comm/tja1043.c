/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

#include "tja1043.h"

#define TJA1043_NODE DT_NODELABEL(tja1043)
#define CAN_NODE     DT_PHANDLE(TJA1043_NODE, can)

/* Covers ERR_N settling (8 us), go-to-sleep hold (50 us) and wake time (50 us) */
#define TJA1043_SETTLE_US 100

#define LOOPBACK_ID         0x123
#define LOOPBACK_TIMEOUT    K_MSEC(100)

LOG_MODULE_REGISTER(tja1043, CONFIG_LOG_DEFAULT_LEVEL);

const struct tja1043_config can_cfg = {
    .can = DEVICE_DT_GET(CAN_NODE),
    .en = GPIO_DT_SPEC_GET(TJA1043_NODE, en_gpios),
    .standby = GPIO_DT_SPEC_GET(TJA1043_NODE, standby_gpios),
    .err = GPIO_DT_SPEC_GET(TJA1043_NODE, err_gpios),
    .wake = GPIO_DT_SPEC_GET(TJA1043_NODE, wake_gpios),
};

/* One transceiver on this board */
static struct {
    enum tja1043_mode mode;
    bool listen_from_normal;
    bool initialized;
    bool started;
    uint32_t bitrate;
    uint32_t bitrate_data;   /* 0: classic CAN */
    atomic_t tx_since_normal;
    atomic_t tx_ok;
    atomic_t tx_err;
    atomic_t state_changes;
} state = {
    .mode = TJA1043_MODE_STANDBY,
    .bitrate = DT_PROP(CAN_NODE, bitrate),
};

static K_MUTEX_DEFINE(lock);

CAN_MSGQ_DEFINE(loopback_msgq, 1);

static void tx_done(const struct device *dev, int error, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);

    atomic_inc(error == 0 ? &state.tx_ok : &state.tx_err);
}

/* Without a callback can_send() would wait forever for a dead controller */
static void loopback_tx_done(const struct device *dev, int error, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(error);
    ARG_UNUSED(user_data);
}

static void state_changed(const struct device *dev, enum can_state new_state,
                          struct can_bus_err_cnt err_cnt, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(new_state);
    ARG_UNUSED(err_cnt);
    ARG_UNUSED(user_data);

    atomic_inc(&state.state_changes);
}

static int controller_start(const struct tja1043_config *cfg)
{
    int ret = can_start(cfg->can);

    if (ret < 0 && ret != -EALREADY) {
        LOG_ERR("CAN controller start failed: %d", ret);
        return ret;
    }
    state.started = true;
    return 0;
}

static int controller_stop(const struct tja1043_config *cfg)
{
    int ret = can_stop(cfg->can);

    if (ret < 0 && ret != -EALREADY) {
        LOG_ERR("CAN controller stop failed: %d", ret);
        return ret;
    }
    state.started = false;
    return 0;
}

static int set_pins(const struct tja1043_config *cfg, bool standby, bool en)
{
    int ret;

    /* EN low before STB_N low, and STB_N high before EN high: the pins never
     * pass through the go-to-sleep combination (STB_N low, EN high). */
    if (!en) {
        ret = gpio_pin_set_dt(&cfg->en, 0);
        if (ret < 0) {
            return ret;
        }
    }
    ret = gpio_pin_set_dt(&cfg->standby, standby);
    if (ret < 0) {
        return ret;
    }
    if (en) {
        ret = gpio_pin_set_dt(&cfg->en, 1);
        if (ret < 0) {
            return ret;
        }
    }

    k_usleep(TJA1043_SETTLE_US);
    return 0;
}

static int change_mode(const struct tja1043_config *cfg, enum tja1043_mode mode)
{
    enum tja1043_mode old = state.mode;
    int ret;

    if (mode == old) {
        return 0;
    }

    switch (mode) {
    case TJA1043_MODE_NORMAL:
        ret = set_pins(cfg, false, true);
        atomic_clear(&state.tx_since_normal);
        break;
    case TJA1043_MODE_LISTEN_ONLY:
        ret = set_pins(cfg, false, false);
        state.listen_from_normal = (old == TJA1043_MODE_NORMAL);
        break;
    case TJA1043_MODE_STANDBY:
        ret = 0;
        if (old == TJA1043_MODE_SLEEP) {
            /* Only a rising edge on STB_N (or a wake-up) ends Sleep */
            ret = set_pins(cfg, false, false);
        }
        if (ret == 0) {
            ret = set_pins(cfg, true, false);
        }
        break;
    case TJA1043_MODE_SLEEP:
        ret = set_pins(cfg, true, false);
        if (ret == 0) {
            ret = set_pins(cfg, true, true);
        }
        break;
    default:
        return -EINVAL;
    }

    if (ret < 0) {
        LOG_ERR("Setting mode %d failed: %d", mode, ret);
        return ret;
    }
    state.mode = mode;

    /* A pending wake-up keeps the device in Standby */
    if (mode == TJA1043_MODE_SLEEP && tja1043_err_active(cfg) > 0) {
        ret = set_pins(cfg, true, false);
        state.mode = TJA1043_MODE_STANDBY;
        return ret < 0 ? ret : -EBUSY;
    }

    return 0;
}

static enum tja1043_flag visible_flag(void)
{
    switch (state.mode) {
    case TJA1043_MODE_NORMAL:
        return atomic_get(&state.tx_since_normal) ? TJA1043_FLAG_BUS_FAILURE
                                                  : TJA1043_FLAG_WAKE_SOURCE;
    case TJA1043_MODE_LISTEN_ONLY:
        return state.listen_from_normal ? TJA1043_FLAG_LOCAL_FAILURE
                                        : TJA1043_FLAG_PWON;
    default:
        return TJA1043_FLAG_WAKE;
    }
}

static int start_locked(const struct tja1043_config *cfg)
{
    int ret = change_mode(cfg, TJA1043_MODE_NORMAL);

    return ret < 0 ? ret : controller_start(cfg);
}

static int stop_locked(const struct tja1043_config *cfg)
{
    int ret = controller_stop(cfg);

    return ret < 0 ? ret : change_mode(cfg, TJA1043_MODE_STANDBY);
}

/* Controller must be stopped */
static int apply_bitrate(const struct tja1043_config *cfg, uint32_t bitrate,
                         uint32_t bitrate_data)
{
    int ret = can_set_mode(cfg->can, bitrate_data ? CAN_MODE_FD : CAN_MODE_NORMAL);

    if (ret < 0) {
        return ret;
    }
    ret = can_set_bitrate(cfg->can, bitrate);
    if (ret < 0 || bitrate_data == 0) {
        return ret;
    }
    return can_set_bitrate_data(cfg->can, bitrate_data);
}

int tja1043_init(const struct tja1043_config *cfg)
{
    int ret;

    if (!device_is_ready(cfg->can) || !gpio_is_ready_dt(&cfg->en) ||
        !gpio_is_ready_dt(&cfg->standby) || !gpio_is_ready_dt(&cfg->err) ||
        !gpio_is_ready_dt(&cfg->wake)) {
        return -ENODEV;
    }

    k_mutex_lock(&lock, K_FOREVER);

    ret = gpio_pin_configure_dt(&cfg->en, GPIO_OUTPUT_INACTIVE);
    if (ret == 0) {
        ret = gpio_pin_configure_dt(&cfg->standby, GPIO_OUTPUT_ACTIVE);
    }
    if (ret == 0) {
        ret = gpio_pin_configure_dt(&cfg->wake, GPIO_OUTPUT_INACTIVE);
    }
    if (ret == 0) {
        /* External 10k pull-up, ERR_N is too weak for an additional one */
        ret = gpio_pin_configure_dt(&cfg->err, GPIO_INPUT);
    }
    if (ret < 0) {
        LOG_ERR("Pin configuration failed: %d", ret);
        goto out;
    }
    state.mode = TJA1043_MODE_STANDBY;
    state.initialized = true;
    k_usleep(TJA1043_SETTLE_US);

    can_set_state_change_callback(cfg->can, state_changed, NULL);

    ret = change_mode(cfg, TJA1043_MODE_LISTEN_ONLY);
    if (ret < 0) {
        goto out;
    }
    LOG_INF("Power-on flag: %d", tja1043_err_active(cfg));

    ret = change_mode(cfg, TJA1043_MODE_NORMAL);
    if (ret < 0) {
        goto out;
    }
    /* Also set after power-on */
    LOG_INF("Local wake-up flag: %d", tja1043_err_active(cfg));

    ret = controller_start(cfg);
    if (ret < 0) {
        (void)change_mode(cfg, TJA1043_MODE_STANDBY);
    }

out:
    k_mutex_unlock(&lock);
    return ret;
}

int tja1043_set_mode(const struct tja1043_config *cfg, enum tja1043_mode mode)
{
    int ret = 0;

    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&lock, K_FOREVER);
    if (mode == TJA1043_MODE_STANDBY || mode == TJA1043_MODE_SLEEP) {
        ret = controller_stop(cfg);
    }
    if (ret == 0) {
        ret = change_mode(cfg, mode);
    }
    k_mutex_unlock(&lock);
    return ret;
}

int tja1043_start(const struct tja1043_config *cfg)
{
    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&lock, K_FOREVER);
    int ret = start_locked(cfg);
    k_mutex_unlock(&lock);
    return ret;
}

int tja1043_stop(const struct tja1043_config *cfg)
{
    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&lock, K_FOREVER);
    int ret = stop_locked(cfg);
    k_mutex_unlock(&lock);
    return ret;
}

int tja1043_set_bitrate(const struct tja1043_config *cfg, uint32_t bitrate,
                        uint32_t bitrate_data)
{
    if (bitrate < TJA1043_MIN_BITRATE || bitrate > TJA1043_MAX_BITRATE) {
        return -EINVAL;
    }
    if (bitrate_data != 0 &&
        (bitrate_data < bitrate || bitrate_data > TJA1043_MAX_BITRATE_DATA)) {
        return -EINVAL;
    }
    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&lock, K_FOREVER);

    bool was_started = state.started;
    int ret = controller_stop(cfg);

    if (ret == 0) {
        ret = apply_bitrate(cfg, bitrate, bitrate_data);
        if (ret == 0) {
            state.bitrate = bitrate;
            state.bitrate_data = bitrate_data;
        } else if (apply_bitrate(cfg, state.bitrate, state.bitrate_data) < 0) {
            LOG_ERR("Restoring the previous bitrate failed, controller stays stopped");
            was_started = false;
        }

        if (was_started) {
            int err = controller_start(cfg);

            ret = ret < 0 ? ret : err;
        }
    }

    k_mutex_unlock(&lock);
    return ret;
}

int tja1043_send(const struct tja1043_config *cfg, const struct can_frame *frame,
                 k_timeout_t timeout)
{
    if (state.mode != TJA1043_MODE_NORMAL) {
        return -ENETDOWN;
    }

    int ret = can_send(cfg->can, frame, timeout, tx_done, NULL);

    if (ret == 0) {
        atomic_set(&state.tx_since_normal, 1);
    }
    return ret;
}

int tja1043_err_active(const struct tja1043_config *cfg)
{
    return gpio_pin_get_dt(&cfg->err);
}

int tja1043_read_local_failure(const struct tja1043_config *cfg)
{
    int flag = -EIO;
    int ret;

    k_mutex_lock(&lock, K_FOREVER);

    if (!state.initialized || state.mode != TJA1043_MODE_NORMAL) {
        k_mutex_unlock(&lock);
        return -EPERM;
    }

    bool was_started = state.started;

    ret = controller_stop(cfg);
    if (ret == 0) {
        ret = change_mode(cfg, TJA1043_MODE_LISTEN_ONLY);
        if (ret == 0) {
            flag = tja1043_err_active(cfg);
            ret = change_mode(cfg, TJA1043_MODE_NORMAL);
        }
        if (ret == 0 && was_started) {
            ret = controller_start(cfg);
        }
    }

    k_mutex_unlock(&lock);
    return ret < 0 ? ret : flag;
}

int tja1043_wake_pulse(const struct tja1043_config *cfg)
{
    if (!state.initialized) {
        return -ENODEV;
    }

    int ret = gpio_pin_set_dt(&cfg->wake, 1);

    if (ret < 0) {
        return ret;
    }
    k_usleep(TJA1043_SETTLE_US);
    ret = gpio_pin_set_dt(&cfg->wake, 0);
    k_usleep(TJA1043_SETTLE_US);
    return ret;
}

int tja1043_loopback_test(const struct tja1043_config *cfg)
{
    const struct can_filter filter = {.id = LOOPBACK_ID, .mask = CAN_STD_ID_MASK};
    const struct can_frame tx = {
        .id = LOOPBACK_ID,
        .dlc = 8,
        .data = {0x55, 0xAA, 0x00, 0xFF, 0x12, 0x34, 0x56, 0x78},
    };
    struct can_frame rx;
    int filter_id = -1;
    int ret;
    int err;

    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&lock, K_FOREVER);

    bool was_started = state.started;
    enum tja1043_mode old_mode = state.mode;

    /* Sleep needs no change, the transmitter is off there as well */
    ret = controller_stop(cfg);
    if (ret == 0 && old_mode != TJA1043_MODE_SLEEP) {
        ret = change_mode(cfg, TJA1043_MODE_STANDBY);
    }
    if (ret < 0) {
        k_mutex_unlock(&lock);
        return ret;
    }

    /* Loopback + listen-only: TX pin stays recessive, RX pin is ignored */
    ret = can_set_mode(cfg->can, CAN_MODE_LOOPBACK | CAN_MODE_LISTENONLY);
    if (ret < 0) {
        goto restore;
    }

    k_msgq_purge(&loopback_msgq);
    filter_id = can_add_rx_filter_msgq(cfg->can, &loopback_msgq, &filter);
    if (filter_id < 0) {
        ret = filter_id;
        goto restore;
    }

    ret = can_start(cfg->can);
    if (ret < 0) {
        goto restore;
    }
    ret = can_send(cfg->can, &tx, LOOPBACK_TIMEOUT, loopback_tx_done, NULL);
    if (ret == 0) {
        ret = k_msgq_get(&loopback_msgq, &rx, LOOPBACK_TIMEOUT);
    }
    if (ret == 0 && (rx.id != tx.id || rx.dlc != tx.dlc ||
                     memcmp(rx.data, tx.data, can_dlc_to_bytes(tx.dlc)) != 0)) {
        ret = -EBADMSG;
    }

restore:
    (void)controller_stop(cfg);
    if (filter_id >= 0) {
        can_remove_rx_filter(cfg->can, filter_id);
    }

    err = apply_bitrate(cfg, state.bitrate, state.bitrate_data);
    if (err == 0 && old_mode != TJA1043_MODE_SLEEP) {
        err = change_mode(cfg, old_mode);
    }
    if (err == 0 && was_started) {
        err = controller_start(cfg);
    }
    if (err < 0) {
        LOG_ERR("Leaving loopback failed: %d", err);
    }

    k_mutex_unlock(&lock);
    return ret < 0 ? ret : err;
}

int tja1043_get_status(const struct tja1043_config *cfg, struct tja1043_status *status)
{
    if (!state.initialized) {
        return -ENODEV;
    }

    k_mutex_lock(&lock, K_FOREVER);

    int err = tja1043_err_active(cfg);

    if (err >= 0) {
        *status = (struct tja1043_status){
            .mode = state.mode,
            .flag = visible_flag(),
            .err_active = err > 0,
            .started = state.started,
            .fd = state.bitrate_data != 0,
            .bitrate = state.bitrate,
            .bitrate_data = state.bitrate_data,
            .tx_ok = (uint32_t)atomic_get(&state.tx_ok),
            .tx_err = (uint32_t)atomic_get(&state.tx_err),
            .state_changes = (uint32_t)atomic_get(&state.state_changes),
        };
    }

    k_mutex_unlock(&lock);
    return err < 0 ? err : 0;
}
