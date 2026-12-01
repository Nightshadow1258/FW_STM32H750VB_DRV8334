/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Shell commands for the CAN interface ("can ...").
 *
 * Do not enable CONFIG_CAN_SHELL: it registers the same root command.
 */

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "tja1043.h"

#define SEND_MAX_BYTES        32
#define SEND_TIMEOUT          K_MSEC(100)
#define SEND_RESULT_WAIT_MS   50

#define DUMP_MAX_COUNT        10000
#define DUMP_MAX_TIMEOUT_MS   60000
#define DUMP_DEFAULT_COUNT    10
#define DUMP_DEFAULT_TIMEOUT  5000

CAN_MSGQ_DEFINE(dump_msgq, 32);

static const char *const mode_names[] = {
    [TJA1043_MODE_STANDBY] = "standby",
    [TJA1043_MODE_LISTEN_ONLY] = "listen",
    [TJA1043_MODE_NORMAL] = "normal",
    [TJA1043_MODE_SLEEP] = "sleep",
};

static const char *const flag_names[] = {
    [TJA1043_FLAG_WAKE] = "wake-up request",
    [TJA1043_FLAG_PWON] = "power-on",
    [TJA1043_FLAG_LOCAL_FAILURE] = "local failure",
    [TJA1043_FLAG_WAKE_SOURCE] = "local wake-up / power-on",
    [TJA1043_FLAG_BUS_FAILURE] = "bus failure",
};

static const char *can_state_name(enum can_state state)
{
    switch (state) {
    case CAN_STATE_ERROR_ACTIVE: return "error-active";
    case CAN_STATE_ERROR_WARNING: return "error-warning";
    case CAN_STATE_ERROR_PASSIVE: return "error-passive";
    case CAN_STATE_BUS_OFF: return "bus-off";
    case CAN_STATE_STOPPED: return "stopped";
    default: return "unknown";
    }
}

static int parse_ulong(const struct shell *sh, const char *s, int base,
                       unsigned long max, unsigned long *out)
{
    char *end;

    errno = 0;
    *out = strtoul(s, &end, base);
    if (*s == '\0' || *s == '-' || *end != '\0' || errno != 0 || *out > max) {
        shell_error(sh, "Invalid value '%s'", s);
        return -EINVAL;
    }
    return 0;
}

static int report(const struct shell *sh, const char *what, int ret)
{
    if (ret < 0) {
        shell_error(sh, "%s failed: %d", what, ret);
    } else {
        shell_print(sh, "%s done", what);
    }
    return ret;
}

static int cmd_can_status(const struct shell *sh, size_t argc, char **argv)
{
    struct tja1043_status st;
    struct can_bus_err_cnt err_cnt;
    enum can_state can_state;

    int ret = tja1043_get_status(&can_cfg, &st);
    if (ret < 0) {
        shell_error(sh, "Transceiver status failed: %d", ret);
        return ret;
    }

    shell_print(sh, "Transceiver : %s", mode_names[st.mode]);
    shell_print(sh, "ERR         : %s (%s)", st.err_active ? "set" : "clear",
                flag_names[st.flag]);
    if (st.fd) {
        shell_print(sh, "Bitrate     : %u / %u bit/s (CAN FD)", st.bitrate, st.bitrate_data);
    } else {
        shell_print(sh, "Bitrate     : %u bit/s (classic)", st.bitrate);
    }

    ret = can_get_state(can_cfg.can, &can_state, &err_cnt);
    if (ret < 0) {
        shell_error(sh, "Controller state failed: %d", ret);
        return ret;
    }
    shell_print(sh, "Controller  : %s, TEC %u, REC %u", can_state_name(can_state),
                err_cnt.tx_err_cnt, err_cnt.rx_err_cnt);
    shell_print(sh, "TX          : %u ok, %u failed", st.tx_ok, st.tx_err);
    shell_print(sh, "State chg.  : %u", st.state_changes);
    return 0;
}

static int cmd_can_start(const struct shell *sh, size_t argc, char **argv)
{
    return report(sh, "Start", tja1043_start(&can_cfg));
}

static int cmd_can_stop(const struct shell *sh, size_t argc, char **argv)
{
    return report(sh, "Stop", tja1043_stop(&can_cfg));
}

static int cmd_can_mode(const struct shell *sh, size_t argc, char **argv)
{
    for (size_t i = 0; i < ARRAY_SIZE(mode_names); i++) {
        if (strcmp(argv[1], mode_names[i]) != 0) {
            continue;
        }

        int ret = tja1043_set_mode(&can_cfg, (enum tja1043_mode)i);

        if (ret == -EBUSY) {
            shell_warn(sh, "Wake-up pending, transceiver stays in standby");
            return ret;
        }
        if (report(sh, "Mode change", ret) == 0 && i == TJA1043_MODE_NORMAL) {
            shell_print(sh, "Use 'can start' if the controller is stopped");
        }
        return ret;
    }

    shell_error(sh, "Invalid mode: %s. Options: normal, listen, standby, sleep", argv[1]);
    return -EINVAL;
}

static int cmd_can_bitrate(const struct shell *sh, size_t argc, char **argv)
{
    unsigned long bitrate;
    unsigned long bitrate_data = 0;

    if (parse_ulong(sh, argv[1], 10, TJA1043_MAX_BITRATE, &bitrate) < 0) {
        return -EINVAL;
    }
    if (argc > 2 &&
        parse_ulong(sh, argv[2], 10, TJA1043_MAX_BITRATE_DATA, &bitrate_data) < 0) {
        return -EINVAL;
    }

    return report(sh, "Bitrate change",
                  tja1043_set_bitrate(&can_cfg, bitrate, bitrate_data));
}

static int cmd_can_send(const struct shell *sh, size_t argc, char **argv)
{
    struct can_frame frame = {0};
    struct tja1043_status before;
    struct tja1043_status after;
    unsigned long val;
    size_t len = argc - 2;

    int ret = tja1043_get_status(&can_cfg, &before);
    if (ret < 0) {
        shell_error(sh, "Transceiver not available: %d", ret);
        return ret;
    }

    if (parse_ulong(sh, argv[1], 16, CAN_EXT_ID_MASK, &val) < 0) {
        return -EINVAL;
    }
    frame.id = val;
    if (frame.id > CAN_STD_ID_MASK) {
        frame.flags |= CAN_FRAME_IDE;
    }
    if (before.fd) {
        frame.flags |= CAN_FRAME_FDF | CAN_FRAME_BRS;
    } else if (len > CAN_MAX_DLC) {
        shell_error(sh, "Classic CAN frames have up to %u bytes", CAN_MAX_DLC);
        return -EINVAL;
    }

    for (size_t i = 0; i < len; i++) {
        if (parse_ulong(sh, argv[i + 2], 16, 0xFF, &val) < 0) {
            return -EINVAL;
        }
        frame.data[i] = (uint8_t)val;
    }
    /* CAN FD rounds up to the next valid length, padded with zeros */
    frame.dlc = can_bytes_to_dlc(len);

    ret = tja1043_send(&can_cfg, &frame, SEND_TIMEOUT);
    if (ret < 0) {
        shell_error(sh, "Send failed: %d%s", ret,
                    ret == -ENETDOWN ? " (use 'can start')" : "");
        return ret;
    }

    k_msleep(SEND_RESULT_WAIT_MS);
    ret = tja1043_get_status(&can_cfg, &after);
    if (ret < 0) {
        return ret;
    }
    if (after.tx_ok != before.tx_ok) {
        shell_print(sh, "Sent ID 0x%X, %u bytes", frame.id, can_dlc_to_bytes(frame.dlc));
    } else if (after.tx_err != before.tx_err) {
        shell_error(sh, "Transmission failed");
    } else {
        shell_warn(sh, "Not acknowledged yet, controller keeps repeating the frame");
    }
    return 0;
}

static void print_frame(const struct shell *sh, const struct can_frame *frame)
{
    char hex[CAN_MAX_DLEN * 3 + 1] = "";
    size_t len = can_dlc_to_bytes(frame->dlc);

    if ((frame->flags & CAN_FRAME_RTR) == 0) {
        for (size_t i = 0; i < len; i++) {
            snprintk(&hex[i * 3], 4, " %02X", frame->data[i]);
        }
    }

    shell_print(sh, "%s%*X %s%s [%2u]%s",
                (frame->flags & CAN_FRAME_IDE) ? "ext " : "std ",
                8, frame->id,
                (frame->flags & CAN_FRAME_FDF) ? "FD" : "CC",
                (frame->flags & CAN_FRAME_RTR) ? " RTR" : "",
                (unsigned int)len, hex);
}

static int cmd_can_dump(const struct shell *sh, size_t argc, char **argv)
{
    static const struct can_filter std_filter = {.id = 0, .mask = 0};
    static const struct can_filter ext_filter = {.id = 0, .mask = 0, .flags = CAN_FILTER_IDE};
    unsigned long count = DUMP_DEFAULT_COUNT;
    unsigned long timeout_ms = DUMP_DEFAULT_TIMEOUT;
    struct can_frame frame;
    unsigned long n = 0;

    if (argc > 1 && parse_ulong(sh, argv[1], 10, DUMP_MAX_COUNT, &count) < 0) {
        return -EINVAL;
    }
    if (argc > 2 && parse_ulong(sh, argv[2], 10, DUMP_MAX_TIMEOUT_MS, &timeout_ms) < 0) {
        return -EINVAL;
    }
    if (!device_is_ready(can_cfg.can)) {
        shell_error(sh, "CAN controller not ready");
        return -ENODEV;
    }

    k_msgq_purge(&dump_msgq);

    int std_id = can_add_rx_filter_msgq(can_cfg.can, &dump_msgq, &std_filter);
    if (std_id < 0) {
        shell_error(sh, "Adding filter failed: %d", std_id);
        return std_id;
    }
    int ext_id = can_add_rx_filter_msgq(can_cfg.can, &dump_msgq, &ext_filter);
    if (ext_id < 0) {
        shell_error(sh, "Adding filter failed: %d", ext_id);
        can_remove_rx_filter(can_cfg.can, std_id);
        return ext_id;
    }

    /* The timeout covers the whole capture, so the shell always returns */
    k_timepoint_t end = sys_timepoint_calc(K_MSEC(timeout_ms));

    while (n < count && k_msgq_get(&dump_msgq, &frame, sys_timepoint_timeout(end)) == 0) {
        print_frame(sh, &frame);
        n++;
        if (sys_timepoint_expired(end)) {
            break;
        }
    }

    can_remove_rx_filter(can_cfg.can, std_id);
    can_remove_rx_filter(can_cfg.can, ext_id);

    shell_print(sh, "%lu frames received", n);
    return 0;
}

static int cmd_can_loopback(const struct shell *sh, size_t argc, char **argv)
{
    int ret = tja1043_loopback_test(&can_cfg);

    if (ret < 0) {
        shell_error(sh, "Loopback test FAILED: %d", ret);
    } else {
        shell_print(sh, "Loopback test passed");
    }
    return ret;
}

static int cmd_can_diag(const struct shell *sh, size_t argc, char **argv)
{
    int ret = tja1043_read_local_failure(&can_cfg);

    if (ret == -EPERM) {
        shell_error(sh, "Only possible in normal mode (use 'can start')");
    } else if (ret < 0) {
        shell_error(sh, "Reading local failure flag failed: %d", ret);
    } else if (ret > 0) {
        shell_warn(sh, "Local failure: TXD or bus dominant clamping, "
                       "TXD/RXD short or overtemperature");
    } else {
        shell_print(sh, "No local failure");
    }
    return ret < 0 ? ret : 0;
}

static int cmd_can_wake(const struct shell *sh, size_t argc, char **argv)
{
    shell_warn(sh, "WAKE switches at VBAT - 2.5 V: the 3.3 V pulse is ignored "
                   "unless VDC is below about 5 V");
    return report(sh, "WAKE pulse", tja1043_wake_pulse(&can_cfg));
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_can,
    SHELL_CMD_ARG(status, NULL, "Show transceiver and controller status", cmd_can_status, 1, 0),
    SHELL_CMD_ARG(start, NULL, "Join the bus (normal mode)", cmd_can_start, 1, 0),
    SHELL_CMD_ARG(stop, NULL, "Leave the bus (standby)", cmd_can_stop, 1, 0),
    SHELL_CMD_ARG(mode, NULL, "Set transceiver mode: can mode <normal|listen|standby|sleep>",
                  cmd_can_mode, 2, 0),
    SHELL_CMD_ARG(bitrate, NULL,
                  "Set bitrate: can bitrate <nominal> [data]   ([data] enables CAN FD)",
                  cmd_can_bitrate, 2, 1),
    SHELL_CMD_ARG(send, NULL,
                  "Send a frame: can send <id_hex> [bytes_hex...]   (ID > 7FF: extended)",
                  cmd_can_send, 2, SEND_MAX_BYTES),
    SHELL_CMD_ARG(dump, NULL,
                  "Print received frames: can dump [count] [timeout_ms]   (default 10, 5000 ms)",
                  cmd_can_dump, 1, 2),
    SHELL_CMD_ARG(loopback, NULL, "Controller self-test, nothing reaches the bus",
                  cmd_can_loopback, 1, 0),
    SHELL_CMD_ARG(diag, NULL, "Read local failure flag (leaves the bus briefly)",
                  cmd_can_diag, 1, 0),
    SHELL_CMD_ARG(wake, NULL, "Pulse the WAKE pin", cmd_can_wake, 1, 0),
    SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(can, &sub_can, "CAN Interface (TJA1043) Commands", NULL);
