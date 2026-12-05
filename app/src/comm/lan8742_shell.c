/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Shell commands for the Ethernet interface ("eth ...").
 *
 * CONFIG_NET_SHELL adds the generic "net ..." commands next to these.
 */

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "lan8742.h"

#define PING_DEFAULT_COUNT  4
#define PING_TIMEOUT        K_MSEC(1000)
#define PING_INTERVAL_MS    200

static const struct {
    uint16_t reg;
    const char *name;
} reg_names[] = {
    {LAN8742_REG_BMCR, "Basic Control"},
    {LAN8742_REG_BMSR, "Basic Status"},
    {LAN8742_REG_PHYID1, "PHY Identifier 1"},
    {LAN8742_REG_PHYID2, "PHY Identifier 2"},
    {LAN8742_REG_ANAR, "AN Advertisement"},
    {LAN8742_REG_ANLPAR, "AN Link Partner Ability"},
    {LAN8742_REG_ANER, "AN Expansion"},
    {LAN8742_REG_MCSR, "Mode Control/Status"},
    {LAN8742_REG_SMR, "Special Modes"},
    {LAN8742_REG_SECR, "Symbol Error Counter"},
    {LAN8742_REG_CSIR, "Control/Status Indication"},
    {LAN8742_REG_ISR, "Interrupt Source"},
    {LAN8742_REG_IMR, "Interrupt Mask"},
    {LAN8742_REG_PSCSR, "PHY Special Control/Status"},
};

static const char *speed_name(enum phy_link_speed speed)
{
    switch (speed) {
    case LINK_FULL_100BASE: return "100 Mbit/s full duplex";
    case LINK_HALF_100BASE: return "100 Mbit/s half duplex";
    case LINK_FULL_10BASE: return "10 Mbit/s full duplex";
    case LINK_HALF_10BASE: return "10 Mbit/s half duplex";
    default: return "unknown speed";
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

static const char *ip_str(const struct net_in_addr *addr, char *buf, size_t len)
{
    return net_addr_ntop(NET_AF_INET, addr, buf, len);
}

static int cmd_eth_status(const struct shell *sh, size_t argc, char **argv)
{
    struct lan8742_status st;
    char buf[NET_IPV4_ADDR_LEN];

    int ret = lan8742_get_status(&eth_cfg, &st);
    if (ret == -ENODEV) {
        shell_error(sh, "Ethernet MAC not running (see boot log); 'eth test' and "
                        "'eth regs' still work over MDIO");
        return ret;
    }
    if (ret < 0) {
        shell_error(sh, "Status failed: %d", ret);
        return ret;
    }

    shell_print(sh, "MAC         : %02X:%02X:%02X:%02X:%02X:%02X", st.mac[0], st.mac[1],
                st.mac[2], st.mac[3], st.mac[4], st.mac[5]);
    if (st.link_up) {
        shell_print(sh, "Link        : up, %s", speed_name(st.speed));
    } else {
        shell_print(sh, "Link        : down");
    }
    shell_print(sh, "DHCP        : %s", st.dhcp_state);
    if (st.has_addr) {
        shell_print(sh, "IPv4        : %s", ip_str(&st.addr, buf, sizeof(buf)));
        shell_print(sh, "Netmask     : %s", ip_str(&st.netmask, buf, sizeof(buf)));
        shell_print(sh, "Gateway     : %s", ip_str(&st.gw, buf, sizeof(buf)));
        shell_print(sh, "Lease       : %u s", st.lease_time);
    } else {
        shell_print(sh, "IPv4        : none");
    }
    shell_print(sh, "Link chg.   : %u", st.link_changes);
    return 0;
}

static int cmd_eth_test(const struct shell *sh, size_t argc, char **argv)
{
    struct lan8742_test_result res;
    int ret = lan8742_self_test(&eth_cfg, &res);

    if (ret == -EIO) {
        shell_error(sh, "No answer on MDIO (ID %04X:%04X): check MDIO/MDC, power, "
                        "reset and the PHY address", res.phyid1, res.phyid2);
        return ret;
    }
    if (ret < 0 && ret != -EBADMSG) {
        shell_error(sh, "MDIO access failed: %d", ret);
        return ret;
    }

    shell_print(sh, "PHY ID      : %04X:%04X  %s (rev %u)", res.phyid1, res.phyid2,
                res.id_ok ? "LAN8742A" : "UNEXPECTED",
                res.phyid2 & LAN8742_PHYID2_REV_MASK);
    shell_print(sh, "Abilities   : BMSR %04X  %s", res.bmsr,
                res.bmsr_ok ? "10/100, auto-negotiation" : "UNEXPECTED");
    shell_print(sh, "Write/read  : %s", res.write_ok ? "ok" : "FAILED");
    shell_print(sh, "Link        : %s", res.link_up ? "up" : "down (cable?)");

    if (ret < 0) {
        shell_error(sh, "MDIO test FAILED");
    } else {
        shell_print(sh, "MDIO test passed");
    }
    return ret;
}

static int cmd_eth_regs(const struct shell *sh, size_t argc, char **argv)
{
    for (size_t i = 0; i < ARRAY_SIZE(reg_names); i++) {
        uint16_t val;
        int ret = lan8742_read_reg(&eth_cfg, reg_names[i].reg, &val);

        if (ret < 0) {
            shell_error(sh, "Reading register %u failed: %d", reg_names[i].reg, ret);
            return ret;
        }
        shell_print(sh, "%2u (0x%02X) %-27s 0x%04X", reg_names[i].reg, reg_names[i].reg,
                    reg_names[i].name, val);
    }
    return 0;
}

static int cmd_eth_read(const struct shell *sh, size_t argc, char **argv)
{
    unsigned long reg;
    uint16_t val;

    if (parse_ulong(sh, argv[1], 0, LAN8742_REG_MAX, &reg) < 0) {
        return -EINVAL;
    }

    int ret = lan8742_read_reg(&eth_cfg, (uint16_t)reg, &val);
    if (ret < 0) {
        shell_error(sh, "Read failed: %d", ret);
        return ret;
    }
    shell_print(sh, "Reg %lu (0x%02lX) = 0x%04X", reg, reg, val);
    return 0;
}

static int cmd_eth_write(const struct shell *sh, size_t argc, char **argv)
{
    unsigned long reg;
    unsigned long val;

    if (parse_ulong(sh, argv[1], 0, LAN8742_REG_MAX, &reg) < 0 ||
        parse_ulong(sh, argv[2], 0, UINT16_MAX, &val) < 0) {
        return -EINVAL;
    }
    return report(sh, "Write", lan8742_write_reg(&eth_cfg, (uint16_t)reg, (uint16_t)val));
}

static int cmd_eth_dhcp(const struct shell *sh, size_t argc, char **argv)
{
    int ret = report(sh, "DHCP restart", lan8742_dhcp_restart(&eth_cfg));

    if (ret == 0) {
        shell_print(sh, "Check the address with 'eth status' in a few seconds");
    }
    return ret;
}

static int cmd_eth_ping(const struct shell *sh, size_t argc, char **argv)
{
    struct lan8742_status st;
    struct net_in_addr dst;
    unsigned long count = PING_DEFAULT_COUNT;
    unsigned int received = 0;
    uint32_t rtt_sum = 0;
    char buf[NET_IPV4_ADDR_LEN];

    int ret = lan8742_get_status(&eth_cfg, &st);
    if (ret < 0) {
        shell_error(sh, "Ethernet not available: %d", ret);
        return ret;
    }

    if (argc > 1) {
        if (net_addr_pton(NET_AF_INET, argv[1], &dst) < 0) {
            shell_error(sh, "Invalid IPv4 address '%s'", argv[1]);
            return -EINVAL;
        }
    } else if (st.has_addr && st.gw.s_addr != 0) {
        dst = st.gw;
    } else {
        shell_error(sh, "No gateway known, give an address");
        return -EINVAL;
    }
    if (argc > 2 && parse_ulong(sh, argv[2], 10, LAN8742_PING_MAX_COUNT, &count) < 0) {
        return -EINVAL;
    }

    shell_print(sh, "Ping %s", ip_str(&dst, buf, sizeof(buf)));

    for (unsigned long seq = 0; seq < count; seq++) {
        uint32_t rtt = 0;

        ret = lan8742_ping(&eth_cfg, &dst, (uint16_t)seq, PING_TIMEOUT, &rtt);
        if (ret == 0) {
            received++;
            rtt_sum += rtt;
            shell_print(sh, "  seq %lu: reply in %u ms", seq, rtt);
        } else if (ret == -ETIMEDOUT) {
            shell_warn(sh, "  seq %lu: timeout", seq);
        } else if (ret == -ENETDOWN) {
            shell_error(sh, "No link or no IPv4 address (see 'eth status')");
            return ret;
        } else {
            shell_error(sh, "  seq %lu: send failed: %d", seq, ret);
        }

        if (seq + 1 < count) {
            k_msleep(PING_INTERVAL_MS);
        }
    }

    if (received > 0) {
        shell_print(sh, "%u/%lu replies, average %u ms", received, count,
                    rtt_sum / received);
        return 0;
    }
    shell_error(sh, "0/%lu replies", count);
    return -ETIMEDOUT;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_eth,
    SHELL_CMD_ARG(status, NULL, "Show link, MAC, IPv4 address and DHCP state",
                  cmd_eth_status, 1, 0),
    SHELL_CMD_ARG(test, NULL, "MDIO self-test: PHY ID, abilities, register write/read",
                  cmd_eth_test, 1, 0),
    SHELL_CMD_ARG(regs, NULL, "Dump the PHY registers", cmd_eth_regs, 1, 0),
    SHELL_CMD_ARG(read, NULL, "Read a PHY register: eth read <reg>", cmd_eth_read, 2, 0),
    SHELL_CMD_ARG(write, NULL, "Write a PHY register: eth write <reg> <value>",
                  cmd_eth_write, 3, 0),
    SHELL_CMD_ARG(dhcp, NULL, "Restart DHCP (request a new address)", cmd_eth_dhcp, 1, 0),
    SHELL_CMD_ARG(ping, NULL,
                  "ICMP echo: eth ping [a.b.c.d] [count]   (default: gateway, 4)",
                  cmd_eth_ping, 1, 2),
    SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(eth, &sub_eth, "Ethernet (LAN8742A) Commands", NULL);
