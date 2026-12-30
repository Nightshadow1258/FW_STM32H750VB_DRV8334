/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/icmp.h>
#include <zephyr/net/mii.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/dhcpv4.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/net_event.h>
#include <zephyr/sys/atomic.h>

#include "lan8742.h"

#define BMSR_ABILITIES  (MII_BMSR_100BASE_X_FULL | MII_BMSR_100BASE_X_HALF | \
                         MII_BMSR_10_FULL | MII_BMSR_10_HALF | MII_BMSR_AUTONEG_ABILITY)

/* Interrupt Mask: bits 7:1 are implemented, the rest is reserved */
#define IMR_VALID_MASK  0x00FE
#define IMR_PATTERN_A   0x00AA
#define IMR_PATTERN_B   0x0054

#define PING_PAYLOAD    32

LOG_MODULE_REGISTER(lan8742, CONFIG_LOG_DEFAULT_LEVEL);

const struct lan8742_config eth_cfg = {
    .eth = DEVICE_DT_GET(DT_NODELABEL(mac)),
    .phy = DEVICE_DT_GET(DT_NODELABEL(eth_phy)),
};

/* One PHY on this board */
static struct {
    struct net_if *iface;
    bool phy_ready;             /* MDIO access works */
    bool initialized;           /* MAC and network interface up as well */
    atomic_t link_changes;
} state;

static struct net_mgmt_event_callback if_cb;
static struct net_mgmt_event_callback ipv4_cb;

/* Serializes MDIO register sequences and ping */
static K_MUTEX_DEFINE(lock);

static struct {
    struct net_in_addr dst;
    struct k_sem done;
} ping;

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

static void if_event(struct net_mgmt_event_callback *cb, uint64_t mgmt_event,
                     struct net_if *iface)
{
    ARG_UNUSED(cb);

    if (iface != state.iface) {
        return;
    }

    atomic_inc(&state.link_changes);

    if (mgmt_event == NET_EVENT_IF_UP) {
        struct phy_link_state link = {0};

        (void)phy_get_link_state(eth_cfg.phy, &link);
        LOG_INF("Link up, %s", speed_name(link.speed));
    } else {
        LOG_WRN("Link down");
    }
}

static void ipv4_event(struct net_mgmt_event_callback *cb, uint64_t mgmt_event,
                       struct net_if *iface)
{
    ARG_UNUSED(cb);

    if (iface != state.iface || mgmt_event != NET_EVENT_IPV4_ADDR_ADD) {
        return;
    }

    struct net_in_addr *addr = net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);

    if (addr == NULL) {
        return;
    }

    struct net_in_addr netmask = net_if_ipv4_get_netmask_by_addr(iface, addr);
    struct net_in_addr gw = net_if_ipv4_get_gw(iface);
    char a[NET_IPV4_ADDR_LEN];
    char m[NET_IPV4_ADDR_LEN];
    char g[NET_IPV4_ADDR_LEN];

    LOG_INF("IPv4 address %s, netmask %s, gateway %s",
            net_addr_ntop(NET_AF_INET, addr, a, sizeof(a)),
            net_addr_ntop(NET_AF_INET, &netmask, m, sizeof(m)),
            net_addr_ntop(NET_AF_INET, &gw, g, sizeof(g)));
}

int lan8742_init(const struct lan8742_config *cfg)
{
    if (!device_is_ready(cfg->phy)) {
        LOG_ERR("PHY not ready (no answer on MDIO?)");
        return -ENODEV;
    }
    /* The register commands and the self-test only need MDIO */
    state.phy_ready = true;

    if (!device_is_ready(cfg->eth)) {
        /* HAL_ETH_Init() times out in the DMA reset without RX/TX clocks */
        LOG_ERR("MAC not ready: no 50 MHz RMII reference clock on PA1?");
        return -ENETDOWN;
    }

    state.iface = net_if_lookup_by_dev(cfg->eth);
    if (state.iface == NULL) {
        LOG_ERR("No network interface for the MAC");
        return -ENODEV;
    }

    k_sem_init(&ping.done, 0, 1);

    /* Interface and IPv4 events belong to different layers: one callback each */
    net_mgmt_init_event_callback(&if_cb, if_event, NET_EVENT_IF_UP | NET_EVENT_IF_DOWN);
    net_mgmt_add_event_callback(&if_cb);
    net_mgmt_init_event_callback(&ipv4_cb, ipv4_event, NET_EVENT_IPV4_ADDR_ADD);
    net_mgmt_add_event_callback(&ipv4_cb);

    state.initialized = true;

    struct net_linkaddr *ll = net_if_get_link_addr(state.iface);

    LOG_INF("MAC %02X:%02X:%02X:%02X:%02X:%02X", ll->addr[0], ll->addr[1], ll->addr[2],
            ll->addr[3], ll->addr[4], ll->addr[5]);

    /* Keeps retrying in the background until a server answers */
    net_dhcpv4_start(state.iface);
    return 0;
}

int lan8742_get_status(const struct lan8742_config *cfg, struct lan8742_status *status)
{
    struct phy_link_state link = {0};

    if (!state.initialized) {
        return -ENODEV;
    }

    int ret = phy_get_link_state(cfg->phy, &link);

    if (ret < 0) {
        return ret;
    }

    struct net_if *iface = state.iface;
    struct net_linkaddr *ll = net_if_get_link_addr(iface);
    struct net_in_addr *addr = net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);

    *status = (struct lan8742_status){
        .link_up = link.is_up,
        .speed = link.speed,
        .has_addr = addr != NULL,
        .gw = net_if_ipv4_get_gw(iface),
        .dhcp_state = net_dhcpv4_state_name(iface->config.dhcpv4.state),
        .lease_time = iface->config.dhcpv4.lease_time,
        .link_changes = (uint32_t)atomic_get(&state.link_changes),
    };
    memcpy(status->mac, ll->addr, MIN(ll->len, sizeof(status->mac)));
    if (addr != NULL) {
        status->addr = *addr;
        status->netmask = net_if_ipv4_get_netmask_by_addr(iface, addr);
    }
    return 0;
}

int lan8742_read_reg(const struct lan8742_config *cfg, uint16_t reg, uint16_t *value)
{
    uint32_t val;

    if (!state.phy_ready) {
        return -ENODEV;
    }
    if (reg > LAN8742_REG_MAX) {
        return -EINVAL;
    }

    int ret = phy_read(cfg->phy, reg, &val);

    if (ret == 0) {
        *value = (uint16_t)val;
    }
    return ret;
}

int lan8742_write_reg(const struct lan8742_config *cfg, uint16_t reg, uint16_t value)
{
    if (!state.phy_ready) {
        return -ENODEV;
    }
    if (reg > LAN8742_REG_MAX) {
        return -EINVAL;
    }
    return phy_write(cfg->phy, reg, value);
}

/* Write a pattern, read it back. Caller restores the register. */
static int imr_check(const struct lan8742_config *cfg, uint16_t pattern)
{
    uint16_t val;
    int ret = lan8742_write_reg(cfg, LAN8742_REG_IMR, pattern);

    if (ret == 0) {
        ret = lan8742_read_reg(cfg, LAN8742_REG_IMR, &val);
    }
    if (ret == 0 && (val & IMR_VALID_MASK) != pattern) {
        LOG_ERR("IMR readback 0x%04X, expected 0x%04X", val, pattern);
        ret = -EBADMSG;
    }
    return ret;
}

int lan8742_self_test(const struct lan8742_config *cfg, struct lan8742_test_result *result)
{
    struct phy_link_state link = {0};
    uint16_t imr;
    int ret;

    *result = (struct lan8742_test_result){0};

    if (!state.phy_ready) {
        return -ENODEV;
    }

    k_mutex_lock(&lock, K_FOREVER);

    ret = lan8742_read_reg(cfg, LAN8742_REG_PHYID1, &result->phyid1);
    if (ret == 0) {
        ret = lan8742_read_reg(cfg, LAN8742_REG_PHYID2, &result->phyid2);
    }
    if (ret == 0) {
        ret = lan8742_read_reg(cfg, LAN8742_REG_BMSR, &result->bmsr);
    }
    if (ret < 0) {
        goto out;
    }

    /* MDIO has a pull-up: an absent PHY reads all ones */
    if ((result->phyid1 == 0xFFFF && result->phyid2 == 0xFFFF) ||
        (result->phyid1 == 0x0000 && result->phyid2 == 0x0000)) {
        ret = -EIO;
        goto out;
    }

    result->id_ok = result->phyid1 == LAN8742_PHYID1 &&
                    (result->phyid2 & ~LAN8742_PHYID2_REV_MASK) == LAN8742_PHYID2;
    result->bmsr_ok = (result->bmsr & BMSR_ABILITIES) == BMSR_ABILITIES;

    ret = lan8742_read_reg(cfg, LAN8742_REG_IMR, &imr);
    if (ret == 0) {
        ret = imr_check(cfg, IMR_PATTERN_A);
        if (ret == 0) {
            ret = imr_check(cfg, IMR_PATTERN_B);
        }

        int err = lan8742_write_reg(cfg, LAN8742_REG_IMR, imr);

        result->write_ok = ret == 0;
        if (ret == -EBADMSG) {
            ret = 0;    /* Reported through write_ok */
        }
        ret = ret < 0 ? ret : err;
    }

    if (ret == 0 && phy_get_link_state(cfg->phy, &link) == 0) {
        result->link_up = link.is_up;
    }

    if (ret == 0 && !(result->id_ok && result->bmsr_ok && result->write_ok)) {
        ret = -EBADMSG;
    }

out:
    k_mutex_unlock(&lock);
    return ret;
}

int lan8742_dhcp_restart(const struct lan8742_config *cfg)
{
    ARG_UNUSED(cfg);

    if (!state.initialized) {
        return -ENODEV;
    }
    net_dhcpv4_restart(state.iface);
    return 0;
}

static enum net_verdict echo_reply(struct net_icmp_ctx *ctx, struct net_pkt *pkt,
                                   struct net_icmp_ip_hdr *ip_hdr,
                                   struct net_icmp_hdr *icmp_hdr, void *user_data)
{
    ARG_UNUSED(ctx);
    ARG_UNUSED(pkt);
    ARG_UNUSED(icmp_hdr);
    ARG_UNUSED(user_data);

    if (ip_hdr->family == NET_AF_INET &&
        memcmp(ip_hdr->ipv4->src, &ping.dst, sizeof(ping.dst)) == 0) {
        k_sem_give(&ping.done);
    }
    /* Let other ICMP handlers (e.g. "net ping") see the reply too */
    return NET_CONTINUE;
}

int lan8742_ping(const struct lan8742_config *cfg, const struct net_in_addr *dst,
                 uint16_t seq, k_timeout_t timeout, uint32_t *rtt_ms)
{
    struct net_icmp_ctx ctx;
    struct net_sockaddr_in addr = {
        .sin_family = NET_AF_INET,
        .sin_addr = *dst,
    };
    struct net_icmp_ping_params params = {
        .identifier = 0x8742,
        .sequence = seq,
        .data_size = PING_PAYLOAD,
    };
    struct lan8742_status st;
    int ret;

    ret = lan8742_get_status(cfg, &st);
    if (ret < 0) {
        return ret;
    }
    if (!st.link_up || !st.has_addr) {
        return -ENETDOWN;
    }

    k_mutex_lock(&lock, K_FOREVER);

    ret = net_icmp_init_ctx(&ctx, NET_AF_INET, NET_ICMPV4_ECHO_REPLY, 0, echo_reply);
    if (ret < 0) {
        goto out;
    }

    ping.dst = *dst;
    k_sem_reset(&ping.done);

    int64_t start = k_uptime_get();

    ret = net_icmp_send_echo_request(&ctx, state.iface, (struct net_sockaddr *)&addr,
                                     &params, NULL);
    if (ret == 0) {
        ret = k_sem_take(&ping.done, timeout) == 0 ? 0 : -ETIMEDOUT;
        *rtt_ms = (uint32_t)(k_uptime_get() - start);
    }

    (void)net_icmp_cleanup_ctx(&ctx);
out:
    k_mutex_unlock(&lock);
    return ret;
}
