/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Microchip LAN8742A Ethernet PHY on the STM32 MAC (RMII).
 *
 * The Zephyr drivers do the low-level work: the STM32 MAC driver (&mac),
 * the MDIO bus (&mdio) and the LAN8742 PHY driver (&eth_phy, reset on
 * PA3). This module adds what the application needs on top: DHCP, status,
 * an MDIO self-test, raw register access and ping.
 *
 * The MAC driver owns the PHY link callback, so link changes are tracked
 * with the network interface up/down events instead.
 *
 * Shell commands ("eth ..."): see lan8742_shell.c.
 */

#ifndef LAN8742_H
#define LAN8742_H

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/phy.h>

/* MII / LAN8742A register addresses */
#define LAN8742_REG_BMCR        0x00    /* Basic Control */
#define LAN8742_REG_BMSR        0x01    /* Basic Status */
#define LAN8742_REG_PHYID1      0x02
#define LAN8742_REG_PHYID2      0x03
#define LAN8742_REG_ANAR        0x04    /* Auto-negotiation Advertisement */
#define LAN8742_REG_ANLPAR      0x05    /* Auto-negotiation Link Partner Ability */
#define LAN8742_REG_ANER        0x06    /* Auto-negotiation Expansion */
#define LAN8742_REG_MCSR        0x11    /* Mode Control/Status */
#define LAN8742_REG_SMR         0x12    /* Special Modes */
#define LAN8742_REG_SECR        0x1A    /* Symbol Error Counter */
#define LAN8742_REG_CSIR        0x1B    /* Control/Status Indication */
#define LAN8742_REG_ISR         0x1D    /* Interrupt Source (clear on read) */
#define LAN8742_REG_IMR         0x1E    /* Interrupt Mask */
#define LAN8742_REG_PSCSR       0x1F    /* PHY Special Control/Status */

#define LAN8742_REG_MAX         0x1F

/* Expected identifier: OUI 00-80-0F, model 0x13, revision in bits 3:0 */
#define LAN8742_PHYID1          0x0007
#define LAN8742_PHYID2          0xC130
#define LAN8742_PHYID2_REV_MASK 0x000F

#define LAN8742_PING_MAX_COUNT  100

struct lan8742_config {
    const struct device *eth;   /* STM32 MAC */
    const struct device *phy;   /* LAN8742 PHY driver instance */
};

struct lan8742_status {
    bool link_up;
    enum phy_link_speed speed;  /* Only valid with link_up */
    uint8_t mac[6];
    bool has_addr;              /* An IPv4 address is assigned */
    struct net_in_addr addr;
    struct net_in_addr netmask;
    struct net_in_addr gw;
    const char *dhcp_state;
    uint32_t lease_time;        /* Seconds, 0 without lease */
    uint32_t link_changes;
};

/** Result of lan8742_self_test(). */
struct lan8742_test_result {
    uint16_t phyid1;
    uint16_t phyid2;
    uint16_t bmsr;
    bool id_ok;                 /* PHY identifier matches the LAN8742A */
    bool bmsr_ok;               /* 10/100 and auto-negotiation abilities reported */
    bool write_ok;              /* Interrupt Mask write was read back */
    bool link_up;
};

/** Board instance, built from the &mac and &eth_phy devicetree nodes. */
extern const struct lan8742_config eth_cfg;

/**
 * @brief Check the devices, register for interface and IPv4 events and
 *        start the DHCP client. The address arrives once a link is up.
 *
 * @return 0 on success, -ENODEV if the PHY is not usable, -ENETDOWN if
 *         only the MAC failed (register access and self-test still work).
 */
int lan8742_init(const struct lan8742_config *cfg);

int lan8742_get_status(const struct lan8742_config *cfg, struct lan8742_status *status);

/** @brief Read a PHY register over MDIO. */
int lan8742_read_reg(const struct lan8742_config *cfg, uint16_t reg, uint16_t *value);

/** @brief Write a PHY register over MDIO. */
int lan8742_write_reg(const struct lan8742_config *cfg, uint16_t reg, uint16_t value);

/**
 * @brief Test the MDIO communication with the PHY.
 *
 * Reads the identifier and the status register, writes a pattern to the
 * Interrupt Mask register, reads it back and restores it. The INT pin
 * works as REFCLKO on this board, so the mask has no effect on the pin.
 *
 * @param result Details, filled in as far as the test got.
 * @return 0 if passed, -EIO if the PHY does not respond (bus reads all
 *         ones or zeros), -EBADMSG for a wrong identifier or failed
 *         readback, other negative error from the MDIO access.
 */
int lan8742_self_test(const struct lan8742_config *cfg, struct lan8742_test_result *result);

/** @brief Restart DHCP: release the lease (if any) and request a new one. */
int lan8742_dhcp_restart(const struct lan8742_config *cfg);

/**
 * @brief Send one ICMP echo request and wait for the reply.
 *
 * @param dst     Destination IPv4 address.
 * @param seq     Sequence number of the request.
 * @param rtt_ms  Round-trip time on success.
 * @return 0 on reply, -ETIMEDOUT without reply, -ENETDOWN without link
 *         or address, other negative error.
 */
int lan8742_ping(const struct lan8742_config *cfg, const struct net_in_addr *dst,
                 uint16_t seq, k_timeout_t timeout, uint32_t *rtt_ms);

#endif /* LAN8742_H */
