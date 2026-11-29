/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/crc.h>

#include "drv8334.h"

#define SPI1_NODE DT_NODELABEL(drv8334)

#define DRV8334_CRC_POLY 0x2F
#define DRV8334_CRC_INIT 0xFF

LOG_MODULE_REGISTER(drv8334, CONFIG_LOG_DEFAULT_LEVEL);

const struct drv8334_config drv_cfg = {
    .spi = SPI_DT_SPEC_GET(SPI1_NODE, SPI_WORD_SET(8) | SPI_MODE_CPHA | SPI_TRANSFER_MSB),
    .nsleep = GPIO_DT_SPEC_GET(SPI1_NODE, nsleep_gpios),
    .drvoff = GPIO_DT_SPEC_GET(SPI1_NODE, drvoff_gpios),
    .nfault = GPIO_DT_SPEC_GET(SPI1_NODE, nfault_gpios),
};

static inline uint8_t drv8334_calc_crc8(const uint8_t *data, size_t len)
{
    return crc8(data, len, DRV8334_CRC_POLY, DRV8334_CRC_INIT, false);
}

int drv8334_reg_write(const struct drv8334_config *cfg, uint8_t addr, uint16_t data)
{
    uint8_t tx_buf[4] = {
        [0] = (addr << 1) & 0xFE,
        [1] = (uint8_t)(data >> 8),
        [2] = (uint8_t)(data & 0xFF),
    };
    uint8_t rx_buf[4];
    
    tx_buf[3] = drv8334_calc_crc8(tx_buf, 3);

    const struct spi_buf tx = {.buf = tx_buf, .len = sizeof(tx_buf)};
    const struct spi_buf_set tx_bufs = {.buffers = &tx, .count = 1};
    const struct spi_buf rx = {.buf = rx_buf, .len = sizeof(rx_buf)};
    const struct spi_buf_set rx_bufs = {.buffers = &rx, .count = 1};

    int ret = spi_transceive_dt(&cfg->spi, &tx_bufs, &rx_bufs);
    if (ret < 0) {
        LOG_ERR("SPI transceive failed for addr 0x%02X: %d", addr, ret);
        return ret;
    }

    if (rx_buf[3] != drv8334_calc_crc8(rx_buf, 3)) {
        LOG_ERR("CRC error for addr 0x%02X", addr);
        return -EBADMSG;
    }

    if (!(rx_buf[0] & 0x28)) {
        LOG_WRN("DRV8334 reported fault status: 0x%02X on addr 0x%02X", rx_buf[0], addr);
        return -EIO;
    }

    return 0;
}

int drv8334_reg_read(const struct drv8334_config *cfg, uint8_t addr, uint16_t *data)
{
    uint8_t tx_buf[4] = {
        [0] = ((addr << 1) & 0xFE) | 0x01,
        [1] = 0x00,
        [2] = 0x00,
    };
    uint8_t rx_buf[4];

    tx_buf[3] = drv8334_calc_crc8(tx_buf, 3);

    const struct spi_buf tx = {.buf = tx_buf, .len = sizeof(tx_buf)};
    const struct spi_buf_set tx_bufs = {.buffers = &tx, .count = 1};
    const struct spi_buf rx = {.buf = rx_buf, .len = sizeof(rx_buf)};
    const struct spi_buf_set rx_bufs = {.buffers = &rx, .count = 1};

    int ret = spi_transceive_dt(&cfg->spi, &tx_bufs, &rx_bufs);
    if (ret < 0) {
        return ret;
    }

    if (rx_buf[3] != drv8334_calc_crc8(rx_buf, 3)) {
        return -EBADMSG;
    }

    *data = ((uint16_t)rx_buf[1] << 8) | rx_buf[2];
    return 0;
}

int drv8334_init(const struct drv8334_config *cfg)
{
    uint16_t data;

    if (!spi_is_ready_dt(&cfg->spi)) {
        return -ENODEV;
    }

    gpio_pin_configure_dt(&cfg->nsleep, GPIO_OUTPUT_LOW);
    gpio_pin_configure_dt(&cfg->drvoff, GPIO_OUTPUT_HIGH);
    gpio_pin_configure_dt(&cfg->nfault, GPIO_INPUT);

    gpio_pin_set_dt(&cfg->nsleep, 1);
    k_msleep(2);

    drv8334_reg_read(cfg, DRV8334_REG_IC_CTRL2, &data);
    LOG_INF("IC_CTRL2 = 0x%04X", data);
    drv8334_reg_read(cfg, DRV8334_REG_IC_CTRL2, &data);
    LOG_INF("IC_CTRL2 = 0x%04X", data);

    drv8334_reg_write(cfg, DRV8334_REG_IC_CTRL3, 0xC009);
    drv8334_reg_write(cfg, DRV8334_REG_GD_CTRL1, 0x0328);
    drv8334_reg_write(cfg, DRV8334_REG_GD_CTRL2, 0x0717);
    drv8334_reg_write(cfg, DRV8334_REG_GD_CTRL3, 0x0717);
    drv8334_reg_write(cfg, DRV8334_REG_GD_CTRL3B, 0x2323);
    drv8334_reg_write(cfg, DRV8334_REG_GD_CTRL4, 0x0200);
    drv8334_reg_write(cfg, DRV8334_REG_GD_CTRL5, 0x0007);
    drv8334_reg_write(cfg, DRV8334_REG_GD_CTRL6, 0x2323);
    drv8334_reg_write(cfg, DRV8334_REG_GD_CTRL7, 0x2323);

    drv8334_reg_write(cfg, DRV8334_REG_CSA_CTRL, 0x0888);

    drv8334_reg_write(cfg, DRV8334_REG_MON_CTRL1, 0x0200);
    drv8334_reg_write(cfg, DRV8334_REG_MON_CTRL2, 0x1101);
    drv8334_reg_write(cfg, DRV8334_REG_MON_CTRL3, 0x0042);
    drv8334_reg_write(cfg, DRV8334_REG_MON_CTRL4, 0x0032);
    drv8334_reg_write(cfg, DRV8334_REG_MON_CTRL6, 0x0200);

    gpio_pin_set_dt(&cfg->drvoff, 0);
    k_usleep(10);

    drv8334_reg_write(cfg, DRV8334_REG_IC_CTRL2, 0x8807);
    drv8334_reg_read(cfg, DRV8334_REG_IC_CTRL2, &data);
    LOG_INF("IC_CTRL2 = 0x%04X", data);

    return 0;
}

void drv8334_set_enabled(const struct drv8334_config *cfg, bool enable)
{
    /* DRVOFF is active high: low enables the gate driver */
    gpio_pin_set_dt(&cfg->drvoff, enable ? 0 : 1);
}
