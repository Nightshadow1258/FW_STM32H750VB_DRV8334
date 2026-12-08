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

/* IC_CTRL2 for normal operation: 0x8807 */
#define IC_CTRL2_RUN (DRV8334_IC_CTRL2_ENABLE_DRV | DRV8334_IC_CTRL2_CSA_EN | \
		      DRV8334_IC_CTRL2_LOCK_UNLOCK | DRV8334_IC_CTRL2_CLR_FLT)

/* CSA_CTRL: output at VREF/2 (bidirectional), same gain on all phases: 0x0888 */
#define CSA_CTRL_VALUE (DRV8334_CSA_GAIN_A(DRV8334_CSA_GAIN_CODE) | \
			DRV8334_CSA_GAIN_B(DRV8334_CSA_GAIN_CODE) | \
			DRV8334_CSA_GAIN_C(DRV8334_CSA_GAIN_CODE))

/* After CSA_EN the outputs need 100 us before they may be sampled */
#define CSA_SETTLE_US 100

static const struct {
	uint8_t addr;
	uint16_t value;
} init_regs[] = {
	{DRV8334_REG_IC_CTRL3, 0xC009},
	/*
	 * 6x PWM, Smart Gate Drive dynamic, SGD temperature control on.
	 * DEADT 011b = 500 ns: the DRV's minimum dead time must be shorter than
	 * the one TIM1 inserts (PWM_TIMER_DEAD_TIME_NS = 800 ns), otherwise
	 * every switching edge is a dead-time violation (IC_STAT5 DEADT_FLT ->
	 * nFAULT). Steps: 70/200/300/500/750/1000/1500/2000 ns.
	 * DEADT_MODE_6X 00b: a real violation still pulls nFAULT (safety net).
	 */
	{DRV8334_REG_GD_CTRL1, 0x0318},
	{DRV8334_REG_GD_CTRL2, 0x0717},
	{DRV8334_REG_GD_CTRL3, 0x0717},
	{DRV8334_REG_GD_CTRL3B, 0x2323},
	{DRV8334_REG_GD_CTRL4, 0x0200},
	{DRV8334_REG_GD_CTRL5, 0x0007},
	{DRV8334_REG_GD_CTRL6, 0x2323},
	{DRV8334_REG_GD_CTRL7, 0x2323},
	{DRV8334_REG_CSA_CTRL, CSA_CTRL_VALUE},
	{DRV8334_REG_MON_CTRL1, 0x0200},
	{DRV8334_REG_MON_CTRL2, 0x1101},
	{DRV8334_REG_MON_CTRL3, 0x0042},
	{DRV8334_REG_MON_CTRL4, 0x0032},
	{DRV8334_REG_MON_CTRL6, 0x0200},
};

int drv8334_init(const struct drv8334_config *cfg)
{
    uint16_t data = 0;
    int ret;

    if (!spi_is_ready_dt(&cfg->spi)) {
        return -ENODEV;
    }

    /* nFAULT (PE15) is the TIM1 break input: not configured as GPIO here */
    gpio_pin_configure_dt(&cfg->nsleep, GPIO_OUTPUT_LOW);
    gpio_pin_configure_dt(&cfg->drvoff, GPIO_OUTPUT_HIGH);

    gpio_pin_set_dt(&cfg->nsleep, 1);
    k_msleep(2);

    ret = drv8334_reg_read(cfg, DRV8334_REG_IC_CTRL2, &data);
    if (ret < 0) {
        LOG_ERR("No SPI answer from DRV8334: %d", ret);
        return ret;
    }
    LOG_INF("IC_CTRL2 after wake-up = 0x%04X", data);

    for (size_t i = 0; i < ARRAY_SIZE(init_regs); i++) {
        ret = drv8334_reg_write(cfg, init_regs[i].addr, init_regs[i].value);
        if (ret < 0) {
            LOG_ERR("Writing register 0x%02X failed: %d", init_regs[i].addr, ret);
            return ret;
        }
    }

    ret = drv8334_enable_driver(cfg);
    if (ret < 0) {
        return ret;
    }

    drv8334_reg_read(cfg, DRV8334_REG_IC_CTRL2, &data);
    LOG_INF("IC_CTRL2 = 0x%04X", data);

    return 0;
}

int drv8334_enable_driver(const struct drv8334_config *cfg)
{
    /* ENABLE_DRV is only accepted while DRVOFF is low */
    gpio_pin_set_dt(&cfg->drvoff, 0);
    k_usleep(10);

    int ret = drv8334_reg_write(cfg, DRV8334_REG_IC_CTRL2, IC_CTRL2_RUN);

    if (ret < 0) {
        LOG_ERR("Enabling the gate driver failed: %d", ret);
        return ret;
    }

    k_busy_wait(CSA_SETTLE_US);
    return 0;
}

int drv8334_read_status(const struct drv8334_config *cfg,
			uint16_t stat[DRV8334_NUM_STAT_REGS])
{
    for (uint8_t i = 0; i < DRV8334_NUM_STAT_REGS; i++) {
        int ret = drv8334_reg_read(cfg, DRV8334_REG_IC_STAT1 + i, &stat[i]);

        if (ret < 0) {
            return ret;
        }
    }
    return 0;
}

bool drv8334_nfault_active(const struct drv8334_config *cfg)
{
    /* Raw level: the pin is never configured, so no active-low inversion */
    int raw = gpio_pin_get_raw(cfg->nfault.port, cfg->nfault.pin);
    bool active_low = (cfg->nfault.dt_flags & GPIO_ACTIVE_LOW) != 0;

    return active_low ? (raw == 0) : (raw == 1);
}

void drv8334_set_enabled(const struct drv8334_config *cfg, bool enable)
{
    /* DRVOFF is active high: low enables the gate driver */
    gpio_pin_set_dt(&cfg->drvoff, enable ? 0 : 1);
}
