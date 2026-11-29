/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include "as5047p.h"

LOG_MODULE_REGISTER(as5047p, LOG_LEVEL_INF);

#define AS5047P_SPI_FREQ_HZ 5000000 /* 5 MHz, sensor max is 10 MHz */

static const struct device *const spi_dev = DEVICE_DT_GET(DT_NODELABEL(spi3));
static const struct gpio_dt_spec cs_gpio = GPIO_DT_SPEC_GET(DT_NODELABEL(as5047p_cs), gpios);

static const struct spi_config spi_cfg = {
	.frequency = AS5047P_SPI_FREQ_HZ,
	.operation = SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_MODE_CPHA,
	.slave = 0,
};

struct as5047p_reg_map {
	uint16_t addr;
	const char *name;
};

static const struct as5047p_reg_map reg_list[] = {
	{AS5047P_REG_ERRFL, "ERRFL"},
	{AS5047P_REG_SETTINGS1, "SETTINGS1"},
	{AS5047P_REG_SETTINGS2, "SETTINGS2"},
	{AS5047P_REG_ABIBIN, "ABIBIN"},
	{AS5047P_REG_ABIRES, "ABIRES"},
	{AS5047P_REG_ZPOSM, "ZPOSM"},
	{AS5047P_REG_ZPOSL, "ZPOSL"},
	{AS5047P_REG_SETTINGS3, "SETTINGS3"},
	{AS5047P_REG_PROGOPT, "PROGOPT"},
	{AS5047P_REG_DIAAGC, "DIAAGC"},
	{AS5047P_REG_MAG, "MAG"},
	{AS5047P_REG_ANGLEUNC, "ANGLEUNC"},
	{AS5047P_REG_ANGLECOM, "ANGLECOM"},
};

int as5047p_init(void)
{
	if (!gpio_is_ready_dt(&cs_gpio)) {
		LOG_ERR("CS GPIO device not ready");
		return -ENODEV;
	}

	/* Configure as output, inactive (high) */
	gpio_pin_configure_dt(&cs_gpio, GPIO_OUTPUT_INACTIVE);

	if (!device_is_ready(spi_dev)) {
		LOG_ERR("SPI bus not ready");
		return -ENODEV;
	}

	return 0;
}

/* Set bit 15 so that the frame has even parity */
static uint16_t add_parity(uint16_t command)
{
	uint16_t count = 0;
	uint16_t temp = command;

	for (int i = 0; i < 16; i++) {
		if (temp & 0x1) {
			count++;
		}
		temp >>= 1;
	}
	return (count % 2 != 0) ? (command | AS5047P_CMD_PARITY_MASK) : command;
}

/* One 16-bit frame with CS asserted around it */
static int transfer_frame(const uint8_t tx_data[2], uint8_t rx_data[2])
{
	struct spi_buf tx = {.buf = (void *)tx_data, .len = 2};
	struct spi_buf_set tx_s = {.buffers = &tx, .count = 1};
	struct spi_buf rx = {.buf = rx_data, .len = 2};
	struct spi_buf_set rx_s = {.buffers = &rx, .count = 1};

	gpio_pin_set_dt(&cs_gpio, 1);
	k_busy_wait(1);
	int ret = spi_transceive(spi_dev, &spi_cfg, &tx_s, rx_data ? &rx_s : NULL);
	gpio_pin_set_dt(&cs_gpio, 0);

	return ret;
}

uint16_t as5047p_read_reg(uint16_t reg)
{
	uint16_t command = add_parity(AS5047P_CMD_READ | (reg & AS5047P_DATA_MASK));
	const uint8_t tx_cmd[2] = {(uint8_t)(command >> 8), (uint8_t)(command & 0xFF)};
	const uint8_t tx_nop[2] = {0xC0, 0x00};
	uint8_t rx_buf[2];

	/* Frame 1: send command */
	transfer_frame(tx_cmd, rx_buf);

	/* tCSn delay */
	k_busy_wait(1);

	/* Frame 2: get data */
	transfer_frame(tx_nop, rx_buf);

	return ((uint16_t)rx_buf[0] << 8) | rx_buf[1];
}

int as5047p_write_reg(uint16_t reg, uint16_t data)
{
	/* Frame 1: address, write bit (bit 14) = 0 */
	uint16_t command = add_parity(reg & AS5047P_DATA_MASK);
	const uint8_t cmd_buf[2] = {(uint8_t)(command >> 8), (uint8_t)(command & 0xFF)};

	/* Frame 2: data bits 0:13 */
	uint16_t data_frame = add_parity(data & AS5047P_DATA_MASK);
	const uint8_t data_buf[2] = {(uint8_t)(data_frame >> 8), (uint8_t)(data_frame & 0xFF)};

	int ret = transfer_frame(cmd_buf, NULL);

	if (ret) {
		return ret;
	}

	/* Mandatory tCSn delay */
	k_busy_wait(1);

	return transfer_frame(data_buf, NULL);
}

uint16_t as5047p_read_angle_raw(void)
{
	/* Mask out bit 14 (error flag) and bit 15 (parity) */
	return as5047p_read_reg(AS5047P_REG_ANGLECOM) & AS5047P_DATA_MASK;
}

float as5047p_get_angle_degrees(void)
{
	/* Resolution = 360 / 2^14 */
	return (float)as5047p_read_angle_raw() * (360.0f / 16384.0f);
}

int as5047p_set_abi_4096(void)
{
	int ret;

	/* SETTINGS1 = 0x0021 (factory bit = 1, ABIBIN = 1) */
	ret = as5047p_write_reg(AS5047P_REG_SETTINGS1, 0x0021);
	if (ret) {
		return ret;
	}

	/* SETTINGS2 = 0x0000 (ABIRES = 000): 4096 steps / 1024 pulses with ABIBIN = 1 */
	return as5047p_write_reg(AS5047P_REG_SETTINGS2, 0x0000);
}

void as5047p_dump_registers(void)
{
	printk("\n--- AS5047P Register Dump ---\n");
	printk("%-12s | %-6s | %-6s\n", "Register", "Addr", "Value");
	printk("------------------------------\n");

	for (size_t i = 0; i < ARRAY_SIZE(reg_list); i++) {
		uint16_t value = as5047p_read_reg(reg_list[i].addr);
		uint16_t data = value & AS5047P_DATA_MASK;
		bool error = (value & AS5047P_ERROR_FLAG) != 0;

		printk("%-12s | 0x%04X | 0x%04X %s\n",
		       reg_list[i].name, reg_list[i].addr, data, error ? "(ERR)" : "");
	}
	printk("------------------------------\n\n");
}
