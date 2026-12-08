/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>

#include <soc.h>

#include "as5047p.h"
#include "as5047p_abi.h"
#include "mps_calib.h"

LOG_MODULE_REGISTER(as5047p_abi, LOG_LEVEL_INF);

#define QDEC_NODE DT_NODELABEL(qdec)

/* Timer that decodes A/B (parent of the qdec node, TIM2) */
#define QDEC_TIM ((TIM_TypeDef *)DT_REG_ADDR(DT_PARENT(QDEC_NODE)))

/* SPI angle is 14 bit (16384), ABI counter runs at 4096 steps -> 2048 counts */
#define SPI_TO_ABI_DIVIDER 8U

/* LUT geometry: MPS_LUT_SIZE points spread over 360 degrees */
#define LUT_SPACING_DEG (360.0f / MPS_LUT_SIZE)

static const struct device *const qdec_dev = DEVICE_DT_GET(QDEC_NODE);
static const struct gpio_dt_spec index_gpio = GPIO_DT_SPEC_GET(DT_NODELABEL(index_pin), gpios);
static struct gpio_callback index_cb_data;

/* Index pulse: reset the counter (direct register access is fastest) */
static void index_handler(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	QDEC_TIM->CNT = 0;
}

int as5047p_abi_init(void)
{
	if (!device_is_ready(qdec_dev)) {
		LOG_ERR("qdec device not ready");
		return -ENODEV;
	}

	gpio_pin_configure_dt(&index_gpio, GPIO_INPUT);
	gpio_init_callback(&index_cb_data, index_handler, BIT(index_gpio.pin));
	gpio_add_callback(index_gpio.port, &index_cb_data);
	gpio_pin_interrupt_configure_dt(&index_gpio, GPIO_INT_EDGE_TO_ACTIVE);

	return 0;
}

void as5047p_abi_sync_from_spi(void)
{
	QDEC_TIM->CNT = as5047p_read_angle_raw() / SPI_TO_ABI_DIVIDER;
}

double as5047p_abi_read_deg(void)
{
	struct sensor_value val = {0};

	if (sensor_sample_fetch(qdec_dev) != 0) {
		return 0.0;
	}
	sensor_channel_get(qdec_dev, SENSOR_CHAN_ROTATION, &val);

	/* double keeps the 0.08789 degree increments */
	return sensor_value_to_double(&val);
}

float32_t as5047p_apply_linear_correction(float32_t raw_angle_deg)
{
	arm_linear_interp_instance_f32 s = {
		.nValues = MPS_LUT_SIZE,
		.x1 = 0.0f,
		.xSpacing = LUT_SPACING_DEG,
		.pYData = (float32_t *)mps_calib_lut(),
	};

	float32_t corrected = raw_angle_deg + arm_linear_interp_f32(&s, raw_angle_deg);

	if (corrected >= 360.0f) {
		corrected -= 360.0f;
	}
	if (corrected < 0.0f) {
		corrected += 360.0f;
	}
	return corrected;
}

float as5047p_abi_mech_angle_rad(uint32_t counts)
{
	const float deg = (float)counts * (360.0f / (float)AS5047P_ABI_COUNTS_PER_REV);

	return as5047p_apply_linear_correction(deg) * (PI / 180.0f);
}
