/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>

#include "as5047p.h"
#include "as5047p_abi.h"
#include "as5047p_calib.h"

LOG_MODULE_REGISTER(as5047p_calib, LOG_LEVEL_INF);

#define NUM_SAMPLES         CONFIG_APP_AS5047P_CALIB_SAMPLES
#define SAMPLE_INTERVAL_US  CONFIG_APP_AS5047P_CALIB_INTERVAL_US
#define DEBOUNCE_TIMEOUT_MS 100
#define DUMP_LINE_DELAY_MS  3 /* lets the UART drain at 115200 baud */
#define CAPTURE_STACK_SIZE  2048
#define CAPTURE_PRIORITY    2

struct sample {
	uint32_t timestamp; /* hw cycles */
	float abi_deg;
	uint16_t spi_raw;
};

static struct sample samples[NUM_SAMPLES];

static const struct gpio_dt_spec trigger_gpio =
	GPIO_DT_SPEC_GET(DT_NODELABEL(meas_trigger), gpios);
static struct gpio_callback trigger_cb_data;
static K_SEM_DEFINE(meas_sem, 0, 1);
static uint32_t last_trigger_time;

static void trigger_handler(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	uint32_t now = k_uptime_get_32();

	if ((now - last_trigger_time) > DEBOUNCE_TIMEOUT_MS) {
		last_trigger_time = now;
		k_sem_give(&meas_sem);
	}
}

int as5047p_calib_init(void)
{
	if (!gpio_is_ready_dt(&trigger_gpio)) {
		LOG_ERR("trigger GPIO not ready");
		return -ENODEV;
	}

	gpio_pin_configure_dt(&trigger_gpio, GPIO_INPUT);
	gpio_init_callback(&trigger_cb_data, trigger_handler, BIT(trigger_gpio.pin));
	gpio_add_callback(trigger_gpio.port, &trigger_cb_data);
	gpio_pin_interrupt_configure_dt(&trigger_gpio, GPIO_INT_EDGE_TO_ACTIVE);

	LOG_INF("Characterization trigger armed (%u samples every %u us)",
		NUM_SAMPLES, SAMPLE_INTERVAL_US);
	return 0;
}

static void capture(void)
{
	struct k_timer timer;

	k_timer_init(&timer, NULL, NULL);
	k_timer_start(&timer, K_NO_WAIT, K_USEC(SAMPLE_INTERVAL_US));

	for (int i = 0; i < NUM_SAMPLES; i++) {
		k_timer_status_sync(&timer);

		samples[i].abi_deg = (float)as5047p_abi_read_deg();
		samples[i].spi_raw = as5047p_read_angle_raw();
		samples[i].timestamp = k_cycle_get_32();
	}

	k_timer_stop(&timer);
}

static void dump(void)
{
	/* Let the capture side settle before the long UART dump */
	k_msleep(50);

	uint32_t hw_freq = sys_clock_hw_cycles_per_sec();
	uint32_t start_cycles = samples[0].timestamp;

	printk("idx,ts [ms],Angle from ABI [°],Angle from SPI [°],Angle Linearization [°]\n");

	for (uint32_t i = 0; i < NUM_SAMPLES; i++) {
		uint32_t rel_cycles = samples[i].timestamp - start_cycles;
		float rel_ms = (float)rel_cycles / (hw_freq / 1000.0f);
		float linear = as5047p_apply_linear_correction(samples[i].abi_deg);

		printk("%u,%u,%.4f,%.4f,%.4f\n",
		       i,
		       (uint32_t)(rel_ms + 0.5f),
		       (double)samples[i].abi_deg,
		       (double)samples[i].spi_raw * (360.0 / 16384.0),
		       (double)linear);

		k_msleep(DUMP_LINE_DELAY_MS);
	}
}

static void capture_thread_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		k_sem_take(&meas_sem, K_FOREVER);

		printk("Measurement triggered! Starting data capture...\n");
		uint32_t start_time = k_uptime_get_32();

		capture();

		printk("Capture End. Duration: %u ms\n", k_uptime_get_32() - start_time);
		printk("Data capture complete! Dumping data...\n");
		dump();

		/* Ignore triggers that arrived during capture/dump */
		k_sem_reset(&meas_sem);
	}
}

K_THREAD_DEFINE(as5047p_calib_tid, CAPTURE_STACK_SIZE, capture_thread_entry,
		NULL, NULL, NULL, CAPTURE_PRIORITY, 0, 0);
