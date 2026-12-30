/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_uart.h>

#include "as5047p.h"
#include "as5047p_abi.h"
#include "as5047p_calib.h"

LOG_MODULE_REGISTER(as5047p_calib, LOG_LEVEL_INF);

#define NUM_SAMPLES         CONFIG_APP_AS5047P_CALIB_SAMPLES
#define SAMPLE_INTERVAL_US  CONFIG_APP_AS5047P_CALIB_INTERVAL_US
#define DEBOUNCE_TIMEOUT_MS 100
#define CAPTURE_STACK_SIZE  2048
#define CAPTURE_PRIORITY    2

struct sample {
	uint32_t t_us; /* since the first sample */
	float abi_deg;
	uint16_t spi_raw;
};

static struct sample samples[NUM_SAMPLES];
static volatile bool capturing;
static volatile bool have_data;
static uint32_t capture_ms;
static uint32_t missed_periods; /* sample periods skipped in the last capture */

static const struct gpio_dt_spec trigger_gpio =
	GPIO_DT_SPEC_GET(DT_NODELABEL(meas_trigger), gpios);
static struct gpio_callback trigger_cb_data;
static K_SEM_DEFINE(meas_sem, 0, 1);
static uint32_t last_trigger_time;
static volatile uint32_t trigger_edges;   /* all edges, also debounced ones */
static volatile uint32_t trigger_starts;  /* edges that started a capture */
static bool trigger_armed;

static void trigger_handler(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	uint32_t now = k_uptime_get_32();

	trigger_edges++;
	if ((now - last_trigger_time) > DEBOUNCE_TIMEOUT_MS) {
		last_trigger_time = now;
		trigger_starts++;
		k_sem_give(&meas_sem);
	}
}

int as5047p_calib_init(void)
{
	if (!gpio_is_ready_dt(&trigger_gpio)) {
		LOG_ERR("trigger GPIO not ready");
		return -ENODEV;
	}

	int ret = gpio_pin_configure_dt(&trigger_gpio, GPIO_INPUT);

	gpio_init_callback(&trigger_cb_data, trigger_handler, BIT(trigger_gpio.pin));
	if (ret == 0) {
		ret = gpio_add_callback(trigger_gpio.port, &trigger_cb_data);
	}
	if (ret == 0) {
		ret = gpio_pin_interrupt_configure_dt(&trigger_gpio, GPIO_INT_EDGE_TO_ACTIVE);
	}
	if (ret < 0) {
		LOG_ERR("trigger input setup failed: %d", ret);
		return ret;
	}
	trigger_armed = true;

	LOG_INF("Characterization trigger armed (%u samples every %u us), "
		"or start with 'mps capture'", NUM_SAMPLES, SAMPLE_INTERVAL_US);
	return 0;
}

static void capture(void)
{
	struct k_timer timer;
	/* 64 bit: the 32-bit cycle counter wraps after 8.9 s at 480 MHz */
	const uint64_t t0 = k_cycle_get_64();
	const uint64_t cyc_per_us = sys_clock_hw_cycles_per_sec() / 1000000U;

	missed_periods = 0;
	k_timer_init(&timer, NULL, NULL);
	k_timer_start(&timer, K_NO_WAIT, K_USEC(SAMPLE_INTERVAL_US));

	for (int i = 0; i < NUM_SAMPLES; i++) {
		/* More than one expiry since the last call: sampled too late */
		missed_periods += k_timer_status_sync(&timer) - 1U;

		const uint64_t t = k_cycle_get_64();

		samples[i].abi_deg = (float)as5047p_abi_read_deg();
		samples[i].spi_raw = as5047p_read_angle_raw();
		samples[i].t_us = (uint32_t)((t - t0) / cyc_per_us);
	}

	k_timer_stop(&timer);
}

/*
 * Printed through the shell, which writes blocking (waits for the UART): no
 * line is lost, unlike printk, which goes through the deferred log buffer
 * and drops messages.
 */
static void dump(const struct shell *sh)
{
	shell_print(sh, "# %u samples, interval %u us, capture %u ms, %u missed periods",
		    NUM_SAMPLES, SAMPLE_INTERVAL_US, capture_ms, missed_periods);
	shell_print(sh, "idx,ts [ms],Angle from ABI [°],Angle from SPI [°],"
			"Angle Linearization [°]");
	for (uint32_t i = 0; i < NUM_SAMPLES; i++) {
		shell_print(sh, "%u,%.3f,%.4f,%.4f,%.4f", i, (double)samples[i].t_us * 1e-3,
			    (double)samples[i].abi_deg,
			    (double)samples[i].spi_raw * (360.0 / 16384.0),
			    (double)as5047p_apply_linear_correction(samples[i].abi_deg));
	}
	shell_print(sh, "# end");
}

static void capture_thread_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		k_sem_take(&meas_sem, K_FOREVER);

		capturing = true;
		have_data = false;

		/* Deferred log: a shell_print here would block on the UART for
		 * several ms and delay the first sample after the trigger edge */
		LOG_INF("Measurement triggered: capturing %u samples (%u ms) ...",
			NUM_SAMPLES, NUM_SAMPLES * SAMPLE_INTERVAL_US / 1000U);

		uint32_t start_time = k_uptime_get_32();

		capture();

		capture_ms = k_uptime_get_32() - start_time;
		capturing = false;
		have_data = true;
		shell_print(shell_backend_uart_get_ptr(),
			    "Captured %u samples in %u ms, %u missed periods: "
			    "print with 'mps capdump'", NUM_SAMPLES, capture_ms, missed_periods);

		/* Ignore triggers that arrived during the capture */
		k_sem_reset(&meas_sem);
	}
}

K_THREAD_DEFINE(as5047p_calib_tid, CAPTURE_STACK_SIZE, capture_thread_entry,
		NULL, NULL, NULL, CAPTURE_PRIORITY, 0, 0);

/* ---------------------------------------------------------------------- */
/* Shell                                                                  */
/* ---------------------------------------------------------------------- */

static int cmd_capture(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	if (capturing) {
		shell_error(sh, "Capture already running");
		return -EBUSY;
	}
	k_sem_give(&meas_sem);
	return 0;
}

static int cmd_capdump(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	if (capturing) {
		shell_error(sh, "Capture still running");
		return -EBUSY;
	}
	if (!have_data) {
		shell_error(sh, "No capture yet: trigger on meas_trigger or 'mps capture'");
		return -ENODATA;
	}
	dump(sh);
	return 0;
}

static int cmd_capstat(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_print(sh, "Trigger input : PD9 %s, level now %d (active high, pull-down)",
		    trigger_armed ? "armed" : "NOT armed (see boot log)",
		    gpio_pin_get_dt(&trigger_gpio));
	shell_print(sh, "Buffer        : %u samples, every %u us", NUM_SAMPLES,
		    SAMPLE_INTERVAL_US);
	shell_print(sh, "Edges seen    : %u, captures started: %u", trigger_edges,
		    trigger_starts);
	shell_print(sh, "State         : %s", capturing ? "capturing" :
		    have_data ? "data ready ('mps capdump')" : "idle, no data");
	if (have_data) {
		shell_print(sh, "Last capture  : %u ms, %u missed periods", capture_ms,
			    missed_periods);
	}
	return 0;
}

SHELL_SUBCMD_ADD((mps), capstat, NULL, "Trigger input and capture state",
		 cmd_capstat, 0, 0);
SHELL_SUBCMD_ADD((mps), capture, NULL,
		 "Start an angle capture now (same as the meas_trigger input)",
		 cmd_capture, 0, 0);
SHELL_SUBCMD_ADD((mps), capdump, NULL, "Print the last capture as CSV", cmd_capdump, 0, 0);
