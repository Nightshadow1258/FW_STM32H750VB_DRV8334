/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

#include "adc_manager.h"
#include "drv8334.h"
#include "motor_safety.h"
#include "pwm_timer.h"

LOG_MODULE_REGISTER(motor_safety, LOG_LEVEL_INF);

#define TIM1_BRK_IRQN DT_IRQ_BY_NAME(DT_NODELABEL(timers1), brk, irq)

#define WDT_TIMEOUT_MS      200 /* margin for flash writes and shell load */
#define SUPERVISOR_PERIOD   K_MSEC(10)
#define SUPERVISOR_STACK    1024
#define SUPERVISOR_PRIORITY 2 /* above the shell and the network */

static const struct device *const wdt = DEVICE_DT_GET(DT_NODELABEL(iwdg));
static int wdt_channel = -1;

static atomic_t state = ATOMIC_INIT(MOTOR_STATE_DISABLED);
static atomic_t faults;
static atomic_t faults_reported;
static atomic_t last_kick_ms;
static atomic_t setpoint_timeout_ms;
static volatile bool drv_off;          /* DRVOFF was raised by a trip */
static volatile bool heartbeat_required;
static bool reset_by_watchdog;

static K_THREAD_STACK_DEFINE(supervisor_stack, SUPERVISOR_STACK);
static struct k_thread supervisor_thread;

static const char *const fault_names[] = {
	"overcurrent", "nFAULT", "CSA offset", "DRV SPI", "setpoint timeout", "encoder",
};

/* ---------------------------------------------------------------------- */
/* Trip path (any context)                                                */
/* ---------------------------------------------------------------------- */

void motor_safety_trip(uint32_t cause)
{
	pwm_timer_kill_outputs();
	/* Register write in the GPIO driver, no kernel call */
	gpio_pin_set_dt(&drv_cfg.drvoff, 1);
	drv_off = true;

	atomic_or(&faults, (atomic_val_t)cause);
	atomic_set(&state, MOTOR_STATE_FAULT);
}

void motor_safety_disarm(void)
{
	pwm_timer_kill_outputs();
	atomic_cas(&state, MOTOR_STATE_RUNNING, MOTOR_STATE_DISABLED);
}

/* nFAULT on BKIN: the timer already cleared MOE in hardware */
static void tim1_brk_isr(const void *arg)
{
	ARG_UNUSED(arg);

	/* The flag is set again while nFAULT stays low: mask until 'clear' */
	TIM1->DIER &= ~TIM_DIER_BIE;
	TIM1->SR = ~(TIM_SR_BIF | TIM_SR_SBIF);
	motor_safety_trip(MOTOR_FAULT_NFAULT);
}

static void break_irq_rearm(void)
{
	TIM1->SR = ~(TIM_SR_BIF | TIM_SR_SBIF);
	TIM1->DIER |= TIM_DIER_BIE;
}

/* ---------------------------------------------------------------------- */
/* Thread context                                                         */
/* ---------------------------------------------------------------------- */

int motor_safety_arm(void)
{
	if (atomic_get(&state) == MOTOR_STATE_FAULT) {
		return -EPERM;
	}
	if (atomic_get(&state) == MOTOR_STATE_RUNNING) {
		return 0;
	}
	if (!adc_manager_offsets_valid()) {
		return -EAGAIN;
	}
	if (drv8334_nfault_active(&drv_cfg)) {
		return -EIO;
	}
	if (drv_off) {
		if (drv8334_enable_driver(&drv_cfg) < 0) {
			motor_safety_trip(MOTOR_FAULT_DRV_SPI);
			return -EIO;
		}
		drv_off = false;
	}

	atomic_set(&last_kick_ms, (atomic_val_t)k_uptime_get_32());
	pwm_timer_break_clear();
	atomic_set(&state, MOTOR_STATE_RUNNING);
	pwm_timer_enable_outputs();
	return 0;
}

static void log_drv_status(void)
{
	uint16_t stat[DRV8334_NUM_STAT_REGS];

	if (drv8334_read_status(&drv_cfg, stat) < 0) {
		LOG_ERR("DRV8334 status not readable");
		return;
	}
	LOG_ERR("DRV8334 IC_STAT1..6: %04x %04x %04x %04x %04x %04x",
		stat[0], stat[1], stat[2], stat[3], stat[4], stat[5]);
}

int motor_safety_clear(void)
{
	if (atomic_get(&state) != MOTOR_STATE_FAULT) {
		return 0;
	}

	/* Bridge stays off (MOE = 0) through the whole sequence */
	pwm_timer_kill_outputs();

	/* Writes CLR_FLT and re-enables the gate driver */
	if (drv8334_enable_driver(&drv_cfg) < 0) {
		return -EIO;
	}
	drv_off = false;

	if (drv8334_nfault_active(&drv_cfg)) {
		log_drv_status();
		return -EBUSY;
	}

	int ret = adc_manager_calibrate_offsets();

	if (ret < 0) {
		LOG_ERR("Offset calibration failed: %d", ret);
		return ret;
	}

	break_irq_rearm();
	atomic_set(&faults, 0);
	atomic_set(&faults_reported, 0);
	atomic_set(&state, MOTOR_STATE_DISABLED);
	LOG_INF("Faults cleared");
	return 0;
}

enum motor_state motor_safety_state(void)
{
	return (enum motor_state)atomic_get(&state);
}

uint32_t motor_safety_faults(void)
{
	return (uint32_t)atomic_get(&faults);
}

const char *motor_safety_state_name(enum motor_state s)
{
	switch (s) {
	case MOTOR_STATE_DISABLED: return "DISABLED";
	case MOTOR_STATE_RUNNING: return "RUNNING";
	case MOTOR_STATE_FAULT: return "FAULT";
	default: return "?";
	}
}

const char *motor_safety_fault_name(uint32_t fault_bit)
{
	for (size_t i = 0; i < ARRAY_SIZE(fault_names); i++) {
		if (fault_bit == BIT(i)) {
			return fault_names[i];
		}
	}
	return "?";
}

bool motor_safety_reset_by_watchdog(void)
{
	return reset_by_watchdog;
}

void motor_safety_set_setpoint_timeout(uint32_t timeout_ms)
{
	atomic_set(&last_kick_ms, (atomic_val_t)k_uptime_get_32());
	atomic_set(&setpoint_timeout_ms, (atomic_val_t)timeout_ms);
}

uint32_t motor_safety_setpoint_timeout(void)
{
	return (uint32_t)atomic_get(&setpoint_timeout_ms);
}

void motor_safety_kick(void)
{
	atomic_set(&last_kick_ms, (atomic_val_t)k_uptime_get_32());
}

void motor_safety_require_heartbeat(bool required)
{
	heartbeat_required = required;
}

void motor_safety_watchdog_test(void)
{
	LOG_WRN("Watchdog test: control interrupt stopped, reset expected in %d ms",
		WDT_TIMEOUT_MS);
	motor_safety_disarm();
	adc_manager_irq_enable(false);
}

/* ---------------------------------------------------------------------- */
/* Supervisor                                                             */
/* ---------------------------------------------------------------------- */

static void report_new_faults(void)
{
	uint32_t now = motor_safety_faults();
	uint32_t fresh = now & ~(uint32_t)atomic_get(&faults_reported);

	if (fresh == 0U) {
		return;
	}
	atomic_or(&faults_reported, (atomic_val_t)fresh);

	for (size_t i = 0; i < ARRAY_SIZE(fault_names); i++) {
		if (fresh & BIT(i)) {
			LOG_ERR("FAULT: %s, bridge off", fault_names[i]);
		}
	}
	if (fresh & MOTOR_FAULT_NFAULT) {
		log_drv_status();
	}
}

static void supervisor(void *p1, void *p2, void *p3)
{
	uint32_t last_heartbeat = 0;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_sleep(SUPERVISOR_PERIOD);

		report_new_faults();

		/* Offset fault while running: the ISR trips too, this catches it idle */
		if (adc_manager_offset_fault() && motor_safety_state() == MOTOR_STATE_RUNNING) {
			motor_safety_trip(MOTOR_FAULT_CSA_OFFSET);
		}

		uint32_t timeout = motor_safety_setpoint_timeout();

		if (timeout != 0U && motor_safety_state() == MOTOR_STATE_RUNNING &&
		    k_uptime_get_32() - (uint32_t)atomic_get(&last_kick_ms) > timeout) {
			motor_safety_trip(MOTOR_FAULT_SETPOINT);
		}

		/* Feed only while the control interrupt is alive */
		uint32_t hb = adc_manager_heartbeat();

		if (wdt_channel >= 0 && (!heartbeat_required || hb != last_heartbeat)) {
			wdt_feed(wdt, wdt_channel);
		}
		last_heartbeat = hb;
	}
}

static void check_reset_cause(void)
{
	uint32_t cause = 0;

	if (hwinfo_get_reset_cause(&cause) == 0) {
		reset_by_watchdog = (cause & RESET_WATCHDOG) != 0U;
		hwinfo_clear_reset_cause();
	}
	if (reset_by_watchdog) {
		LOG_ERR("Last reset was caused by the WATCHDOG (control loop stopped)");
	}
}

static int watchdog_start(void)
{
	if (!device_is_ready(wdt)) {
		return -ENODEV;
	}

	struct wdt_timeout_cfg cfg = {
		.window = {.min = 0, .max = WDT_TIMEOUT_MS},
		.flags = WDT_FLAG_RESET_SOC,
	};

	wdt_channel = wdt_install_timeout(wdt, &cfg);
	if (wdt_channel < 0) {
		return wdt_channel;
	}
	return wdt_setup(wdt, WDT_OPT_PAUSE_HALTED_BY_DBG);
}

int motor_safety_init(void)
{
	check_reset_cause();

	IRQ_CONNECT(TIM1_BRK_IRQN, 1, tim1_brk_isr, NULL, 0);
	irq_enable(TIM1_BRK_IRQN);
	if (drv8334_nfault_active(&drv_cfg)) {
		/* Already low: trip now, the edge may have come before the IRQ */
		motor_safety_trip(MOTOR_FAULT_NFAULT);
	} else {
		break_irq_rearm();
	}

	int ret = watchdog_start();

	if (ret < 0) {
		LOG_ERR("Watchdog not started: %d", ret);
	} else {
		LOG_INF("Watchdog running, %d ms", WDT_TIMEOUT_MS);
	}

	k_thread_create(&supervisor_thread, supervisor_stack,
			K_THREAD_STACK_SIZEOF(supervisor_stack), supervisor,
			NULL, NULL, NULL, SUPERVISOR_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&supervisor_thread, "motor_safety");

	return ret;
}
