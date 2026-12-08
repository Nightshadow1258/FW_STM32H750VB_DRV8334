/*
 * Copyright (c) 2025
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Application entry: brings up all subsystems in order.
 *
 * Everything else runs in the modules' own threads, ISRs and shell commands:
 *   config/   persistent parameters (param_store, board_info, mps_calib,
 *             motor_params)
 *   sensors/  AS5047P (SPI, ABI, characterization), phase current ADCs
 *   motor/    TIM1 PWM, DRV8334 gate driver, control ISR hook, safety
 *             (fault latch, nFAULT break, watchdog), identification
 *   comm/     CAN (FDCAN1 with TJA1043 transceiver),
 *             Ethernet (RMII with LAN8742A PHY, DHCP)
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "param_store.h"
#include "board_info.h"
#include "mps_calib.h"

#include "as5047p.h"
#include "as5047p_abi.h"
#include "as5047p_calib.h"
#include "adc_manager.h"

#include "pwm_timer.h"
#include "drv8334.h"
#include "foc_controller.h"
#include "motor_params.h"
#include "motor_safety.h"

#include "tja1043.h"
#include "lan8742.h"

LOG_MODULE_REGISTER(app, LOG_LEVEL_INF);

static void config_init(void)
{
	/* If storage fails, board_info and mps_calib fall back to defaults */
	param_store_init();
	board_info_init();
	mps_calib_init();
	motor_params_init();
}

static int position_sensor_setup(void)
{
	int ret = as5047p_abi_init();
	if (ret < 0) {
		LOG_WRN("ABI encoder not available: %d", ret);
	}

	as5047p_dump_registers();
	as5047p_set_abi_4096();
	as5047p_abi_sync_from_spi();
	as5047p_dump_registers();
	k_msleep(100);

	return as5047p_calib_init();
}

/*
 * Order matters:
 *   1. PWM timer running, outputs off (MOE = 0): ADC trigger, no current
 *   2. DRV8334 awake, CSAs enabled (they float before that)
 *   3. ADC interrupt running
 *   4. offsets calibrated with the bridge off
 *   5. control hook, then the safety layer (break input, watchdog)
 */
static void power_stage_init(void)
{
	pwm_timer_start_3phase_center_aligned();
	LOG_INF("TIM1 center aligned 3 phase PWM started, outputs off");

	int ret = drv8334_init(&drv_cfg);

	if (ret < 0) {
		LOG_ERR("DRV8334 initialization failed: %d", ret);
	} else {
		LOG_INF("DRV8334 initialized");
	}

	ret = adc_manager_start();
	if (ret < 0) {
		LOG_ERR("ADC start failed: %d", ret);
	} else {
		LOG_INF("ADC sampling started (peak: current, valley: offset)");
	}
	const bool adc_running = ret == 0;

	ret = adc_manager_calibrate_offsets();
	if (ret < 0) {
		LOG_WRN("Current offset calibration failed: %d", ret);
	} else {
		uint16_t off[ADC_MANAGER_NUM_PHASES];

		adc_manager_get_offsets(off);
		LOG_INF("Current offsets %u %u %u (%u %u %u mV)", off[0], off[1], off[2],
			adc_manager_raw_to_mv(off[0]), adc_manager_raw_to_mv(off[1]),
			adc_manager_raw_to_mv(off[2]));
	}

	foc_init();
	motor_safety_require_heartbeat(adc_running);
	motor_safety_init();
}

static void comm_init(void)
{
	int ret = tja1043_init(&can_cfg);

	if (ret < 0) {
		LOG_ERR("CAN initialization failed: %d", ret);
	} else {
		LOG_INF("CAN started");
	}

	/* Link up and the DHCP lease are reported later by lan8742.c */
	ret = lan8742_init(&eth_cfg);
	if (ret == -ENETDOWN) {
		LOG_ERR("Ethernet MAC failed, PHY reachable: try 'eth test'");
	} else if (ret < 0) {
		LOG_ERR("Ethernet initialization failed: %d", ret);
	} else {
		LOG_INF("Ethernet started, waiting for link and DHCP");
	}
}

int main(void)
{
	LOG_INF("Tick frequency: %d Hz", CONFIG_SYS_CLOCK_TICKS_PER_SEC);

	int ret = as5047p_init();

	if (ret < 0) {
		LOG_ERR("AS5047P init failed: %d", ret);
		return ret;
	}

	config_init();
	position_sensor_setup();
	power_stage_init();
	comm_init();

	LOG_INF("System ready");
	return 0;
}
