/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Safety layer of the motor drive.
 *
 * States: DISABLED (bridge off) -> RUNNING (armed) -> FAULT (latched).
 *
 * Every fault does the same, from any context including the zero-latency
 * control ISR: clear TIM1 MOE (all gate inputs low), set DRVOFF and latch
 * the cause. "motor clear" re-arms only when the cause is gone.
 *
 * Sources:
 *   - nFAULT of the DRV8334 on TIM1_BKIN: hardware break, the timer clears
 *     MOE without software; the break interrupt latches the fault
 *   - software overcurrent, CSA offset fault (control ISR)
 *   - setpoint timeout (supervisor thread)
 *   - IWDG: the supervisor feeds it only while the control ISR runs, a dead
 *     loop resets the MCU (reported after boot)
 */

#ifndef MOTOR_SAFETY_H_
#define MOTOR_SAFETY_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/sys/util.h>

enum motor_state {
	MOTOR_STATE_DISABLED = 0,
	MOTOR_STATE_RUNNING,
	MOTOR_STATE_FAULT,
};

/* Fault causes (bit mask) */
#define MOTOR_FAULT_OVERCURRENT  BIT(0)
#define MOTOR_FAULT_NFAULT       BIT(1) /* DRV8334 nFAULT / TIM1 break */
#define MOTOR_FAULT_CSA_OFFSET   BIT(2)
#define MOTOR_FAULT_DRV_SPI      BIT(3)
#define MOTOR_FAULT_SETPOINT     BIT(4) /* no setpoint within the timeout */
#define MOTOR_FAULT_ENCODER      BIT(5)

/**
 * @brief Set up the break interrupt, the watchdog and the supervisor thread.
 *        Call after the PWM timer and the DRV8334 are initialized.
 */
int motor_safety_init(void);

/**
 * @brief Trip: outputs off, DRVOFF high, cause latched. Safe from any
 *        context, also the zero-latency ISR (register writes only).
 */
void motor_safety_trip(uint32_t cause);

/**
 * @brief Arm the bridge (thread context): checks state, nFAULT and the
 *        current offsets, re-enables the gate driver if needed, sets MOE.
 *
 * @return 0, -EPERM in FAULT state, -EAGAIN if the offsets are not valid,
 *         -EIO if nFAULT is active or the gate driver does not answer.
 */
int motor_safety_arm(void);

/** @brief Bridge off without a fault (thread or ISR). */
void motor_safety_disarm(void);

/**
 * @brief Leave the FAULT state (thread context). Reads and clears the
 *        DRV8334 faults, recalibrates the current offsets.
 *
 * @return 0, or -EBUSY if a cause is still present (nFAULT low, ...).
 */
int motor_safety_clear(void);

enum motor_state motor_safety_state(void);
uint32_t motor_safety_faults(void);
const char *motor_safety_state_name(enum motor_state s);

/** @brief Print names of the bits in @p faults ("none" if 0). */
const char *motor_safety_fault_name(uint32_t fault_bit);

/** @brief True if the last reset came from the watchdog. */
bool motor_safety_reset_by_watchdog(void);

/**
 * @brief Setpoint watchdog: while RUNNING, motor_safety_kick() must be
 *        called at least every @p timeout_ms, otherwise the bridge trips
 *        (MOTOR_FAULT_SETPOINT). 0 disables it (default, for the shell).
 */
void motor_safety_set_setpoint_timeout(uint32_t timeout_ms);
uint32_t motor_safety_setpoint_timeout(void);
void motor_safety_kick(void);

/**
 * @brief Require the control ISR heartbeat for feeding the IWDG. Set once
 *        the ADC interrupt runs; without it the IWDG is fed unconditionally.
 */
void motor_safety_require_heartbeat(bool required);

/** @brief Test: stop the control ISR, the IWDG must reset the MCU. */
void motor_safety_watchdog_test(void);

#endif /* MOTOR_SAFETY_H_ */
