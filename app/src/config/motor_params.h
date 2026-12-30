/*
 * Copyright (c) 2026 Paul Reisch
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Motor parameters stored in the QSPI flash (NVS).
 *
 * Measured by "motor ident" (motor_ident.c) or set by hand with
 * "motor param set ...", written with "motor param save".
 *
 * Like mps_calib, two copies are kept: the control ISR reads the active one,
 * a change is copied into the other and the index is switched atomically.
 */

#ifndef MOTOR_PARAMS_H_
#define MOTOR_PARAMS_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/sys/util.h>

/*
 * Absolute software current limit of this firmware, in A. 15 A allows a 10 A
 * ident/sweep (test current <= 80 % of i_max needs i_max >= 12.5 A).
 * ADC range with 1 mOhm and gain 40: about +-41 A.
 */
#define MOTOR_PARAMS_I_MAX_LIMIT 15.0f
/* i_max without stored parameters */
#define MOTOR_PARAMS_I_MAX_DEFAULT 10.0f

/* Which fields hold real (measured or entered) values */
#define MOTOR_PARAM_VALID_POLE_PAIRS BIT(0)
#define MOTOR_PARAM_VALID_ENCODER    BIT(1) /* offset and direction */
#define MOTOR_PARAM_VALID_R          BIT(2)
#define MOTOR_PARAM_VALID_L          BIT(3)
#define MOTOR_PARAM_VALID_KT         BIT(4)

/*
 * Stored layout. If you change this struct, increase MOTOR_PARAMS_VERSION in
 * motor_params.c, otherwise old records would be misread.
 */
struct motor_params {
	uint8_t pole_pairs;
	int8_t enc_direction;   /* +1: encoder counts up with the electrical angle */
	uint8_t valid;          /* MOTOR_PARAM_VALID_* */
	uint8_t reserved;
	float enc_offset_rad;   /* electrical angle at encoder count 0, see below */
	float r_phase_ohm;      /* phase resistance (star equivalent) */
	float l_phase_h;        /* phase inductance (star equivalent) */
	float kt_nm_per_a;      /* torque constant, optional */
	float i_max_a;          /* software current limit, <= MOTOR_PARAMS_I_MAX_LIMIT */
};

/**
 * @brief Load the parameters from flash, or defaults (nothing valid,
 *        i_max = 10 A). Call after param_store_init().
 */
int motor_params_init(void);

/** @brief Active parameters (safe to call from the control ISR). */
const struct motor_params *motor_params_get(void);

/**
 * @brief Replace the active parameters (thread context). Clamps i_max.
 *        Not stored: call motor_params_save() for that.
 */
void motor_params_apply(const struct motor_params *p);

/** @brief Write the active parameters to flash (thread context). */
int motor_params_save(void);

/** @brief True if the active values come from a valid flash record. */
bool motor_params_stored(void);

#endif /* MOTOR_PARAMS_H_ */
