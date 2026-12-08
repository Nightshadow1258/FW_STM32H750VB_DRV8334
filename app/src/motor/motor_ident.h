/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Motor parameter identification ("motor ident").
 *
 * Runs at standstill with open-loop voltage vectors (no current loop
 * needed), under the normal safety layer with a lowered current limit:
 *
 *   1. R:  voltage vector on the phase A axis, raised in fine steps from
 *          30 % to 100 % of the test current. R = slope of a line fitted
 *          to the (I, V) points, so the dead-time voltage error (the
 *          offset of that line) drops out.
 *   2. L:  voltage step between the first and last fit point, phase A
 *          current recorded at 20 kHz. tau from the 63 % crossing,
 *          L = tau * R.
 *   3. Pole pairs and direction: current-regulated vector turned slowly through
 *          IDENT_ELEC_REVS electrical revolutions, the encoder travel gives
 *          p = revs * counts_per_rev / travel and the sign the direction.
 *   4. Encoder offset: the rotor is aligned to angle 0, approached from
 *          both sides, the circular mean of both readings is the offset.
 *
 * The motor must be free to turn (no load, brake released).
 */

#ifndef MOTOR_IDENT_H_
#define MOTOR_IDENT_H_

#include <stdbool.h>
#include <stdint.h>

#define IDENT_I_DEFAULT 2.0f /* A, test current */
#define IDENT_I_MAX     6.0f /* A, highest allowed test current */

struct motor_ident_result {
	bool done;            /* finished (successfully or not) */
	bool ok;              /* all steps passed */
	const char *error;    /* reason when !ok */

	float i_test;
	float r_ohm;
	float l_h;
	float tau_s;
	float v_dt;           /* dead-time loss per phase, V (3/4 of the R fit offset) */
	uint8_t pole_pairs;
	int8_t direction;
	float offset_rad;
	float pole_pair_ratio;  /* over one mechanical turn, should be close to an integer */
	int32_t hysteresis_counts; /* difference of the two alignment readings */
	float ib_ratio;         /* i_b / i_a during step 1, ideal -0.5 */
	float ic_ratio;
};

/** @brief Start the sequence in the background (thread context). */
int motor_ident_start(float i_test);

bool motor_ident_running(void);

const struct motor_ident_result *motor_ident_result(void);

/**
 * @brief Copy the result into the active motor parameters (not stored, use
 *        motor_params_save() afterwards).
 */
int motor_ident_apply(void);

#endif /* MOTOR_IDENT_H_ */
