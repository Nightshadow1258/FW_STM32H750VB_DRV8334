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
 *          current recorded at 20 kHz. tau from the 63 % crossing, minus
 *          the 1.5-sample delay until the new duty acts, L = tau * R.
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
#define IDENT_I_MAX     10.0f /* A, highest allowed test current */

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

/*
 * Encoder check ("motor ident sweep"): with the identified parameters, a
 * current vector is turned in MOTOR_SWEEP_POINTS steps through one
 * mechanical revolution forward and back. At every point the rotor settles
 * and the measured electrical angle is compared with the commanded one:
 *   error  e = commanded - measured (electrical)
 *   mean of forward and back = offset error at that position
 *   half the difference      = friction lag
 *   variation of the mean    = remaining encoder nonlinearity (+ cogging)
 */
#define MOTOR_SWEEP_POINTS 64
#define MOTOR_SWEEP_I_DEFAULT 5.0f

struct motor_sweep_result {
	bool done;
	bool ok;
	const char *error;

	float i_test;
	uint8_t pole_pairs;    /* parameters the sweep ran with */
	int8_t direction;
	float offset_rad;
	float theta0_rad;      /* commanded angle of point 0, point k: + k * step */
	uint16_t n_fwd;        /* points recorded so far */
	uint16_t n_back;
	uint32_t c_fwd[MOTOR_SWEEP_POINTS]; /* ABI counts, forward approach */
	uint32_t c_back[MOTOR_SWEEP_POINTS];

	/* Evaluation (valid when ok), electrical radians */
	float offset_err;      /* circular mean of the per-point means */
	float friction;        /* mean half difference forward/back */
	float nl_pp;           /* peak-to-peak of the per-point mean - offset_err */
	float nl_rms;
	float nl_h1_amp;       /* once-per-turn component of it */
	float nl_h1_phase_rad; /* mechanical angle of its maximum */
	float offset_new_rad;  /* suggested offset = offset_rad - offset_err */
};

/* One sweep point for display, angles in degrees */
struct motor_sweep_point {
	float abi_deg;   /* raw ABI angle (forward reading) */
	float lin_deg;   /* after the MPS linearization */
	float e_fwd;     /* electrical error, forward approach */
	float e_back;    /* electrical error, backward approach */
	float mean;      /* offset error at this point */
	float half;      /* friction lag */
};

/** @brief Start the sweep (needs pole pairs, encoder and R parameters). */
int motor_ident_sweep_start(float i_test);

const struct motor_sweep_result *motor_ident_sweep_result(void);

/** @brief Point k of a finished sweep; -EINVAL for k out of range / no data. */
int motor_ident_sweep_point(int k, struct motor_sweep_point *pt);

/**
 * @brief Use the suggested offset (RAM only, then motor_params_save()).
 * @return 0, -ENODATA without a good sweep, -ESTALE if the encoder
 *         parameters changed since the sweep.
 */
int motor_ident_sweep_apply(void);

#endif /* MOTOR_IDENT_H_ */
