/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <arm_math.h>

#include "as5047p_abi.h"
#include "board_info.h"
#include "foc_controller.h"
#include "motor_ident.h"
#include "motor_params.h"
#include "motor_safety.h"

LOG_MODULE_REGISTER(motor_ident, LOG_LEVEL_INF);

#define TWO_PI_F   (2.0f * PI)
#define SAMPLE_S   (1.0f / 20000.0f)

/* Current limit while identifying: test current * factor + margin */
#define IDENT_TRIP_FACTOR   1.5f
#define IDENT_TRIP_MARGIN_A 0.5f
/* Step 1: voltage ramp, coarse to R_FIT_START * i_test, then fine steps */
#define RAMP_STEP_FRAC      0.001f /* of Vbus per coarse step */
#define FINE_STEP_MIN_FRAC  0.0002f /* about one PWM tick */
#define R_FIT_START         0.3f   /* fit from 30 % of the test current ... */
#define R_FIT_POINTS        10     /* ... with about this many points */
#define R_FIT_MAX_POINTS    40
#define RAMP_MAX_FRAC       0.20f  /* give up above this (no motor?) */
#define RAMP_SETTLE_MS      30
#define AVG_MS              20
/* Step 2: step response */
#define CAPTURE_LEN         400
#define CAPTURE_PRE         40  /* samples before the step: start current */
#define CAPTURE_MAX_DECIM   64
#define L_REPEATS           4   /* tau = mean of this many step responses */
#define L_STEP_LOW          0.5f /* step from 50 % to 100 % of the test current */
/* Step command to effect, in raw 20 kHz samples (CCR preload + averaging);
 * 1.0 overestimated tau by 6-7 % in the simulation, 1.5 gives ~0 % bias */
#define STEP_DELAY_SAMPLES  1.5f
/* Step 3/4: rotation */
#define IDENT_ELEC_REVS     2
#define ROTATE_STEPS        400
#define ROTATE_STEP_MS      10 /* 2 electrical revs in 4 s */
#define ALIGN_MS            500
#define MAX_POLE_PAIRS      50

#define STACK_SIZE 1536
#define PRIORITY   6

/* Encoder sweep */
#define SWEEP_MOVE_STEPS    20  /* ROTATE_STEP_MS each: 200 ms per point */
#define SWEEP_SETTLE_MS     200
#define SWEEP_SLIP_RAD      (PI / 2.0f) /* abort above this error */

static struct motor_ident_result result;
static struct motor_sweep_result sweep;
static volatile bool running;
static float capture_buf[CAPTURE_LEN];

enum job {
	JOB_IDENT,
	JOB_SWEEP,
};
static enum job job;

/* Error target of the running job */
static bool *job_ok = &result.ok;
static const char **job_error = &result.error;

static K_SEM_DEFINE(start_sem, 0, 1);

/* ---------------------------------------------------------------------- */

static bool faulted(void)
{
	return motor_safety_state() == MOTOR_STATE_FAULT;
}

static int fail(const char *why)
{
	*job_ok = false;
	*job_error = why;
	return -EIO;
}

static float wrap_pi(float a)
{
	a = fmodf(a + PI, TWO_PI_F);
	if (a < 0.0f) {
		a += TWO_PI_F;
	}
	return a - PI;
}

/* Average phase currents over AVG_MS after RAMP_SETTLE_MS of settling */
static void measure(float v, float i_avg[3])
{
	foc_voltage_vector_update(v, 0.0f, 0.0f);
	k_msleep(RAMP_SETTLE_MS);
	foc_avg_start();
	k_msleep(AVG_MS);
	foc_avg_get(i_avg);
}

/* Step 1: resistance
 *
 * The first few hundred mV only cover the dead-time voltage error, so R is
 * the slope dV/dI of a straight line fitted to the points between 30 % and
 * 100 % of the test current, where that error is constant. The fine step is
 * picked from the slope at the end of the coarse ramp.
 */
static int ident_r(float vbus, float *v1, float *v2)
{
	const float i_target = result.i_test;
	const float coarse = RAMP_STEP_FRAC * vbus;
	float i[3];
	float v = 0.0f;
	float i_prev = 0.0f;
	float v_start = 0.0f;
	float i_start = 0.0f;
	float di_dv = 0.0f;

	/*
	 * Coarse ramp to the full test current: the rotor turns into the vector
	 * on the way (the back-EMF while it moves would bend the fit). Remember
	 * where 30 % was reached, hold, then fit from there in fine steps.
	 */
	while (true) {
		v += coarse;
		if (v > RAMP_MAX_FRAC * vbus) {
			return fail("no current at 20 % of Vbus: motor connected? phases ok?");
		}
		measure(v, i);
		if (faulted()) {
			return fail("fault during R measurement");
		}
		if (i[0] < -0.2f * i_target) {
			LOG_ERR("V = %.3f V at 0 deg: i_a %.3f  i_b %.3f  i_c %.3f A "
				"(expected i_a > 0, i_b = i_c = -i_a/2)",
				(double)v, (double)i[0], (double)i[1], (double)i[2]);
			return fail("phase A current negative for a positive voltage: "
				    "current sign (CURRENT_SIGN) or phase order wrong");
		}
		if (v_start == 0.0f && i[0] >= R_FIT_START * i_target) {
			v_start = v;
			i_start = i[0];
			di_dv = (i[0] - i_prev) / coarse;
		}
		if (i[0] >= i_target) {
			break;
		}
		i_prev = i[0];
	}
	k_msleep(ALIGN_MS);

	v = v_start;
	measure(v, i);
	ARG_UNUSED(i_start);

	/* Fine step for about R_FIT_POINTS points up to the test current */
	float fine = di_dv > 0.0f ? (i_target - i[0]) / ((float)R_FIT_POINTS * di_dv) : coarse;

	fine = CLAMP(fine, FINE_STEP_MIN_FRAC * vbus, coarse);

	/* Least squares V = R * I + V0 */
	float si = 0.0f, sv = 0.0f, sii = 0.0f, siv = 0.0f;
	int n = 0;

	*v1 = v;
	while (true) {
		si += i[0];
		sv += v;
		sii += i[0] * i[0];
		siv += i[0] * v;
		n++;
		if (i[0] >= i_target || n >= R_FIT_MAX_POINTS) {
			break;
		}
		v += fine;
		if (v > RAMP_MAX_FRAC * vbus) {
			return fail("test current not reached below 20 % of Vbus");
		}
		measure(v, i);
		if (faulted()) {
			return fail("fault during R measurement");
		}
	}
	const float den = (float)n * sii - si * si;

	if (n < 4 || den <= 0.0f) {
		return fail("too few points for the R fit");
	}
	result.r_ohm = ((float)n * siv - si * sv) / den;
	if (!(result.r_ohm > 0.0f)) {
		return fail("R fit not positive: current not rising with voltage");
	}
	const float v0 = (sv - result.r_ohm * si) / (float)n;

	result.v_dt = 0.75f * v0; /* V0 = 4/3 of the per-phase loss at 0 deg */

	result.ib_ratio = i[1] / i[0];
	result.ic_ratio = i[2] / i[0];
	LOG_INF("R = %.4f Ohm (%d points, %.3f..%.3f V, step %.1f mV, V0 %.3f V)",
		(double)result.r_ohm, n, (double)*v1, (double)v, (double)(fine * 1e3f),
		(double)v0);

	/* Voltages for the L step, from the fitted line (less noise than points) */
	*v1 = v0 + result.r_ohm * L_STEP_LOW * i_target;
	*v2 = v0 + result.r_ohm * i_target;
	return 0;
}

/* Index (with fraction) where the buffer first crosses level, or -1 */
static float crossing(const float *buf, size_t n, float level)
{
	for (size_t k = 1; k < n; k++) {
		if (buf[k] >= level) {
			float d = buf[k] - buf[k - 1];

			return (float)(k - 1) + (d > 0.0f ? (level - buf[k - 1]) / d : 0.0f);
		}
	}
	return -1.0f;
}

static float mean(const float *buf, size_t from, size_t to)
{
	float s = 0.0f;

	for (size_t k = from; k < to; k++) {
		s += buf[k];
	}
	return s / (float)(to - from);
}

/* Step 2: inductance from the step response v1 -> v2 */
/* One step response v1 -> v2; tau in s, 0 if it did not settle, < 0 on error */
static float step_tau(float v1, float v2, uint32_t decim)
{
	foc_voltage_vector_update(v1, 0.0f, 0.0f);
	k_msleep(100);

	foc_capture_step(capture_buf, CAPTURE_LEN, CAPTURE_PRE, decim, v2);
	while (!foc_capture_done()) {
		k_msleep(5);
		if (faulted()) {
			fail("fault during L measurement");
			return -1.0f;
		}
	}

	const size_t n = CAPTURE_LEN;
	const float i_start = mean(capture_buf, 0, CAPTURE_PRE);
	const float i_end = mean(capture_buf, n * 9 / 10, n);
	const float di = i_end - i_start;

	if (di < 0.1f * result.i_test) {
		fail("no current step seen");
		return -1.0f;
	}

	const float x = crossing(capture_buf + CAPTURE_PRE, n - CAPTURE_PRE,
				 i_start + 0.632f * di);

	/*
	 * Settled if tau is within the first fifth of the record (then the
	 * end average sits beyond 4 tau, > 98 %). Not a slope test: noise.
	 */
	if (x < 0.0f || x * 5.0f > (float)(n - CAPTURE_PRE)) {
		return 0.0f;
	}
	/*
	 * The step is written in the ISR of sample CAPTURE_PRE, the preloaded
	 * duty becomes active at the next update event and each sample is a
	 * PWM-period average: in total STEP_DELAY_SAMPLES raw samples
	 * (independent of decim) before the current starts to rise.
	 */
	const float tau = (x * (float)decim - STEP_DELAY_SAMPLES) * SAMPLE_S;

	return tau > SAMPLE_S ? tau : SAMPLE_S;
}

/* Step 2: inductance, from the mean time constant of L_REPEATS steps */
static int ident_l(float v1, float v2)
{
	uint32_t decim = 1;
	float tau;

	/* Longest record needed? Try faster sampling first */
	while (true) {
		tau = step_tau(v1, v2, decim);
		if (tau < 0.0f) {
			return -EIO;
		}
		if (tau > 0.0f) {
			break;
		}
		decim *= 4U;
		if (decim > CAPTURE_MAX_DECIM) {
			return fail("step response did not settle (L/R too large?)");
		}
	}

	float sum = tau, t_min = tau, t_max = tau;

	for (int k = 1; k < L_REPEATS; k++) {
		tau = step_tau(v1, v2, decim);
		if (tau <= 0.0f) {
			return tau < 0.0f ? -EIO : fail("step response did not settle");
		}
		sum += tau;
		t_min = MIN(t_min, tau);
		t_max = MAX(t_max, tau);
	}

	tau = sum / (float)L_REPEATS;
	if (tau < 5.0f * (float)decim * SAMPLE_S) {
		LOG_WRN("L near the resolution limit (tau < 3 samples)");
	}
	result.tau_s = tau;
	result.l_h = tau * result.r_ohm;
	LOG_INF("tau = %.1f us (%d steps %.3f->%.3f V, %.1f..%.1f us), L = %.1f uH",
		(double)(tau * 1e6f), L_REPEATS, (double)v1, (double)v2, (double)(t_min * 1e6f),
		(double)(t_max * 1e6f), (double)(result.l_h * 1e6f));
	return 0;
}

/* Move the current vector from angle a to b in @p steps */
static int rotate(float i, float a, float b, int steps)
{
	for (int k = 1; k <= steps; k++) {
		foc_current_vector_update(i, a + (b - a) * (float)k / (float)steps, 0.0f);
		k_msleep(ROTATE_STEP_MS);
		if (faulted()) {
			return fail("fault while turning the rotor");
		}
	}
	return 0;
}

static float counts_to_elec(uint32_t counts, int dir, int pp)
{
	return (float)dir * as5047p_abi_mech_angle_rad(counts) * (float)pp;
}

/*
 * Steps 3 and 4: pole pairs, direction, encoder offset.
 * Current regulated: with an open-loop voltage the dead-time error changes
 * as the phase currents change sign, and the current runs away.
 */
static int ident_encoder(float i_align)
{
	const int32_t cpr = AS5047P_ABI_COUNTS_PER_REV;

	float kp, ki;

	foc_set_dt_comp(result.v_dt);
	foc_ivec_gains(result.r_ohm, result.l_h, &kp, &ki);
	if (foc_current_vector(i_align, 0.0f, 0.0f, kp, ki) < 0) {
		return fail("current vector mode could not start");
	}
	k_msleep(ALIGN_MS);
	const int32_t p0 = foc_encoder_position();

	/* Forward through IDENT_ELEC_REVS revolutions, ending at angle 0 */
	if (rotate(i_align, 0.0f, IDENT_ELEC_REVS * TWO_PI_F, ROTATE_STEPS) < 0) {
		return -EIO;
	}
	foc_current_vector_update(i_align, 0.0f, 0.0f);
	k_msleep(ALIGN_MS);
	const int32_t p1 = foc_encoder_position();

	const int32_t travel = p1 - p0;

	LOG_INF("Encoder travel %d counts for %d electrical revolutions", travel,
		IDENT_ELEC_REVS);
	if (abs(travel) < cpr / (2 * MAX_POLE_PAIRS)) {
		return fail("rotor did not turn: blocked, too little current, or no encoder");
	}

	float ratio = (float)IDENT_ELEC_REVS * (float)cpr / (float)abs(travel);
	int pp = (int)lroundf(ratio);

	/*
	 * Check over one more mechanical revolution (pp electrical revs): the
	 * error from cogging at start and end shrinks with the longer travel.
	 */
	if (pp >= 1 && pp <= MAX_POLE_PAIRS) {
		if (rotate(i_align, 0.0f, (float)pp * TWO_PI_F, pp * ROTATE_STEPS / IDENT_ELEC_REVS) < 0) {
			return -EIO;
		}
		foc_current_vector_update(i_align, 0.0f, 0.0f);
		k_msleep(ALIGN_MS);

		const int32_t travel2 = foc_encoder_position() - p1;

		if (travel2 == 0) {
			return fail("rotor did not turn in the check revolution");
		}

		/* The longer travel decides; it must be a clean integer */
		const float ratio2 = (float)pp * (float)cpr / (float)abs(travel2);

		LOG_INF("Check: %d electrical revolutions = %d counts (one turn: %d), ratio %.3f",
			pp, travel2, cpr, (double)ratio2);
		if (fabsf(ratio2 - roundf(ratio2)) > 0.1f) {
			result.pole_pair_ratio = ratio2;
			return fail("pole pair ratio not an integer: rotor slipped (more current?)");
		}
		if ((int)lroundf(ratio2) != pp) {
			LOG_WRN("First estimate %d pole pairs (ratio %.2f) corrected to %d", pp,
				(double)ratio, (int)lroundf(ratio2));
		}
		ratio = ratio2;
		pp = (int)lroundf(ratio2);
	}

	/* Rotor sits at angle 0, reached in the forward direction */
	const uint32_t c_fwd = as5047p_abi_counts();

	result.pole_pair_ratio = ratio;
	if (pp < 1 || pp > MAX_POLE_PAIRS) {
		return fail("pole pair count out of range");
	}
	result.pole_pairs = (uint8_t)pp;
	result.direction = travel > 0 ? 1 : -1;

	/* Approach 0 from the other side: up to +90 degrees and back */
	if (rotate(i_align, 0.0f, PI / 2.0f, 50) < 0 ||
	    rotate(i_align, PI / 2.0f, 0.0f, 50) < 0) {
		return -EIO;
	}
	k_msleep(ALIGN_MS);
	const uint32_t c_back = as5047p_abi_counts();

	int32_t hyst = (int32_t)c_fwd - (int32_t)c_back;

	if (hyst > cpr / 2) {
		hyst -= cpr;
	} else if (hyst < -cpr / 2) {
		hyst += cpr;
	}
	result.hysteresis_counts = hyst;

	/* Circular mean of the two electrical readings */
	const float e1 = counts_to_elec(c_fwd, result.direction, pp);
	const float e2 = counts_to_elec(c_back, result.direction, pp);
	float off = atan2f(sinf(e1) + sinf(e2), cosf(e1) + cosf(e2));

	if (off < 0.0f) {
		off += TWO_PI_F;
	}
	result.offset_rad = off;

	LOG_INF("Pole pairs %d (ratio %.3f), direction %+d, offset %.1f deg, hysteresis %d counts",
		pp, (double)ratio, result.direction, (double)(off * 180.0f / PI), hyst);
	return 0;
}

/* Lowered trip level for a measurement at i_test; restored by session_end() */
static struct motor_params session_saved;

static int session_begin(float i_test)
{
	session_saved = *motor_params_get();

	/* The test current must stay clear of the active current limit */
	if (i_test > 0.8f * session_saved.i_max_a) {
		LOG_ERR("Current limit %.2f A", (double)session_saved.i_max_a);
		return fail("test current above 80 % of the current limit ('motor param set imax')");
	}

	struct motor_params tmp = session_saved;

	tmp.i_max_a = MIN(session_saved.i_max_a, IDENT_TRIP_FACTOR * i_test + IDENT_TRIP_MARGIN_A);
	motor_params_apply(&tmp);
	return 0;
}

/* Turns the result of foc_voltage_vector()/foc_current_vector() into a reason */
static int start_error(int ret)
{
	return fail(ret == -EAGAIN ? "current offsets not valid" :
		    ret == -EPERM ? "motor in FAULT, run 'motor clear'" :
				    "bridge could not be armed (nFAULT?)");
}

static void session_end(void)
{
	foc_stop();
	/* Restore the limit only: the job may not change other parameters */
	struct motor_params p = *motor_params_get();

	p.i_max_a = session_saved.i_max_a;
	motor_params_apply(&p);
}

static void run_ident(void)
{
	const float vbus = board_info_vbus_nom();
	float v1 = 0.0f;
	float v2 = 0.0f;

	if (session_begin(result.i_test) == 0) {
		int ret = foc_voltage_vector(0.0f, 0.0f, 0.0f);

		if (ret < 0) {
			start_error(ret);
		} else if (ident_r(vbus, &v1, &v2) == 0 && ident_l(v1, v2) == 0 &&
			   ident_encoder(result.i_test) == 0) {
			result.ok = true;
		}
		session_end();
	}
	result.done = true;

	if (result.ok) {
		LOG_INF("Identification done: 'motor ident show', then 'motor ident apply' "
			"and 'motor param save'");
	} else {
		LOG_ERR("Identification failed: %s", result.error);
	}
}

/* ---------------------------------------------------------------------- */
/* Encoder sweep                                                          */
/* ---------------------------------------------------------------------- */

/* Measured electrical angle for ABI counts, with the sweep's parameters */
static float sweep_measured(uint32_t counts)
{
	return counts_to_elec(counts, sweep.direction, sweep.pole_pairs) - sweep.offset_rad;
}

static float sweep_theta(int k)
{
	return sweep.theta0_rad +
	       (float)k * TWO_PI_F * (float)sweep.pole_pairs / (float)MOTOR_SWEEP_POINTS;
}

/* Electrical error commanded - measured at point k, wrapped to +-pi */
static float sweep_err(int k, const uint32_t *c)
{
	return wrap_pi(sweep_theta(k) - sweep_measured(c[k]));
}

/* Move to point k from angle "from", settle, read the encoder, check slip */
static int sweep_point(float from, int k, uint32_t *c)
{
	if (rotate(sweep.i_test, from, sweep_theta(k), SWEEP_MOVE_STEPS) < 0) {
		return -EIO;
	}
	k_msleep(SWEEP_SETTLE_MS);
	if (faulted()) {
		return fail("fault during the sweep");
	}
	c[k] = as5047p_abi_counts();

	const float e = sweep_err(k, c);

	if (fabsf(e) > SWEEP_SLIP_RAD) {
		LOG_ERR("Point %d: error %.1f deg el.", k, (double)(e * 180.0f / PI));
		return fail("rotor slipped or blocked (error > 90 deg el.): more current? load?");
	}
	return 0;
}

static void sweep_evaluate(void)
{
	const int n = MOTOR_SWEEP_POINTS;
	float m[MOTOR_SWEEP_POINTS];
	float s = 0.0f, c = 0.0f, fr = 0.0f;

	for (int k = 0; k < n; k++) {
		const float ef = sweep_err(k, sweep.c_fwd);
		const float eb = sweep_err(k, sweep.c_back);

		m[k] = atan2f(sinf(ef) + sinf(eb), cosf(ef) + cosf(eb));
		fr += wrap_pi(ef - eb) * 0.5f;
		s += sinf(m[k]);
		c += cosf(m[k]);
	}
	sweep.offset_err = atan2f(s, c);
	sweep.friction = fr / (float)n;

	float lo = 0.0f, hi = 0.0f, sq = 0.0f, a = 0.0f, b = 0.0f;

	for (int k = 0; k < n; k++) {
		const float r = wrap_pi(m[k] - sweep.offset_err);
		const float mech = as5047p_abi_mech_angle_rad(sweep.c_fwd[k]);

		lo = MIN(lo, r);
		hi = MAX(hi, r);
		sq += r * r;
		a += r * cosf(mech);
		b += r * sinf(mech);
	}
	sweep.nl_pp = hi - lo;
	sweep.nl_rms = sqrtf(sq / (float)n);
	sweep.nl_h1_amp = 2.0f * sqrtf(a * a + b * b) / (float)n;
	sweep.nl_h1_phase_rad = atan2f(b, a);
	if (sweep.nl_h1_phase_rad < 0.0f) {
		sweep.nl_h1_phase_rad += TWO_PI_F;
	}

	float off = fmodf(sweep.offset_rad - sweep.offset_err, TWO_PI_F);

	sweep.offset_new_rad = off < 0.0f ? off + TWO_PI_F : off;
}

static int sweep_turn(void)
{
	const struct motor_params *p = motor_params_get();
	const int n = MOTOR_SWEEP_POINTS;
	const float step = TWO_PI_F * (float)sweep.pole_pairs / (float)n;
	float kp, ki;

	/* Start at the rotor's present electrical angle: no jump when aligning */
	sweep.theta0_rad = sweep_measured(as5047p_abi_counts());

	foc_ivec_gains(p->r_phase_ohm, (p->valid & MOTOR_PARAM_VALID_L) ? p->l_phase_h : 0.0f,
		       &kp, &ki);
	int ret = foc_current_vector(sweep.i_test, sweep.theta0_rad - step, 0.0f, kp, ki);

	if (ret < 0) {
		return start_error(ret);
	}
	k_msleep(ALIGN_MS);

	/* Forward; point 0 is also approached from below */
	LOG_INF("Sweep forward (%d points)", n);
	for (int k = 0; k < n; k++) {
		if (sweep_point(sweep_theta(k) - step, k, sweep.c_fwd) < 0) {
			return -EIO;
		}
		sweep.n_fwd = (uint16_t)(k + 1);
	}

	/* One point beyond the last, then back down */
	if (rotate(sweep.i_test, sweep_theta(n - 1), sweep_theta(n), SWEEP_MOVE_STEPS) < 0) {
		return -EIO;
	}
	k_msleep(SWEEP_SETTLE_MS);
	LOG_INF("Sweep backward");
	for (int k = n - 1; k >= 0; k--) {
		if (sweep_point(sweep_theta(k + 1), k, sweep.c_back) < 0) {
			return -EIO;
		}
		sweep.n_back = (uint16_t)(n - k);
	}
	return 0;
}

static void run_sweep(void)
{
	if (session_begin(sweep.i_test) == 0) {
		if (sweep_turn() == 0) {
			sweep_evaluate();
			sweep.ok = true;
		}
		session_end();
	}
	sweep.done = true;

	if (sweep.ok) {
		LOG_INF("Sweep done: offset error %.1f deg el., friction %.1f deg el., "
			"nonlinearity %.1f deg el. p-p: 'motor ident sweepshow'",
			(double)(sweep.offset_err * 180.0f / PI),
			(double)(sweep.friction * 180.0f / PI),
			(double)(sweep.nl_pp * 180.0f / PI));
	} else {
		LOG_ERR("Sweep failed: %s", sweep.error);
	}
}

static void ident_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_sem_take(&start_sem, K_FOREVER);
		if (job == JOB_SWEEP) {
			job_ok = &sweep.ok;
			job_error = &sweep.error;
			run_sweep();
		} else {
			job_ok = &result.ok;
			job_error = &result.error;
			run_ident();
		}
		running = false;
	}
}

K_THREAD_DEFINE(motor_ident_tid, STACK_SIZE, ident_thread, NULL, NULL, NULL, PRIORITY, 0, 0);

int motor_ident_start(float i_test)
{
	if (running) {
		return -EBUSY;
	}
	if (!(i_test > 0.0f) || i_test > IDENT_I_MAX) {
		return -EINVAL;
	}

	memset(&result, 0, sizeof(result));
	result.i_test = i_test;
	job = JOB_IDENT;
	running = true;
	k_sem_give(&start_sem);
	return 0;
}

bool motor_ident_running(void)
{
	return running;
}

const struct motor_ident_result *motor_ident_result(void)
{
	return &result;
}

int motor_ident_apply(void)
{
	if (!result.done || !result.ok) {
		return -ENODATA;
	}

	struct motor_params p = *motor_params_get();

	p.pole_pairs = result.pole_pairs;
	p.enc_direction = result.direction;
	p.enc_offset_rad = result.offset_rad;
	p.r_phase_ohm = result.r_ohm;
	p.l_phase_h = result.l_h;
	foc_set_dt_comp(result.v_dt);
	p.valid |= MOTOR_PARAM_VALID_POLE_PAIRS | MOTOR_PARAM_VALID_ENCODER |
		   MOTOR_PARAM_VALID_R | MOTOR_PARAM_VALID_L;
	motor_params_apply(&p);
	return 0;
}

int motor_ident_sweep_start(float i_test)
{
	const struct motor_params *p = motor_params_get();
	const uint8_t need = MOTOR_PARAM_VALID_POLE_PAIRS | MOTOR_PARAM_VALID_ENCODER |
			     MOTOR_PARAM_VALID_R;

	if (running) {
		return -EBUSY;
	}
	if (!(i_test > 0.0f) || i_test > IDENT_I_MAX) {
		return -EINVAL;
	}
	if ((p->valid & need) != need) {
		return -ENODATA;
	}

	memset(&sweep, 0, sizeof(sweep));
	sweep.i_test = i_test;
	sweep.pole_pairs = p->pole_pairs;
	sweep.direction = p->enc_direction;
	sweep.offset_rad = p->enc_offset_rad;
	job = JOB_SWEEP;
	running = true;
	k_sem_give(&start_sem);
	return 0;
}

const struct motor_sweep_result *motor_ident_sweep_result(void)
{
	return &sweep;
}

int motor_ident_sweep_point(int k, struct motor_sweep_point *pt)
{
	const float r2d = 180.0f / PI;

	if (!sweep.done || !sweep.ok || k < 0 || k >= MOTOR_SWEEP_POINTS) {
		return -EINVAL;
	}

	const float ef = sweep_err(k, sweep.c_fwd);
	const float eb = sweep_err(k, sweep.c_back);

	pt->abi_deg = (float)sweep.c_fwd[k] * (360.0f / (float)AS5047P_ABI_COUNTS_PER_REV);
	pt->lin_deg = as5047p_abi_mech_angle_rad(sweep.c_fwd[k]) * r2d;
	pt->e_fwd = ef * r2d;
	pt->e_back = eb * r2d;
	pt->mean = atan2f(sinf(ef) + sinf(eb), cosf(ef) + cosf(eb)) * r2d;
	pt->half = wrap_pi(ef - eb) * 0.5f * r2d;
	return 0;
}

int motor_ident_sweep_apply(void)
{
	if (!sweep.done || !sweep.ok) {
		return -ENODATA;
	}

	struct motor_params p = *motor_params_get();

	if (p.pole_pairs != sweep.pole_pairs || p.enc_direction != sweep.direction ||
	    p.enc_offset_rad != sweep.offset_rad) {
		return -ESTALE;
	}
	p.enc_offset_rad = sweep.offset_new_rad;
	motor_params_apply(&p);
	/* sweep.offset_rad stays: the table keeps its meaning, a second apply is stale */
	return 0;
}
