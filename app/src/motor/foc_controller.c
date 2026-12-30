/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <math.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/linker/section_tags.h>

#include <arm_math.h>

#include "adc_manager.h"
#include "as5047p_abi.h"
#include "board_info.h"
#include "foc_controller.h"
#include "motor_params.h"
#include "motor_safety.h"
#include "pwm_timer.h"

#define TWO_PI_F   (2.0f * PI)
#define SQRT3_2    0.86602540f
#define INV_SQRT3  0.57735027f
#define LOOP_DT_S  (1.0f / 20000.0f) /* one current sample per PWM period */

/* Consecutive samples over the current limit that trip the bridge */
#define OVERCURRENT_SAMPLES 2U

/* Everything the ISR touches lives in DTCM */
static struct {
	/* commands, written by threads */
	volatile enum foc_mode mode;
	volatile float v_mag;
	volatile float speed;
	volatile float angle;      /* integrated in the ISR while rotating */
	volatile bool angle_set;   /* thread asks the ISR to jump to angle_req */
	volatile float angle_req;
	volatile float i_ref;
	volatile float id_ref;     /* TORQUE */
	volatile float iq_ref;
	float iq_lim;              /* Iq after the speed limiter */
	float speed_limit;         /* rad/s mechanical */
	float kp;
	float ki;
	float integ_d;
	float integ_q;
	float dt_comp;
	float vbus;
	float v_limit;
	float pwm_arr;
	float i_vec;
	float i_q;

	/* encoder */
	uint32_t enc_last;
	int32_t enc_pos;
	float elec_angle;
	float speed_mech;          /* rad/s, filtered */

	uint32_t oc_count;
	float i[3];

	/* averaging */
	volatile bool avg_on;
	float avg_sum[3];
	volatile uint32_t avg_n;

	/* step capture */
	float *cap_buf;
	size_t cap_len;
	size_t cap_pre;
	volatile size_t cap_idx;
	uint32_t cap_decim;
	uint32_t cap_div;
	float cap_v_step;
	volatile bool cap_active;
} ctl __dtcm_bss_section;

static float open_loop_freq_hz;
static float open_loop_amp_pct;

/* ---------------------------------------------------------------------- */
/* Control ISR (zero latency: no kernel calls)                            */
/* ---------------------------------------------------------------------- */

static __itcm_section float wrap_2pi(float a)
{
	while (a >= TWO_PI_F) {
		a -= TWO_PI_F;
	}
	while (a < 0.0f) {
		a += TWO_PI_F;
	}
	return a;
}

static __itcm_section void track_encoder(const struct motor_params *mp)
{
	const uint32_t cpr = AS5047P_ABI_COUNTS_PER_REV;
	const uint32_t counts = as5047p_abi_counts();
	int32_t delta = (int32_t)counts - (int32_t)ctl.enc_last;

	/* Shortest way round: the rotor moves far less than half a turn per sample */
	if (delta > (int32_t)(cpr / 2U)) {
		delta -= (int32_t)cpr;
	} else if (delta < -(int32_t)(cpr / 2U)) {
		delta += (int32_t)cpr;
	}
	ctl.enc_pos += delta;
	ctl.enc_last = counts;

	/* Speed: counts per sample, low-pass filtered */
	const float alpha = LOOP_DT_S / FOC_SPEED_FILTER_S;
	const float w = (float)delta * (TWO_PI_F / (float)cpr / LOOP_DT_S);

	ctl.speed_mech += alpha * (w - ctl.speed_mech);

	if (mp->valid & MOTOR_PARAM_VALID_ENCODER) {
		float mech = as5047p_abi_mech_angle_rad(counts);
		float e = (float)mp->enc_direction * mech * (float)mp->pole_pairs -
			  mp->enc_offset_rad;

		ctl.elec_angle = wrap_2pi(e);
	}
}

/* Phase voltages -> duty cycles (centred at 50 %) */
static __itcm_section void write_phases(float va, float vb, float vc)
{
	const float inv_vbus = 1.0f / ctl.vbus;
	float d[3] = {0.5f + va * inv_vbus, 0.5f + vb * inv_vbus, 0.5f + vc * inv_vbus};

	for (int p = 0; p < 3; p++) {
		d[p] = d[p] < 0.0f ? 0.0f : (d[p] > FOC_DUTY_MAX ? FOC_DUTY_MAX : d[p]);
	}

	pwm_timer_write_duty_ticks((uint32_t)(d[0] * ctl.pwm_arr), (uint32_t)(d[1] * ctl.pwm_arr),
				   (uint32_t)(d[2] * ctl.pwm_arr));
}

/* Inverse Clarke of (v_alpha, v_beta) */
static __itcm_section void write_alpha_beta(float va_, float vb_, const float comp[3])
{
	write_phases(va_ + comp[0], -0.5f * va_ + SQRT3_2 * vb_ + comp[1],
		     -0.5f * va_ - SQRT3_2 * vb_ + comp[2]);
}

/* Dead-time loss of one phase: dt_comp in the direction of its current */
static __itcm_section float dt_comp(float i)
{
	float x = i * (1.0f / FOC_DT_COMP_BAND_A);

	x = x > 1.0f ? 1.0f : (x < -1.0f ? -1.0f : x);
	return ctl.dt_comp * x;
}

/*
 * Two PI controllers in the frame of the angle (c, s): d set point id, q set
 * point iq. The dead-time compensation uses the commanded phase currents.
 */
static __itcm_section void current_loop(float c, float s, float id, float iq)
{
	const float e_d = id - ctl.i_vec;
	const float e_q = iq - ctl.i_q;

	ctl.integ_d += ctl.ki * e_d * LOOP_DT_S;
	ctl.integ_q += ctl.ki * e_q * LOOP_DT_S;

	float v_d = ctl.kp * e_d + ctl.integ_d;
	float v_q = ctl.kp * e_q + ctl.integ_q;
	const float mag2 = v_d * v_d + v_q * v_q;

	/* Limit the vector; scaling the integrators back is the anti-windup */
	if (mag2 > ctl.v_limit * ctl.v_limit) {
		const float k = ctl.v_limit / sqrtf(mag2);

		v_d *= k;
		v_q *= k;
		ctl.integ_d *= k;
		ctl.integ_q *= k;
	}
	ctl.v_mag = sqrtf(v_d * v_d + v_q * v_q);

	/* Commanded phase currents: inverse Park, inverse Clarke */
	const float ia = id * c - iq * s;
	const float ib = id * s + iq * c;
	const float comp[3] = {dt_comp(ia), dt_comp(-0.5f * ia + SQRT3_2 * ib),
			       dt_comp(-0.5f * ia - SQRT3_2 * ib)};

	write_alpha_beta(v_d * c - v_q * s, v_d * s + v_q * c, comp);
}

/*
 * Iq reduced linearly to 0 between the speed limit and (1 + band) * limit.
 * dir: encoder direction, so that w has the sign positive Iq turns towards.
 */
static __itcm_section float limit_iq(float iq, int8_t dir)
{
	const float w = (float)dir * ctl.speed_mech;

	/* Only limit torque that drives the motor faster in its direction */
	if (iq * w <= 0.0f) {
		return iq;
	}
	const float over = (fabsf(w) - ctl.speed_limit) / (FOC_SPEED_LIMIT_BAND * ctl.speed_limit);

	if (over <= 0.0f) {
		return iq;
	}
	return over >= 1.0f ? 0.0f : iq * (1.0f - over);
}

static __itcm_section void measurement_helpers(void)
{
	if (ctl.avg_on) {
		ctl.avg_sum[0] += ctl.i[0];
		ctl.avg_sum[1] += ctl.i[1];
		ctl.avg_sum[2] += ctl.i[2];
		ctl.avg_n++;
	}

	if (ctl.cap_active) {
		if (ctl.cap_idx == ctl.cap_pre && ctl.cap_div == 0U) {
			ctl.v_mag = ctl.cap_v_step; /* step after the pre-trigger samples */
		}
		if (ctl.cap_div == 0U) {
			ctl.cap_buf[ctl.cap_idx++] = ctl.i[0];
			if (ctl.cap_idx >= ctl.cap_len) {
				ctl.cap_active = false;
			}
		}
		if (++ctl.cap_div >= ctl.cap_decim) {
			ctl.cap_div = 0;
		}
	}
}

static __itcm_section void control_hook(const struct phase_currents *pc)
{
	const struct motor_params *mp = motor_params_get();
	const bool bridge_on = pwm_timer_outputs_enabled_fast();

	ctl.i[0] = pc->i[0];
	ctl.i[1] = pc->i[1];
	ctl.i[2] = pc->i[2];

	/* 1. Protection */
	if (bridge_on) {
		if (!pc->offsets_valid) {
			motor_safety_trip(MOTOR_FAULT_CSA_OFFSET);
		} else if (fabsf(pc->i[0]) > mp->i_max_a || fabsf(pc->i[1]) > mp->i_max_a ||
			   fabsf(pc->i[2]) > mp->i_max_a) {
			if (++ctl.oc_count >= OVERCURRENT_SAMPLES) {
				motor_safety_trip(MOTOR_FAULT_OVERCURRENT);
			}
		} else {
			ctl.oc_count = 0;
		}
	}

	/* 2. Position */
	track_encoder(mp);

	/* 3. Output. A trip leaves the mode set: drop it, a restart re-arms */
	if (ctl.mode != FOC_MODE_OFF && motor_safety_state() != MOTOR_STATE_RUNNING) {
		ctl.mode = FOC_MODE_OFF;
	}
	if (ctl.angle_set) {
		ctl.angle = ctl.angle_req;
		ctl.angle_set = false;
	}
	if (ctl.mode == FOC_MODE_TORQUE) {
		/* Rotor angle at the centre of the next PWM period */
		const float w_e = (float)mp->enc_direction * (float)mp->pole_pairs * ctl.speed_mech;

		ctl.angle = wrap_2pi(ctl.elec_angle + w_e * FOC_ANGLE_DELAY_SAMPLES * LOOP_DT_S);
	} else if (ctl.mode != FOC_MODE_OFF) {
		ctl.angle = wrap_2pi(ctl.angle + ctl.speed * LOOP_DT_S);
	}
	if (ctl.mode != FOC_MODE_OFF) {
		const float c = arm_cos_f32(ctl.angle);
		const float s = arm_sin_f32(ctl.angle);
		/* Clarke, then the component along the vector angle */
		const float i_alpha = pc->i[0];
		const float i_beta = (pc->i[0] + 2.0f * pc->i[1]) * INV_SQRT3;

		ctl.i_vec = i_alpha * c + i_beta * s;
		ctl.i_q = -i_alpha * s + i_beta * c;

		if (ctl.mode == FOC_MODE_TORQUE) {
			ctl.iq_lim = limit_iq(ctl.iq_ref, mp->enc_direction);
			current_loop(c, s, ctl.id_ref, ctl.iq_lim);
		} else if (ctl.mode == FOC_MODE_CURRENT_VECTOR) {
			current_loop(c, s, ctl.i_ref, 0.0f);
		} else {
			static const float no_comp[3];

			write_alpha_beta(ctl.v_mag * c, ctl.v_mag * s, no_comp);
		}
	}

	/* 4. Identification helpers */
	measurement_helpers();
}

/* ---------------------------------------------------------------------- */
/* Thread API                                                             */
/* ---------------------------------------------------------------------- */

int foc_init(void)
{
	ctl.mode = FOC_MODE_OFF;
	ctl.vbus = board_info_vbus_nom();
	ctl.v_limit = (FOC_DUTY_MAX - 0.5f) * ctl.vbus;
	ctl.dt_comp = (float)PWM_TIMER_DEAD_TIME_NS * 1e-9f * 20000.0f * ctl.vbus;
	ctl.pwm_arr = (float)LL_TIM_GetAutoReload(pwm_timer_get_instance());
	ctl.enc_last = as5047p_abi_counts();
	ctl.speed_limit = FOC_SPEED_LIMIT_RPM_DEFAULT * (TWO_PI_F / 60.0f);
	adc_manager_set_current_hook(control_hook);
	return 0;
}

static void set_angle_speed(float angle, float speed)
{
	ctl.speed = speed;
	ctl.angle_req = wrap_2pi(angle);
	ctl.angle_set = true;
}

static void set_vector(float v_mag, float angle, float speed)
{
	/* Never more than the duty range allows */
	ctl.v_mag = v_mag > ctl.v_limit ? ctl.v_limit : (v_mag < 0.0f ? 0.0f : v_mag);
	set_angle_speed(angle, speed);
}

static bool running(void)
{
	return ctl.mode != FOC_MODE_OFF && motor_safety_state() == MOTOR_STATE_RUNNING;
}

/* Fresh start: the bridge is armed first, the ISR only drives once mode is set */
static int start(enum foc_mode mode)
{
	ctl.vbus = board_info_vbus_nom();
	ctl.v_limit = (FOC_DUTY_MAX - 0.5f) * ctl.vbus;

	int ret = motor_safety_arm();

	if (ret == 0) {
		ctl.mode = mode;
	}
	return ret;
}

int foc_voltage_vector(float v_mag, float angle, float speed)
{
	if (running()) {
		set_vector(v_mag, angle, speed);
		ctl.mode = FOC_MODE_VOLTAGE_VECTOR;
		return 0;
	}
	set_vector(v_mag, angle, speed);
	return start(FOC_MODE_VOLTAGE_VECTOR);
}

void foc_voltage_vector_update(float v_mag, float angle, float speed)
{
	set_vector(v_mag, angle, speed);
}

int foc_current_vector(float i_ref, float angle, float speed, float kp, float ki)
{
	if (!(ki > 0.0f) || kp < 0.0f) {
		return -EINVAL;
	}

	const bool was_voltage = running() && ctl.mode == FOC_MODE_VOLTAGE_VECTOR;
	const bool was_torque = running() && ctl.mode == FOC_MODE_TORQUE;

	if (running() && ctl.mode == FOC_MODE_CURRENT_VECTOR) {
		ctl.kp = kp;
		ctl.ki = ki;
		ctl.i_ref = i_ref;
		set_angle_speed(angle, speed);
		return 0;
	}

	/*
	 * Mode switch: the ISR must not run the PI with half-set state. Drop to
	 * OFF (outputs keep the last duty for a few samples), then start over.
	 * From a voltage vector the d integrator starts at its voltage minus the
	 * dead-time loss that the compensation now covers (about 4/3 dt_comp).
	 */
	float integ_d = 0.0f;

	if (was_voltage) {
		integ_d = ctl.v_mag - 4.0f / 3.0f * ctl.dt_comp;
		integ_d = integ_d > 0.0f ? integ_d : 0.0f;
	}
	if (was_voltage || was_torque) {
		ctl.mode = FOC_MODE_OFF;
	}
	ctl.kp = kp;
	ctl.ki = ki;
	ctl.i_ref = i_ref;
	ctl.integ_d = integ_d;
	ctl.integ_q = 0.0f;
	set_angle_speed(angle, speed);

	if (was_voltage || was_torque) {
		ctl.mode = FOC_MODE_CURRENT_VECTOR;
		return 0;
	}
	ctl.v_mag = 0.0f;
	return start(FOC_MODE_CURRENT_VECTOR);
}

void foc_ivec_gains(float r_ohm, float l_h, float *kp, float *ki)
{
	if (l_h > 0.0f) {
		const float w = 2.0f * PI * FOC_IVEC_BW_HZ;

		*kp = w * l_h;
		*ki = w * r_ohm;
	} else {
		*kp = 0.0f;
		*ki = 2.0f * PI * FOC_IVEC_BW_I_HZ * r_ohm;
	}
}

void foc_set_dt_comp(float volts)
{
	ctl.dt_comp = volts < 0.0f ? 0.0f : (volts > 1.0f ? 1.0f : volts);
}

float foc_get_dt_comp(void)
{
	return ctl.dt_comp;
}

void foc_current_vector_update(float i_ref, float angle, float speed)
{
	ctl.i_ref = i_ref;
	set_angle_speed(angle, speed);
}

int foc_torque(float iq, float id, float kp, float ki)
{
	const struct motor_params *mp = motor_params_get();
	const uint32_t need = MOTOR_PARAM_VALID_ENCODER | MOTOR_PARAM_VALID_POLE_PAIRS;

	if (!(ki > 0.0f) || kp < 0.0f) {
		return -EINVAL;
	}
	if ((mp->valid & need) != need) {
		return -ENODATA;
	}
	if (running() && ctl.mode == FOC_MODE_TORQUE) {
		ctl.kp = kp;
		ctl.ki = ki;
		foc_torque_update(iq, id);
		return 0;
	}

	/* From another mode: stop driving, reset the controllers, start over */
	const bool was_running = running();

	ctl.mode = FOC_MODE_OFF;
	ctl.kp = kp;
	ctl.ki = ki;
	ctl.integ_d = 0.0f;
	ctl.integ_q = 0.0f;
	ctl.iq_lim = 0.0f;
	ctl.v_mag = 0.0f;
	foc_torque_update(iq, id);

	if (was_running) {
		ctl.mode = FOC_MODE_TORQUE;
		return 0;
	}
	return start(FOC_MODE_TORQUE);
}

void foc_torque_update(float iq, float id)
{
	ctl.iq_ref = iq;
	ctl.id_ref = id;
}

void foc_set_speed_limit_rpm(float rpm)
{
	rpm = rpm < 1.0f ? 1.0f : (rpm > FOC_SPEED_LIMIT_RPM_MAX ? FOC_SPEED_LIMIT_RPM_MAX : rpm);
	ctl.speed_limit = rpm * (TWO_PI_F / 60.0f);
}

float foc_get_speed_limit_rpm(void)
{
	return ctl.speed_limit * (60.0f / TWO_PI_F);
}

float foc_speed_rpm(void)
{
	return ctl.speed_mech * (60.0f / TWO_PI_F);
}

void foc_stop(void)
{
	ctl.mode = FOC_MODE_OFF;
	ctl.cap_active = false;
	ctl.avg_on = false;
	motor_safety_disarm();
	pwm_timer_stop_outputs(); /* back to 50 % */
}

enum foc_mode foc_get_mode(void)
{
	return ctl.mode;
}

void foc_get_telemetry(struct foc_telemetry *t)
{
	t->mode = ctl.mode;
	t->i[0] = ctl.i[0];
	t->i[1] = ctl.i[1];
	t->i[2] = ctl.i[2];
	t->v_mag = ctl.v_mag;
	t->i_ref = ctl.i_ref;
	t->i_vec = ctl.i_vec;
	t->i_q = ctl.i_q;
	t->id_ref = ctl.id_ref;
	t->iq_ref = ctl.iq_ref;
	t->iq_limited = ctl.iq_lim;
	t->speed_rpm = foc_speed_rpm();
	t->speed_limit_rpm = foc_get_speed_limit_rpm();
	t->dt_comp = ctl.dt_comp;
	t->angle_cmd = ctl.angle;
	t->speed_cmd = ctl.speed;
	t->enc_counts = ctl.enc_last;
	t->enc_position = ctl.enc_pos;
	t->elec_angle = ctl.elec_angle;
	t->vbus = ctl.vbus;
}

int32_t foc_encoder_position(void)
{
	return ctl.enc_pos;
}

float foc_vector_angle(void)
{
	return ctl.angle;
}

void foc_avg_start(void)
{
	ctl.avg_on = false;
	ctl.avg_sum[0] = 0.0f;
	ctl.avg_sum[1] = 0.0f;
	ctl.avg_sum[2] = 0.0f;
	ctl.avg_n = 0;
	ctl.avg_on = true;
}

uint32_t foc_avg_get(float avg[3])
{
	const uint32_t n = ctl.avg_n;

	for (int p = 0; p < 3; p++) {
		avg[p] = n ? ctl.avg_sum[p] / (float)n : 0.0f;
	}
	return n;
}

void foc_capture_step(float *buf, size_t n, size_t pre, uint32_t decim, float v_step)
{
	ctl.cap_active = false;
	ctl.cap_buf = buf;
	ctl.cap_len = n;
	ctl.cap_pre = pre < n ? pre : 0U;
	ctl.cap_idx = 0;
	ctl.cap_div = 0;
	ctl.cap_decim = decim ? decim : 1U;
	ctl.cap_v_step = v_step;
	ctl.cap_active = true;
}

bool foc_capture_done(void)
{
	return !ctl.cap_active;
}

/* ---------------------------------------------------------------------- */
/* Open loop ("spin" shell)                                               */
/* ---------------------------------------------------------------------- */

const struct open_loop_config *foc_get_open_loop_config(void)
{
	static struct open_loop_config cfg;

	cfg.enabled = ctl.mode != FOC_MODE_OFF && ctl.speed != 0.0f;
	cfg.frequency_hz = open_loop_freq_hz;
	cfg.amplitude_pct = open_loop_amp_pct;
	cfg.angle_rad = ctl.angle;
	return &cfg;
}

int foc_open_loop_start(float frequency_hz, float amplitude_pct)
{
	if (amplitude_pct <= 0.0f || frequency_hz == 0.0f) {
		foc_open_loop_stop();
		return 0;
	}
	if (amplitude_pct > OPEN_LOOP_MAX_AMP_PCT) {
		amplitude_pct = OPEN_LOOP_MAX_AMP_PCT;
	}

	open_loop_freq_hz = frequency_hz;
	open_loop_amp_pct = amplitude_pct;

	/* amplitude in % of the full duty swing: 100 % = +-Vbus/2 */
	const float vbus = board_info_vbus_nom();
	const float v = amplitude_pct / 100.0f * vbus / 2.0f;

	return foc_voltage_vector(v, running() ? ctl.angle : 0.0f, TWO_PI_F * frequency_hz);
}

void foc_open_loop_stop(void)
{
	foc_stop();
}
