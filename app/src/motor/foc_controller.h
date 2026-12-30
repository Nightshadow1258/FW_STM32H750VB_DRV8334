/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Motor control loop, run from the 20 kHz ADC interrupt.
 *
 * Every current sample it
 *   1. checks the software current limit (2 samples over i_max -> trip),
 *   2. tracks the encoder (unwrapped position and electrical angle),
 *   3. drives the selected output mode:
 *        OFF            nothing (bridge off)
 *        VOLTAGE_VECTOR voltage vector of magnitude V at an angle that may
 *                       rotate at a fixed speed (open loop)
 *        CURRENT_VECTOR current vector of magnitude i_ref at an angle that may
 *                       rotate (I-f drive: alignment, identification).
 *                       Two PI controllers in a frame turning with the
 *                       vector angle: d along it (set point i_ref), q across
 *                       it (set point 0), plus dead-time compensation. This
 *                       is the FOC current loop with an open-loop angle.
 *        TORQUE         closed current loop (FOC): the same PI controllers in
 *                       the rotor frame, angle from the encoder. Iq makes
 *                       torque, Id is normally 0. A speed limiter reduces Iq
 *                       above the speed limit (an unloaded motor would run up).
 *   4. feeds the measurement helpers used by motor_ident.c (averaging,
 *      step-response capture).
 *
 * The dead-time compensation follows the commanded current, not the measured
 * one: the measured current is noisy around zero and made the compensation
 * flip at 20 kHz (audible).
 */

#ifndef FOC_CONTROLLER_H_
#define FOC_CONTROLLER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define OPEN_LOOP_MAX_AMP_PCT 30.0f /* Hard safety clamp for open-loop drive */

/* Highest duty cycle: the peak current sample needs the low-side on-time */
#define FOC_DUTY_MAX 0.90f

enum foc_mode {
	FOC_MODE_OFF = 0,
	FOC_MODE_VOLTAGE_VECTOR,
	FOC_MODE_CURRENT_VECTOR,
	FOC_MODE_TORQUE,
};

/* Current loop bandwidth of CURRENT_VECTOR (PI with kp = w*L, ki = w*R) */
#define FOC_IVEC_BW_HZ    200.0f
/* Without a known L: pure I controller at this bandwidth */
#define FOC_IVEC_BW_I_HZ  50.0f
/* Dead-time compensation: linear in the phase current within +-band */
#define FOC_DT_COMP_BAND_A 0.5f

/* TORQUE: speed limit at start-up, and how far above it Iq reaches 0 */
#define FOC_SPEED_LIMIT_RPM_DEFAULT 1000.0f
#define FOC_SPEED_LIMIT_RPM_MAX     5000.0f
#define FOC_SPEED_LIMIT_BAND        0.2f   /* fraction of the limit */
/* Speed estimate: low-pass time constant */
#define FOC_SPEED_FILTER_S          0.005f
/*
 * Angle latency in TORQUE mode, in samples: the current is sampled, the
 * new duty is preloaded and becomes active at the next update, and is then
 * applied for one period (centre one half period later).
 */
#define FOC_ANGLE_DELAY_SAMPLES     1.5f

struct foc_telemetry {
	enum foc_mode mode;
	float i[3];            /* A */
	float v_mag;           /* commanded vector magnitude, V */
	float i_ref;           /* CURRENT_VECTOR set point, A */
	float i_vec;           /* current along the vector angle (d), A */
	float i_q;             /* current across the vector angle (q), A */
	float id_ref;          /* TORQUE set points, A */
	float iq_ref;
	float iq_limited;      /* Iq after the speed limiter, A */
	float speed_rpm;       /* mechanical, from the encoder (filtered) */
	float speed_limit_rpm;
	float dt_comp;         /* dead-time compensation, V per phase */
	float angle_cmd;       /* commanded electrical angle, rad */
	float speed_cmd;       /* rad/s electrical */
	uint32_t enc_counts;   /* 0 .. AS5047P_ABI_COUNTS_PER_REV-1 */
	int32_t enc_position;  /* unwrapped counts since boot */
	float elec_angle;      /* rad, from encoder and motor_params */
	float vbus;            /* V used for the duty calculation */
};

/* Old open-loop shell interface ("spin") */
struct open_loop_config {
	bool enabled;
	float frequency_hz;
	float amplitude_pct;
	float angle_rad;
};

/** @brief Register the control hook with adc_manager. */
int foc_init(void);

/**
 * @brief Output a voltage vector (arms the bridge through motor_safety).
 *
 * @param v_mag     magnitude in V (phase peak), clamped to the duty range
 * @param angle     start angle, rad electrical (0 = phase A axis)
 * @param speed     rotation, rad/s electrical (0 = fixed vector)
 * @return 0, or the motor_safety_arm() error.
 */
int foc_voltage_vector(float v_mag, float angle, float speed);

/** @brief Change magnitude/angle/speed of a running vector (no re-arm). */
void foc_voltage_vector_update(float v_mag, float angle, float speed);

/**
 * @brief Current-regulated vector (arms the bridge if needed). Switching
 *        from a running voltage vector is bumpless.
 *
 * @param i_ref  current along the vector, A
 * @param kp     proportional gain, V/A
 * @param ki     integral gain, V/(A*s); see foc_ivec_gains()
 * @return 0, -EINVAL for a bad gain, or the motor_safety_arm() error.
 */
int foc_current_vector(float i_ref, float angle, float speed, float kp, float ki);

void foc_current_vector_update(float i_ref, float angle, float speed);

/**
 * @brief Closed current loop (FOC) with the angle from the encoder. Arms the
 *        bridge if needed; from another running mode it restarts the PI
 *        controllers. Needs valid encoder parameters (offset, direction, pole
 *        pairs).
 *
 * @param iq  torque current, A (sign = direction)
 * @param id  field current, A (normally 0)
 * @param kp, ki  see foc_ivec_gains()
 * @return 0, -EINVAL for a bad gain, -ENODATA without encoder parameters,
 *         or the motor_safety_arm() error.
 */
int foc_torque(float iq, float id, float kp, float ki);

/** @brief Change the set points of a running TORQUE mode. */
void foc_torque_update(float iq, float id);

/** @brief Speed limit of the TORQUE mode, rpm (mechanical, both directions). */
void foc_set_speed_limit_rpm(float rpm);
float foc_get_speed_limit_rpm(void);

/** @brief Filtered mechanical speed from the encoder, rpm. */
float foc_speed_rpm(void);

/**
 * @brief PI gains for the current loop from the phase resistance and
 *        inductance: kp = w*L, ki = w*R with w = 2*pi*FOC_IVEC_BW_HZ (the PI
 *        zero cancels the motor pole). Without L (l_h <= 0): kp = 0 and an
 *        I controller at FOC_IVEC_BW_I_HZ.
 */
void foc_ivec_gains(float r_ohm, float l_h, float *kp, float *ki);

/**
 * @brief Dead-time compensation, V added per phase in the direction of its
 *        current (CURRENT_VECTOR only). Default: dead time * f_pwm * Vbus.
 *        motor_ident measures it (3/4 of the R-fit offset V0).
 */
void foc_set_dt_comp(float volts);
float foc_get_dt_comp(void);

/** @brief Stop driving and disarm the bridge. */
void foc_stop(void);

enum foc_mode foc_get_mode(void);
void foc_get_telemetry(struct foc_telemetry *t);

/** @brief Unwrapped encoder position in counts (ISR maintained). */
int32_t foc_encoder_position(void);

/** @brief Current angle of the voltage vector (it may be rotating). */
float foc_vector_angle(void);

/* --- measurement helpers for motor_ident.c --------------------------- */

/** @brief Start averaging the phase currents (all samples from now on). */
void foc_avg_start(void);

/** @brief Averages since foc_avg_start(); returns the number of samples. */
uint32_t foc_avg_get(float avg[3]);

/**
 * @brief Record phase A current: every @p decim-th sample into @p buf.
 *        The vector magnitude switches to @p v_step at sample @p pre, so the
 *        buffer holds @p pre samples before the step and the step response.
 */
void foc_capture_step(float *buf, size_t n, size_t pre, uint32_t decim, float v_step);
/* (voltage vector mode only) */
bool foc_capture_done(void);

/* --- open loop shell compatibility ------------------------------------ */

const struct open_loop_config *foc_get_open_loop_config(void);
int foc_open_loop_start(float frequency_hz, float amplitude_pct);
void foc_open_loop_stop(void);

#endif /* FOC_CONTROLLER_H_ */
