/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Shell commands "motor ...": safety state, current sensing,
 *       parameters and identification.
 */

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "adc_manager.h"
#include "as5047p_abi.h"
#include "drv8334.h"
#include "foc_controller.h"
#include "motor_ident.h"
#include "motor_params.h"
#include "motor_safety.h"

#define RAD2DEG (180.0f / 3.14159265f)
#define DEG2RAD (3.14159265f / 180.0f)

static int parse_float(const char *s, float *out)
{
	char *end;

	errno = 0;
	*out = strtof(s, &end);
	return (end == s || *end != '\0' || errno != 0 || !isfinite(*out)) ? -EINVAL : 0;
}

static void print_faults(const struct shell *sh, uint32_t f)
{
	if (f == 0U) {
		shell_print(sh, "Faults      : none");
		return;
	}
	for (int b = 0; b < 32; b++) {
		if (f & BIT(b)) {
			shell_print(sh, "Fault       : %s", motor_safety_fault_name(BIT(b)));
		}
	}
}

/* ---------------------------------------------------------------------- */
/* State                                                                  */
/* ---------------------------------------------------------------------- */

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	struct foc_telemetry t;
	uint16_t off[3];

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	foc_get_telemetry(&t);
	adc_manager_get_offsets(off);

	shell_print(sh, "State       : %s", motor_safety_state_name(motor_safety_state()));
	print_faults(sh, motor_safety_faults());
	shell_print(sh, "nFAULT      : %s", drv8334_nfault_active(&drv_cfg) ? "ACTIVE" : "ok");
	shell_print(sh, "Last reset  : %s",
		    motor_safety_reset_by_watchdog() ? "WATCHDOG" : "normal");
	shell_print(sh, "Currents    : %7.3f %7.3f %7.3f A (sum %.3f)", (double)t.i[0],
		    (double)t.i[1], (double)t.i[2], (double)(t.i[0] + t.i[1] + t.i[2]));
	shell_print(sh, "Offsets     : %u %u %u counts, %s, tracking %s", off[0], off[1],
		    off[2], adc_manager_offsets_valid() ? "valid" : "NOT VALID",
		    adc_manager_offset_tracking() ? "on" : "off");
	static const char *const modes[] = {"off", "voltage vector", "current vector",
					    "torque (FOC)"};

	shell_print(sh, "Output      : %s, |V| %.3f V at %.1f deg, %.2f Hz",
		    modes[t.mode], (double)t.v_mag,
		    (double)(t.angle_cmd * RAD2DEG), (double)(t.speed_cmd / (2.0f * 3.14159265f)));
	if (t.mode == FOC_MODE_CURRENT_VECTOR) {
		shell_print(sh, "Current vec.: d %.3f A (set %.3f A), q %.3f A (set 0)",
			    (double)t.i_vec, (double)t.i_ref, (double)t.i_q);
	}
	if (t.mode == FOC_MODE_TORQUE) {
		shell_print(sh, "FOC currents: d %.3f A (set %.3f A), q %.3f A (set %.3f A, "
			    "after speed limiter %.3f A)", (double)t.i_vec, (double)t.id_ref,
			    (double)t.i_q, (double)t.iq_ref, (double)t.iq_limited);
	}
	shell_print(sh, "Speed       : %.0f rpm (limit %.0f rpm in torque mode)",
		    (double)t.speed_rpm, (double)t.speed_limit_rpm);
	shell_print(sh, "Encoder     : %u counts, position %d, electrical %.1f deg",
		    t.enc_counts, t.enc_position, (double)(t.elec_angle * RAD2DEG));
	shell_print(sh, "Vbus (nom.) : %.1f V", (double)t.vbus);
	shell_print(sh, "Dead-time c.: %.3f V per phase", (double)t.dt_comp);
	shell_print(sh, "Setpoint TO : %u ms (0 = off)", motor_safety_setpoint_timeout());
	return 0;
}

static int cmd_fault(const struct shell *sh, size_t argc, char **argv)
{
	uint16_t stat[DRV8334_NUM_STAT_REGS];
	static const char *const names[] = {"IC_STAT1", "IC_STAT2", "IC_STAT3",
					    "IC_STAT4", "IC_STAT5", "IC_STAT6"};

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	print_faults(sh, motor_safety_faults());
	if (drv8334_read_status(&drv_cfg, stat) < 0) {
		shell_error(sh, "DRV8334 status not readable");
		return -EIO;
	}
	for (int i = 0; i < DRV8334_NUM_STAT_REGS; i++) {
		shell_print(sh, "%s    : 0x%04x", names[i], stat[i]);
	}
	shell_print(sh, "(IC_STAT1: bit14 FAULT, 13 WARN, 12 VDS, 11 VGS, 10 SNS_OCP, 9 OV, 8 UV)");
	return 0;
}

static int cmd_clear(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	int ret = motor_safety_clear();

	if (ret == -EBUSY) {
		shell_error(sh, "nFAULT still active, see 'motor fault'");
	} else if (ret < 0) {
		shell_error(sh, "Clear failed: %d", ret);
	} else {
		shell_print(sh, "State: %s", motor_safety_state_name(motor_safety_state()));
	}
	return ret;
}

static int cmd_stop(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	foc_stop();
	shell_print(sh, "Bridge off");
	return 0;
}

static int cmd_vector(const struct shell *sh, size_t argc, char **argv)
{
	float v, deg, hz = 0.0f;

	if (parse_float(argv[1], &v) || parse_float(argv[2], &deg) ||
	    (argc > 3 && parse_float(argv[3], &hz))) {
		shell_error(sh, "Use: motor vector <V> <angle deg> [Hz]");
		return -EINVAL;
	}

	int ret = foc_voltage_vector(v, deg * DEG2RAD, 2.0f * 3.14159265f * hz);

	if (ret < 0) {
		shell_error(sh, "Cannot arm: %d (-1 fault, -11 offsets, -5 nFAULT)", ret);
		return ret;
	}
	shell_print(sh, "Vector %.3f V at %.1f deg, %.2f Hz ('motor stop' to end)", (double)v,
		    (double)deg, (double)hz);
	return 0;
}

static int cmd_ivector(const struct shell *sh, size_t argc, char **argv)
{
	const struct motor_params *p = motor_params_get();
	float i, deg, hz = 0.0f;

	if (parse_float(argv[1], &i) || parse_float(argv[2], &deg) ||
	    (argc > 3 && parse_float(argv[3], &hz)) || i < 0.0f) {
		shell_error(sh, "Use: motor ivector <A> <angle deg> [Hz]");
		return -EINVAL;
	}
	if (!(p->valid & MOTOR_PARAM_VALID_R)) {
		shell_error(sh, "Phase resistance unknown: 'motor ident run' or 'motor param set r'");
		return -ENODATA;
	}
	if (i > 0.8f * p->i_max_a) {
		shell_error(sh, "Above 80 %% of the current limit (%.2f A)", (double)p->i_max_a);
		return -EINVAL;
	}

	float kp, ki;

	foc_ivec_gains(p->r_phase_ohm, (p->valid & MOTOR_PARAM_VALID_L) ? p->l_phase_h : 0.0f,
		       &kp, &ki);

	int ret = foc_current_vector(i, deg * DEG2RAD, 2.0f * 3.14159265f * hz, kp, ki);

	if (ret < 0) {
		shell_error(sh, "Cannot arm: %d (-1 fault, -11 offsets, -5 nFAULT)", ret);
		return ret;
	}
	shell_print(sh, "Current vector %.2f A at %.1f deg, %.2f Hz ('motor stop' to end)",
		    (double)i, (double)deg, (double)hz);
	return 0;
}

/* motor torque <Iq A> [Id A]: closed current loop with the encoder angle */
static int cmd_torque(const struct shell *sh, size_t argc, char **argv)
{
	const struct motor_params *p = motor_params_get();
	const uint32_t need = MOTOR_PARAM_VALID_R | MOTOR_PARAM_VALID_ENCODER |
			      MOTOR_PARAM_VALID_POLE_PAIRS;
	float iq, id = 0.0f;

	if (parse_float(argv[1], &iq) || (argc > 2 && parse_float(argv[2], &id))) {
		shell_error(sh, "Use: motor torque <Iq A> [Id A]");
		return -EINVAL;
	}
	if ((p->valid & need) != need) {
		shell_error(sh, "Motor not identified: run 'motor ident run', 'motor ident sweep' "
			    "and apply both");
		return -ENODATA;
	}
	if (sqrtf(iq * iq + id * id) > 0.8f * p->i_max_a) {
		shell_error(sh, "Above 80 %% of the current limit (%.2f A)", (double)p->i_max_a);
		return -EINVAL;
	}

	float kp, ki;

	foc_ivec_gains(p->r_phase_ohm, (p->valid & MOTOR_PARAM_VALID_L) ? p->l_phase_h : 0.0f,
		       &kp, &ki);

	int ret = foc_torque(iq, id, kp, ki);

	if (ret < 0) {
		shell_error(sh, "Cannot start: %d (-1 fault, -11 offsets, -5 nFAULT)", ret);
		return ret;
	}
	shell_print(sh, "Torque mode: Iq %.2f A, Id %.2f A, speed limit %.0f rpm "
		    "('motor stop' to end)", (double)iq, (double)id,
		    (double)foc_get_speed_limit_rpm());
	return 0;
}

static int cmd_speedlimit(const struct shell *sh, size_t argc, char **argv)
{
	float rpm;

	if (argc > 1) {
		if (parse_float(argv[1], &rpm) || rpm < 1.0f || rpm > FOC_SPEED_LIMIT_RPM_MAX) {
			shell_error(sh, "Use: motor speedlimit [rpm] (1..%.0f)",
				    (double)FOC_SPEED_LIMIT_RPM_MAX);
			return -EINVAL;
		}
		foc_set_speed_limit_rpm(rpm);
	}
	shell_print(sh, "Speed limit %.0f rpm in torque mode (RAM only), now %.0f rpm",
		    (double)foc_get_speed_limit_rpm(), (double)foc_speed_rpm());
	return 0;
}

static int cmd_dtcomp(const struct shell *sh, size_t argc, char **argv)
{
	float v;

	if (argc > 1) {
		if (parse_float(argv[1], &v) || v < 0.0f || v > 1.0f) {
			shell_error(sh, "Use: motor dtcomp [V] (0..1)");
			return -EINVAL;
		}
		foc_set_dt_comp(v);
	}
	shell_print(sh, "Dead-time compensation %.3f V per phase (RAM only)",
		    (double)foc_get_dt_comp());
	return 0;
}

static int cmd_timeout(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	motor_safety_set_setpoint_timeout((uint32_t)strtoul(argv[1], NULL, 10));
	shell_print(sh, "Setpoint timeout %u ms", motor_safety_setpoint_timeout());
	return 0;
}

static int cmd_wdtest(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_warn(sh, "Stopping the control interrupt: the watchdog resets the MCU");
	k_msleep(50);
	motor_safety_watchdog_test();
	return 0;
}

/* ---------------------------------------------------------------------- */
/* Current sensing                                                        */
/* ---------------------------------------------------------------------- */

static int cmd_adc(const struct shell *sh, size_t argc, char **argv)
{
	struct adc_manager_stats st;
	const float cyc_per_us = (float)SystemCoreClock / 1e6f;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	adc_manager_get_stats(&st);
	shell_print(sh, "Current samples     : %u", st.current_samples);
	shell_print(sh, "Offset updates      : %u (skipped %u, rejected %u)", st.offset_updates,
		    st.offset_skipped, st.offset_rejected);
	shell_print(sh, "Since last offset   : %u samples", st.samples_since_offset);
	shell_print(sh, "ADC1/2 not in sync  : %u", st.not_in_sync);
	shell_print(sh, "ISR max, offset path: %.2f us", (double)(st.max_cycles_offset / cyc_per_us));
	shell_print(sh, "ISR max, current    : %.2f us", (double)(st.max_cycles_current / cyc_per_us));
	shell_print(sh, "Scale               : %.6f A/count",
		    (double)adc_manager_amps_per_count());
	shell_print(sh, "Offset fault        : %s", adc_manager_offset_fault() ? "YES" : "no");
	return 0;
}

static int cmd_adc_reset(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	adc_manager_reset_stats();
	shell_print(sh, "Statistics reset");
	return 0;
}

static int cmd_offsets_cal(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	int ret = adc_manager_calibrate_offsets();

	if (ret == -EBUSY) {
		shell_error(sh, "Bridge is on: 'motor stop' first");
	} else if (ret < 0) {
		shell_error(sh, "Calibration failed: %d", ret);
	} else {
		uint16_t off[3];

		adc_manager_get_offsets(off);
		shell_print(sh, "Offsets %u %u %u counts", off[0], off[1], off[2]);
	}
	return ret;
}

static int cmd_offsets_track(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	if (strcmp(argv[1], "on") == 0) {
		adc_manager_set_offset_tracking(true);
	} else if (strcmp(argv[1], "off") == 0) {
		adc_manager_set_offset_tracking(false);
	} else {
		shell_error(sh, "Use: motor offsets track on|off");
		return -EINVAL;
	}
	shell_print(sh, "Offset tracking %s", argv[1]);
	return 0;
}

/* ---------------------------------------------------------------------- */
/* Parameters                                                             */
/* ---------------------------------------------------------------------- */

static int cmd_param_show(const struct shell *sh, size_t argc, char **argv)
{
	const struct motor_params *p = motor_params_get();

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

#define V(bit) ((p->valid & (bit)) ? "" : "  (not set)")
	shell_print(sh, "Pole pairs  : %u%s", p->pole_pairs, V(MOTOR_PARAM_VALID_POLE_PAIRS));
	shell_print(sh, "Enc. dir    : %+d%s", p->enc_direction, V(MOTOR_PARAM_VALID_ENCODER));
	shell_print(sh, "Enc. offset : %.2f deg el.%s", (double)(p->enc_offset_rad * RAD2DEG),
		    V(MOTOR_PARAM_VALID_ENCODER));
	shell_print(sh, "R phase     : %.4f Ohm%s", (double)p->r_phase_ohm, V(MOTOR_PARAM_VALID_R));
	shell_print(sh, "L phase     : %.1f uH%s", (double)(p->l_phase_h * 1e6f),
		    V(MOTOR_PARAM_VALID_L));
	shell_print(sh, "Kt          : %.4f Nm/A%s", (double)p->kt_nm_per_a,
		    V(MOTOR_PARAM_VALID_KT));
	shell_print(sh, "Current lim.: %.2f A (max %.0f A)", (double)p->i_max_a,
		    (double)MOTOR_PARAMS_I_MAX_LIMIT);
	shell_print(sh, "Stored      : %s", motor_params_stored() ? "yes" : "no");
#undef V
	return 0;
}

static int cmd_param_set(const struct shell *sh, size_t argc, char **argv)
{
	struct motor_params p = *motor_params_get();
	float v;

	ARG_UNUSED(argc);

	if (parse_float(argv[2], &v)) {
		shell_error(sh, "Invalid number");
		return -EINVAL;
	}

	if (strcmp(argv[1], "pp") == 0 && v >= 1.0f && v <= 50.0f) {
		p.pole_pairs = (uint8_t)v;
		p.valid |= MOTOR_PARAM_VALID_POLE_PAIRS;
	} else if (strcmp(argv[1], "dir") == 0 && (v == 1.0f || v == -1.0f)) {
		p.enc_direction = (int8_t)v;
	} else if (strcmp(argv[1], "offset") == 0) {
		p.enc_offset_rad = fmodf(v, 360.0f) * DEG2RAD;
		p.valid |= MOTOR_PARAM_VALID_ENCODER;
	} else if (strcmp(argv[1], "r") == 0 && v > 0.0f) {
		p.r_phase_ohm = v;
		p.valid |= MOTOR_PARAM_VALID_R;
	} else if (strcmp(argv[1], "l") == 0 && v > 0.0f) {
		p.l_phase_h = v * 1e-6f;
		p.valid |= MOTOR_PARAM_VALID_L;
	} else if (strcmp(argv[1], "kt") == 0 && v > 0.0f) {
		p.kt_nm_per_a = v;
		p.valid |= MOTOR_PARAM_VALID_KT;
	} else if (strcmp(argv[1], "imax") == 0 && v > 0.0f) {
		if (v > MOTOR_PARAMS_I_MAX_LIMIT) {
			shell_warn(sh, "Limited to %.0f A", (double)MOTOR_PARAMS_I_MAX_LIMIT);
		}
		p.i_max_a = v;
	} else {
		shell_error(sh, "Use: motor param set pp|dir|offset(deg)|r(Ohm)|l(uH)|kt|imax(A) <value>");
		return -EINVAL;
	}

	motor_params_apply(&p);
	shell_print(sh, "Applied (not stored: 'motor param save')");
	return 0;
}

static int cmd_param_save(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	int ret = motor_params_save();

	if (ret < 0) {
		shell_error(sh, "Save failed: %d", ret);
	} else {
		shell_print(sh, "Motor parameters saved");
	}
	return ret;
}

/* ---------------------------------------------------------------------- */
/* Identification                                                         */
/* ---------------------------------------------------------------------- */

static int cmd_ident_run(const struct shell *sh, size_t argc, char **argv)
{
	float i = IDENT_I_DEFAULT;

	if (argc > 1 && parse_float(argv[1], &i)) {
		shell_error(sh, "Use: motor ident run [test current A]");
		return -EINVAL;
	}

	int ret = motor_ident_start(i);

	if (ret == -EBUSY) {
		shell_error(sh, "Identification already running");
	} else if (ret == -EINVAL) {
		shell_error(sh, "Test current 0 < I <= %.1f A", (double)IDENT_I_MAX);
	} else {
		shell_warn(sh, "Identification at %.2f A started: the rotor will turn, keep "
			       "clear. Progress in the log, result: 'motor ident show'",
			   (double)i);
	}
	return ret;
}

static int cmd_ident_show(const struct shell *sh, size_t argc, char **argv)
{
	const struct motor_ident_result *r = motor_ident_result();

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	if (motor_ident_running()) {
		shell_print(sh, "Running ...");
		return 0;
	}
	if (!r->done) {
		shell_print(sh, "No result yet: 'motor ident run'");
		return 0;
	}
	shell_print(sh, "Result      : %s%s%s", r->ok ? "OK" : "FAILED", r->ok ? "" : ": ",
		    r->ok ? "" : r->error);
	shell_print(sh, "Test current: %.2f A", (double)r->i_test);
	shell_print(sh, "R phase     : %.4f Ohm (i_b/i_a %.2f, i_c/i_a %.2f, ideal -0.5)",
		    (double)r->r_ohm, (double)r->ib_ratio, (double)r->ic_ratio);
	shell_print(sh, "L phase     : %.1f uH (tau %.1f us)", (double)(r->l_h * 1e6f),
		    (double)(r->tau_s * 1e6f));
	shell_print(sh, "Pole pairs  : %u (ratio %.3f)", r->pole_pairs, (double)r->pole_pair_ratio);
	shell_print(sh, "Direction   : %+d", r->direction);
	shell_print(sh, "Enc. offset : %.2f deg el. (hysteresis %d counts)",
		    (double)(r->offset_rad * RAD2DEG), r->hysteresis_counts);
	shell_print(sh, "Dead time   : %.3f V per phase (V0 %.3f V)", (double)r->v_dt,
		    (double)(r->v_dt * 4.0f / 3.0f));
	return 0;
}

static int cmd_ident_apply(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	if (motor_ident_apply() < 0) {
		shell_error(sh, "No successful identification result");
		return -ENODATA;
	}
	shell_print(sh, "Applied. Store with 'motor param save'");
	return 0;
}

static int cmd_ident_sweep(const struct shell *sh, size_t argc, char **argv)
{
	float i = MOTOR_SWEEP_I_DEFAULT;

	if (argc > 1 && parse_float(argv[1], &i)) {
		shell_error(sh, "Use: motor ident sweep [current A]");
		return -EINVAL;
	}

	int ret = motor_ident_sweep_start(i);

	if (ret == -EBUSY) {
		shell_error(sh, "Identification or sweep already running");
	} else if (ret == -EINVAL) {
		shell_error(sh, "Current 0 < I <= %.1f A", (double)IDENT_I_MAX);
	} else if (ret == -ENODATA) {
		shell_error(sh, "Needs pole pairs, encoder and R: 'motor ident run' + 'apply'");
	} else {
		shell_warn(sh, "Sweep at %.2f A started: one turn forward and back, about "
			       "1 min, keep clear. Result: 'motor ident sweepshow'",
			   (double)i);
	}
	return ret;
}

static int cmd_ident_sweepshow(const struct shell *sh, size_t argc, char **argv)
{
	const struct motor_sweep_result *r = motor_ident_sweep_result();

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	if (motor_ident_running()) {
		shell_print(sh, "Running (%u/%u forward, %u/%u back)", r->n_fwd,
			    MOTOR_SWEEP_POINTS, r->n_back, MOTOR_SWEEP_POINTS);
		return 0;
	}
	if (!r->done) {
		shell_print(sh, "No sweep yet: 'motor ident sweep'");
		return 0;
	}
	if (!r->ok) {
		shell_error(sh, "Sweep failed: %s (after %u forward, %u back points)", r->error,
			    r->n_fwd, r->n_back);
		return -EIO;
	}

	shell_print(sh, "Current       : %.2f A, %u pole pairs, direction %+d", (double)r->i_test,
		    r->pole_pairs, r->direction);
	shell_print(sh, "Offset error  : %+.1f deg el. (commanded - measured, mean over the turn)",
		    (double)(r->offset_err * RAD2DEG));
	shell_print(sh, "Friction lag  : %.1f deg el. (half forward/back difference)",
		    (double)(r->friction * RAD2DEG));
	shell_print(sh, "Nonlinearity  : %.1f deg el. p-p, %.1f rms, once per turn %.1f at %.0f deg mech.",
		    (double)(r->nl_pp * RAD2DEG), (double)(r->nl_rms * RAD2DEG),
		    (double)(r->nl_h1_amp * RAD2DEG), (double)(r->nl_h1_phase_rad * RAD2DEG));
	shell_print(sh, "Offset        : %.2f -> %.2f deg el. ('motor ident sweepapply')",
		    (double)(r->offset_rad * RAD2DEG), (double)(r->offset_new_rad * RAD2DEG));
	shell_print(sh, "");
	shell_print(sh, "  k,  abi_deg,  lin_deg,  lut_deg,  e_fwd,  e_back,   mean,   half");
	for (int k = 0; k < MOTOR_SWEEP_POINTS; k++) {
		struct motor_sweep_point pt;

		if (motor_ident_sweep_point(k, &pt) < 0) {
			break;
		}
		float lut = pt.lin_deg - pt.abi_deg;

		if (lut > 180.0f) {
			lut -= 360.0f;
		} else if (lut < -180.0f) {
			lut += 360.0f;
		}
		shell_print(sh, "%3d, %8.3f, %8.3f, %8.3f, %6.1f, %7.1f, %6.1f, %6.1f", k,
			    (double)pt.abi_deg, (double)pt.lin_deg, (double)lut, (double)pt.e_fwd,
			    (double)pt.e_back, (double)pt.mean, (double)pt.half);
	}
	return 0;
}

static int cmd_ident_sweepapply(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	int ret = motor_ident_sweep_apply();

	if (ret == -ENODATA) {
		shell_error(sh, "No successful sweep");
	} else if (ret == -ESTALE) {
		shell_error(sh, "Encoder parameters changed since the sweep (already applied?): "
				"run the sweep again");
	} else {
		shell_print(sh, "Offset %.2f deg el. applied. Store with 'motor param save'",
			    (double)(motor_ident_sweep_result()->offset_new_rad * RAD2DEG));
	}
	return ret;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_offsets,
	SHELL_CMD(cal, NULL, "Recalibrate (bridge off)", cmd_offsets_cal),
	SHELL_CMD_ARG(track, NULL, "Real-time tracking: track on|off", cmd_offsets_track, 2, 0),
	SHELL_SUBCMD_SET_END
);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_param,
	SHELL_CMD(show, NULL, "Show motor parameters", cmd_param_show),
	SHELL_CMD_ARG(set, NULL, "Set: pp|dir|offset|r|l|kt|imax <value>", cmd_param_set, 3, 0),
	SHELL_CMD(save, NULL, "Store in flash", cmd_param_save),
	SHELL_SUBCMD_SET_END
);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_ident,
	SHELL_CMD_ARG(run, NULL, "Measure R, L, pole pairs, encoder: run [A]", cmd_ident_run, 1, 1),
	SHELL_CMD(show, NULL, "Show the last result", cmd_ident_show),
	SHELL_CMD(apply, NULL, "Use the result (then 'motor param save')", cmd_ident_apply),
	SHELL_CMD_ARG(sweep, NULL, "Encoder check over one turn: sweep [A]", cmd_ident_sweep, 1, 1),
	SHELL_CMD(sweepshow, NULL, "Show the sweep result and table", cmd_ident_sweepshow),
	SHELL_CMD(sweepapply, NULL, "Use the sweep offset (then 'motor param save')",
		  cmd_ident_sweepapply),
	SHELL_SUBCMD_SET_END
);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_adc,
	SHELL_CMD(reset, NULL, "Reset the statistics", cmd_adc_reset),
	SHELL_SUBCMD_SET_END
);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_motor,
	SHELL_CMD(status, NULL, "State, currents, offsets, encoder", cmd_status),
	SHELL_CMD(fault, NULL, "Latched faults and DRV8334 status registers", cmd_fault),
	SHELL_CMD(clear, NULL, "Clear faults (cause must be gone)", cmd_clear),
	SHELL_CMD(stop, NULL, "Bridge off", cmd_stop),
	SHELL_CMD_ARG(vector, NULL, "Voltage vector: vector <V> <deg> [Hz]", cmd_vector, 3, 1),
	SHELL_CMD_ARG(ivector, NULL, "Current vector: ivector <A> <deg> [Hz] (needs R)",
		      cmd_ivector, 3, 1),
	SHELL_CMD_ARG(torque, NULL, "Closed current loop (FOC): torque <Iq A> [Id A]",
		      cmd_torque, 2, 1),
	SHELL_CMD_ARG(speedlimit, NULL, "Speed limit of the torque mode: speedlimit [rpm]",
		      cmd_speedlimit, 1, 1),
	SHELL_CMD_ARG(dtcomp, NULL, "Dead-time compensation: dtcomp [V]", cmd_dtcomp, 1, 1),
	SHELL_CMD_ARG(timeout, NULL, "Setpoint timeout: timeout <ms> (0 = off)", cmd_timeout, 2, 0),
	SHELL_CMD(adc, &sub_adc, "Current sampling statistics and ISR run time", cmd_adc),
	SHELL_CMD(offsets, &sub_offsets, "Current offsets: cal | track on|off", NULL),
	SHELL_CMD(param, &sub_param, "Motor parameters", NULL),
	SHELL_CMD(ident, &sub_ident, "Parameter identification", NULL),
	SHELL_CMD(wdtest, NULL, "Watchdog test: stops the control loop, MCU resets", cmd_wdtest),
	SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(motor, &sub_motor, "Motor drive: safety, sensing, parameters", NULL);
