/*
 * Copyright (c) 2026 Paul Reisch
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

#include "motor_params.h"
#include "param_store.h"

LOG_MODULE_REGISTER(motor_params, LOG_LEVEL_INF);

#define MOTOR_PARAMS_MAGIC   0x5052544Du /* "MTRP" */
#define MOTOR_PARAMS_VERSION 1

static struct motor_params tables[2];
static atomic_t active_idx = ATOMIC_INIT(0);
static bool stored;

static void set_defaults(struct motor_params *p)
{
	memset(p, 0, sizeof(*p));
	p->enc_direction = 1;
	p->i_max_a = MOTOR_PARAMS_I_MAX_DEFAULT;
}

static void sanitize(struct motor_params *p)
{
	if (!(p->i_max_a > 0.0f) || p->i_max_a > MOTOR_PARAMS_I_MAX_LIMIT) {
		p->i_max_a = MOTOR_PARAMS_I_MAX_LIMIT;
	}
	if (p->enc_direction != -1) {
		p->enc_direction = 1;
	}
	if (p->pole_pairs == 0) {
		p->valid &= ~(MOTOR_PARAM_VALID_POLE_PAIRS | MOTOR_PARAM_VALID_ENCODER);
	}
}

int motor_params_init(void)
{
	struct motor_params loaded;
	int rc = param_store_read(PARAM_ID_MOTOR_PARAMS, MOTOR_PARAMS_MAGIC,
				  MOTOR_PARAMS_VERSION, &loaded, sizeof(loaded));

	if (rc == 0) {
		stored = true;
		LOG_INF("Motor parameters loaded (pole pairs %u, valid 0x%02x)",
			loaded.pole_pairs, loaded.valid);
	} else {
		set_defaults(&loaded);
		stored = false;
		LOG_WRN("No motor parameters in flash (%d): run 'motor ident'", rc);
	}

	motor_params_apply(&loaded);
	return 0;
}

const struct motor_params *motor_params_get(void)
{
	return &tables[atomic_get(&active_idx)];
}

void motor_params_apply(const struct motor_params *p)
{
	int next = !atomic_get(&active_idx);

	tables[next] = *p;
	sanitize(&tables[next]);
	atomic_set(&active_idx, next);
}

int motor_params_save(void)
{
	int rc = param_store_write(PARAM_ID_MOTOR_PARAMS, MOTOR_PARAMS_MAGIC,
				   MOTOR_PARAMS_VERSION, motor_params_get(),
				   sizeof(struct motor_params));

	if (rc == 0) {
		stored = true;
	}
	return rc;
}

bool motor_params_stored(void)
{
	return stored;
}
