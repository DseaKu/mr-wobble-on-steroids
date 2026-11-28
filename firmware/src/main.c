/*
 * mr-wobble: fixed-rate control loop skeleton (Zephyr, C).
 *
 * The loop runs at 200 Hz with an absolute deadline (next = next + 5 ms).
 * At startup it measures the gyro bias (body must be still).
 * Each tick: read the IMU, run the complementary filter, estimate the wheel
 * speed (observer, no encoder), run the controller (PID or network, see
 * Kconfig), set the motor, advance the observer with the applied command.
 * It measures the period, the wake-up delay and the control step time,
 * counts overruns, and prints a summary once each second.
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "board_io.h"
#include "comp_filter.h"
#include "mlp_int8.h"
#include "nn_model.h"
#include "pid.h"
#include "wheel_observer.h"

#define PERIOD_US        5000U
#define REPORT_PERIOD_MS 1000
#define DT_S             (PERIOD_US * 1e-6f)

struct loop_stats {
	uint32_t ticks;
	uint32_t overruns;
	uint32_t period_min_us;
	uint32_t period_max_us;
	uint32_t late_max_us;
	uint32_t step_max_us;
};

struct control_state {
	struct comp_filter filter;
	struct pid pid;
	struct wheel_observer observer;
	float gyro_bias;
	float theta;
	float gyro;
	float wheel_speed;
	float u;      /* controller output */
	bool armed;   /* motor allowed */
	uint32_t upright_ticks;
	uint32_t imu_errors;
};

#define DEG_TO_RAD   0.017453293f
#define FALL_ANGLE   (CONFIG_WOBBLE_FALL_ANGLE_MDEG * 1e-3f * DEG_TO_RAD)
#define ARM_ANGLE    (CONFIG_WOBBLE_ARM_ANGLE_MDEG * 1e-3f * DEG_TO_RAD)
#define ARM_TICKS    (1000000U / PERIOD_US) /* 1 s upright before the motor starts */
#define U_MAX        (CONFIG_WOBBLE_MOTOR_MAX_PERMILLE / 1000.0f)

/*
 * Printing over the console takes milliseconds. A separate low-priority
 * thread prints, so the control loop never waits for the console.
 */
struct report {
	struct loop_stats stats;
	float theta, gyro, wheel_speed, u;
	bool armed;
	uint32_t imu_errors;
	float acc[3], gyr[3];
};

K_MSGQ_DEFINE(report_q, sizeof(struct report), 2, 4);

static void report_thread(void *a, void *b, void *c)
{
	struct report r;

	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	while (1) {
		k_msgq_get(&report_q, &r, K_FOREVER);
		printk("ticks=%u period_min=%uus period_max=%uus late_max=%uus step_max=%uus "
		       "overruns=%u theta=%.2fdeg gyro=%.2f wheel=%.1f u=%.3f %s imu_err=%u\n",
		       r.stats.ticks, r.stats.period_min_us, r.stats.period_max_us,
		       r.stats.late_max_us, r.stats.step_max_us, r.stats.overruns,
		       (double)(r.theta / DEG_TO_RAD), (double)r.gyro, (double)r.wheel_speed,
		       (double)r.u, r.armed ? "ARMED" : "safe", r.imu_errors);
		printk("  raw acc=%.2f %.2f %.2f m/s2 gyro=%.3f %.3f %.3f rad/s\n",
		       (double)r.acc[0], (double)r.acc[1], (double)r.acc[2], (double)r.gyr[0],
		       (double)r.gyr[1], (double)r.gyr[2]);
	}
}

K_THREAD_DEFINE(report_tid, 2048, report_thread, NULL, NULL, NULL,
		K_LOWEST_APPLICATION_THREAD_PRIO, 0, 0);

static void stats_reset(struct loop_stats *s)
{
	s->ticks = 0;
	s->overruns = 0;
	s->period_min_us = UINT32_MAX;
	s->period_max_us = 0;
	s->late_max_us = 0;
	s->step_max_us = 0;
}

static void control_init(struct control_state *c)
{
	comp_filter_init(&c->filter, CONFIG_WOBBLE_FILTER_ALPHA_PERMILLE / 1000.0f);
	pid_init(&c->pid, &nn_teacher_gains);
	wheel_observer_init(&c->observer, &nn_observer_params);
	c->gyro_bias = 0.0f;
	c->u = 0.0f;
	c->armed = false;
	c->upright_ticks = 0;
	c->imu_errors = 0;
}

/*
 * Safety: the motor stops when the body falls past FALL_ANGLE. It starts
 * again only after the body is held within ARM_ANGLE for ARM_TICKS.
 */
static void update_arming(struct control_state *c)
{
	float a = fabsf(c->theta);

	if (a > FALL_ANGLE) {
		c->armed = false;
	}
	c->upright_ticks = (a < ARM_ANGLE) ? c->upright_ticks + 1 : 0;
	if (!c->armed && c->upright_ticks >= ARM_TICKS) {
		c->armed = true;
		pid_reset(&c->pid);
	}
}

static void control_step(struct control_state *c)
{
	struct imu_sample s;

	if (imu_read(&s) != 0) {
		c->imu_errors++;
		c->armed = false;
		c->upright_ticks = 0;
		motor_set(0.0f);
		return;
	}
	c->gyro = s.gyro - c->gyro_bias;
	c->theta = comp_filter_update(&c->filter, s.acc_y, s.acc_z, c->gyro, DT_S);
	c->wheel_speed = wheel_observer_speed(&c->observer, c->gyro);

#if defined(CONFIG_WOBBLE_CONTROLLER_PID)
	c->u = pid_update(&c->pid, c->theta, c->gyro, c->wheel_speed, DT_S);
#else
	c->u = mlp_control(&nn_model, c->theta, c->gyro, c->wheel_speed);
#endif
	update_arming(c);
	bool motor_on = c->armed && IS_ENABLED(CONFIG_WOBBLE_MOTOR_ENABLE);
	float u_applied = motor_on ? CLAMP(c->u, -U_MAX, U_MAX) : 0.0f;

	motor_set(u_applied);
	wheel_observer_update(&c->observer, u_applied, motor_on, c->gyro, DT_S);
}

/*
 * Average the gyro while the body is still. Repeat until the spread is
 * small, so a moving body does not give a wrong bias.
 */
static void calibrate_gyro(struct control_state *c)
{
	const int n = CONFIG_WOBBLE_GYRO_CAL_MS / 5;

	for (int attempt = 1; attempt <= 10; attempt++) {
		float sum = 0.0f, lo = 1e9f, hi = -1e9f;
		int got = 0;

		for (int i = 0; i < n; i++) {
			struct imu_sample s;

			k_msleep(5);
			if (imu_read(&s) != 0) {
				continue;
			}
			sum += s.gyro;
			lo = fminf(lo, s.gyro);
			hi = fmaxf(hi, s.gyro);
			got++;
		}
		if (got < n / 2) {
			printk("gyro cal: IMU errors, bias stays 0\n");
			return;
		}
		if (hi - lo < 0.05f) {
			c->gyro_bias = sum / (float)got;
			printk("gyro cal: bias %.4f rad/s (spread %.4f)\n", (double)c->gyro_bias,
			       (double)(hi - lo));
			return;
		}
		printk("gyro cal: body moves (spread %.3f rad/s), attempt %d\n", (double)(hi - lo),
		       attempt);
	}
	printk("gyro cal: no still period found, bias stays 0\n");
}

int main(void)
{
	const k_ticks_t period_ticks = k_us_to_ticks_ceil64(PERIOD_US);
	struct loop_stats stats;
	static struct control_state ctrl;

	stats_reset(&stats);
	control_init(&ctrl);
	if (board_io_init() != 0) {
		printk("mr-wobble: IMU missing, the motor stays off\n");
	} else {
		calibrate_gyro(&ctrl);
	}
	printk("mr-wobble: control loop at %u us, controller %s, motor %s (limit %d/1000)\n",
	       PERIOD_US, IS_ENABLED(CONFIG_WOBBLE_CONTROLLER_PID) ? "PID" : "NN",
	       IS_ENABLED(CONFIG_WOBBLE_MOTOR_ENABLE) ? "enabled" : "disabled",
	       CONFIG_WOBBLE_MOTOR_MAX_PERMILLE);

	k_ticks_t deadline = k_uptime_ticks();
	int64_t next_report_ms = k_uptime_get() + REPORT_PERIOD_MS;
	uint32_t last_cyc = k_cycle_get_32();

	while (1) {
		/* Wait until the absolute deadline. */
		deadline += period_ticks;
		k_sleep(K_TIMEOUT_ABS_TICKS(deadline));

		/* Measure the period and the wake-up delay. */
		uint32_t now_cyc = k_cycle_get_32();
		k_ticks_t now_ticks = k_uptime_ticks();

		uint32_t period_us = k_cyc_to_us_floor32(now_cyc - last_cyc);
		last_cyc = now_cyc;

		k_ticks_t late_ticks = now_ticks - deadline;
		uint32_t late_us = late_ticks > 0 ? k_ticks_to_us_floor32(late_ticks) : 0;

		stats.ticks++;
		stats.period_min_us = MIN(stats.period_min_us, period_us);
		stats.period_max_us = MAX(stats.period_max_us, period_us);
		stats.late_max_us = MAX(stats.late_max_us, late_us);

		/* Overrun: we woke up one full period late. Skip the lost ticks. */
		if (late_ticks >= period_ticks) {
			stats.overruns++;
			deadline = now_ticks;
		}

		uint32_t step_start = k_cycle_get_32();

		control_step(&ctrl);
		stats.step_max_us = MAX(stats.step_max_us,
					k_cyc_to_us_ceil32(k_cycle_get_32() - step_start));

		/* Hand a summary to the report thread once each second. */
		if (k_uptime_get() >= next_report_ms) {
			struct report r = {.stats = stats,
					   .theta = ctrl.theta,
					   .gyro = ctrl.gyro,
					   .wheel_speed = ctrl.wheel_speed,
					   .u = ctrl.u,
					   .armed = ctrl.armed,
					   .imu_errors = ctrl.imu_errors};

			imu_last_raw(r.acc, r.gyr);
			k_msgq_put(&report_q, &r, K_NO_WAIT); /* drop if the printer is behind */
			stats_reset(&stats);
			next_report_ms += REPORT_PERIOD_MS;
		}
	}

	return 0;
}
