/*
 * mr-wobble: fixed-rate control loop skeleton (Zephyr, C).
 *
 * The loop runs at 200 Hz with an absolute deadline (next = next + 5 ms).
 * Each tick: read the IMU, run the complementary filter, run the controller
 * (PID or int8 network, see Kconfig), set the motor.
 * It measures the period, the wake-up delay and the control step time,
 * counts overruns, and prints a summary once each second.
 */

#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "board_io.h"
#include "comp_filter.h"
#include "mlp_int8.h"
#include "nn_model.h"
#include "pid.h"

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
	float theta;
	float gyro;
	float wheel_speed;
	float u;
};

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
	c->u = 0.0f;
}

static void control_step(struct control_state *c)
{
	struct imu_sample s;

	if (imu_read(&s) != 0) {
		motor_set(0.0f);
		return;
	}
	c->theta = comp_filter_update(&c->filter, s.acc_y, s.acc_z, s.gyro, DT_S);
	c->gyro = s.gyro;
	c->wheel_speed = encoder_wheel_speed();

#if defined(CONFIG_WOBBLE_CONTROLLER_PID)
	c->u = pid_update(&c->pid, c->theta, c->gyro, c->wheel_speed, DT_S);
#else
	c->u = mlp_control(&nn_model, c->theta, c->gyro, c->wheel_speed);
#endif
	motor_set(c->u);
}

int main(void)
{
	const k_ticks_t period_ticks = k_us_to_ticks_ceil64(PERIOD_US);
	struct loop_stats stats;
	static struct control_state ctrl;

	stats_reset(&stats);
	control_init(&ctrl);
	if (board_io_init() != 0) {
		printk("mr-wobble: board_io_init failed\n");
		return 0;
	}
	printk("mr-wobble: control loop at %u us, controller %s\n", PERIOD_US,
	       IS_ENABLED(CONFIG_WOBBLE_CONTROLLER_PID) ? "PID" : "NN int8");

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

		/* Print a summary once each second. */
		if (k_uptime_get() >= next_report_ms) {
			printk("ticks=%u period_min=%uus period_max=%uus late_max=%uus "
			       "step_max=%uus overruns=%u theta=%.3f u=%.3f\n",
			       stats.ticks, stats.period_min_us, stats.period_max_us,
			       stats.late_max_us, stats.step_max_us, stats.overruns,
			       (double)ctrl.theta, (double)ctrl.u);
			stats_reset(&stats);
			next_report_ms += REPORT_PERIOD_MS;
		}
	}

	return 0;
}
