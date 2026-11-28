/*
 * Unit tests for the control logic: complementary filter, PID, int8 MLP.
 * Run on the PC: west twister -T firmware/tests -p native_sim/native/64
 */

#include <math.h>
#include <zephyr/ztest.h>

#include "comp_filter.h"
#include "mlp_int8.h"
#include "nn_model.h"
#include "nn_vectors.h"
#include "pid.h"

#define DT 0.005f

/* ---------- complementary filter ---------- */

ZTEST(comp_filter, test_first_sample_uses_accelerometer)
{
	struct comp_filter f;

	comp_filter_init(&f, 0.98f);
	float a = comp_filter_update(&f, sinf(0.2f), cosf(0.2f), 5.0f, DT);

	zassert_within(a, 0.2f, 1e-5f);
}

ZTEST(comp_filter, test_converges_to_accelerometer)
{
	struct comp_filter f;

	comp_filter_init(&f, 0.98f);
	comp_filter_update(&f, 0.0f, 1.0f, 0.0f, DT);
	for (int i = 0; i < 2000; i++) {
		comp_filter_update(&f, sinf(0.1f), cosf(0.1f), 0.0f, DT);
	}
	zassert_within(f.angle, 0.1f, 1e-4f);
}

ZTEST(comp_filter, test_follows_gyro_short_term)
{
	struct comp_filter f;

	comp_filter_init(&f, 0.98f);
	comp_filter_update(&f, 0.0f, 1.0f, 0.0f, DT);
	/* 1 rad/s for 10 ms, accelerometer still says 0: mostly the gyro counts. */
	comp_filter_update(&f, 0.0f, 1.0f, 1.0f, DT);
	comp_filter_update(&f, 0.0f, 1.0f, 1.0f, DT);
	zassert_within(f.angle, 0.0099f, 2e-4f);
}

ZTEST(comp_filter, test_constant_gyro_bias_gives_bounded_error)
{
	struct comp_filter f;

	comp_filter_init(&f, 0.98f);
	comp_filter_update(&f, 0.0f, 1.0f, 0.0f, DT);
	for (int i = 0; i < 4000; i++) {
		comp_filter_update(&f, 0.0f, 1.0f, 0.02f, DT);
	}
	/* Steady-state error = bias * dt * alpha / (1 - alpha) = 0.0049 rad. */
	zassert_within(f.angle, 0.0049f, 2e-4f);
}

ZTEST_SUITE(comp_filter, NULL, NULL, NULL, NULL, NULL);

/* ---------- PID ---------- */

static const struct pid_gains test_gains = {
	.kp = 10.0f, .ki = 2.0f, .kd = 1.0f, .kw = 0.01f, .i_limit = 0.3f,
};

ZTEST(pid, test_zero_input_gives_zero_output)
{
	struct pid c;

	pid_init(&c, &test_gains);
	zassert_within(pid_update(&c, 0.0f, 0.0f, 0.0f, DT), 0.0f, 1e-7f);
}

ZTEST(pid, test_terms)
{
	struct pid c;

	pid_init(&c, &test_gains);
	/* kp*0.01 + ki*0.01*dt + kd*0.1 + kw*5 = 0.1 + 0.0001 + 0.1 + 0.05 */
	float u = pid_update(&c, 0.01f, 0.1f, 5.0f, DT);

	zassert_within(u, 0.2501f, 1e-5f);
}

ZTEST(pid, test_output_is_clamped)
{
	struct pid c;

	pid_init(&c, &test_gains);
	zassert_equal(pid_update(&c, 1.0f, 0.0f, 0.0f, DT), 1.0f);
	zassert_equal(pid_update(&c, -1.0f, 0.0f, 0.0f, DT), -1.0f);
}

ZTEST(pid, test_anti_windup)
{
	struct pid c;

	pid_init(&c, &test_gains);
	for (int i = 0; i < 1000; i++) {
		pid_update(&c, 0.5f, 0.0f, 0.0f, DT); /* saturated: no integration */
	}
	zassert_within(c.integral, 0.0f, 1e-7f);
}

ZTEST(pid, test_integral_limit)
{
	struct pid c;
	struct pid_gains g = test_gains;

	g.kp = 0.0f;
	g.kd = 0.0f;
	g.kw = 0.0f;
	pid_init(&c, &g);
	float u = 0.0f;

	for (int i = 0; i < 10000; i++) {
		u = pid_update(&c, 0.1f, 0.0f, 0.0f, DT);
	}
	zassert_within(u, g.i_limit, 1e-5f);
}

ZTEST_SUITE(pid, NULL, NULL, NULL, NULL, NULL);

/* ---------- int8 MLP ---------- */

ZTEST(mlp, test_matches_python_vectors)
{
	for (int k = 0; k < NN_VECTOR_COUNT; k++) {
		int8_t out = mlp_forward_q(&nn_model, nn_vec_in[k]);

		zassert_equal(out, nn_vec_out[k], "vector %d: C=%d Python=%d", k, out,
			      nn_vec_out[k]);
	}
}

ZTEST(mlp, test_output_range)
{
	zassert_true(fabsf(mlp_control(&nn_model, 10.0f, 100.0f, 1000.0f)) <= 1.0f);
	zassert_true(fabsf(mlp_control(&nn_model, -10.0f, -100.0f, -1000.0f)) <= 1.0f);
}

ZTEST(mlp, test_close_to_teacher)
{
	/* The network copies the PID. Check a few small states. */
	struct pid c;
	const float states[][3] = {
		{0.0f, 0.0f, 0.0f}, {0.02f, 0.0f, 0.0f}, {-0.02f, 0.1f, 5.0f},
		{0.05f, -0.2f, -10.0f}, {0.0f, 0.3f, 0.0f},
	};

	pid_init(&c, &nn_teacher_gains);
	for (size_t i = 0; i < ARRAY_SIZE(states); i++) {
		pid_reset(&c);
		float u_pid = pid_update(&c, states[i][0], states[i][1], states[i][2], DT);
		float u_nn = mlp_control(&nn_model, states[i][0], states[i][1], states[i][2]);

		zassert_within(u_nn, u_pid, 0.08f, "state %zu: nn=%f pid=%f", i, (double)u_nn,
			       (double)u_pid);
	}
}

ZTEST(mlp, test_weight_count)
{
	int n = 0;

	for (int l = 0; l < nn_model.n_layers; l++) {
		n += nn_model.layers[l].n_in * nn_model.layers[l].n_out + nn_model.layers[l].n_out;
		zassert_true(nn_model.layers[l].n_out <= MLP_MAX_WIDTH);
	}
	zassert_true(n >= 100 && n <= 1000, "weights: %d", n);
}

ZTEST_SUITE(mlp, NULL, NULL, NULL, NULL, NULL);
