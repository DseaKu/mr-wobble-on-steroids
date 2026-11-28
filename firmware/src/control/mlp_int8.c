#include <math.h>

#include "mlp_int8.h"

static int32_t clamp_i32(int64_t v, int32_t lo, int32_t hi)
{
	return v < lo ? lo : (v > hi ? hi : (int32_t)v);
}

int8_t mlp_forward_q(const struct mlp_model *m, const int8_t in[MLP_N_IN])
{
	int8_t buf_a[MLP_MAX_WIDTH];
	int8_t buf_b[MLP_MAX_WIDTH];
	const int8_t *x = in;
	int8_t *y = buf_a;

	for (uint8_t l = 0; l < m->n_layers; l++) {
		const struct mlp_layer *L = &m->layers[l];
		const int32_t lo = L->relu ? 0 : -127;

		for (uint8_t o = 0; o < L->n_out; o++) {
			const int8_t *w = &L->w[o * L->n_in];
			int32_t acc = L->b[o];

			for (uint8_t i = 0; i < L->n_in; i++) {
				acc += (int32_t)w[i] * (int32_t)x[i];
			}
			/* Arithmetic right shift of a signed value (GCC and Clang). */
			int64_t r = ((int64_t)acc * L->mult + ((int64_t)1 << (L->shift - 1))) >> L->shift;

			y[o] = (int8_t)clamp_i32(r, lo, 127);
		}
		x = y;
		y = (y == buf_a) ? buf_b : buf_a;
	}
	return x[0];
}

void mlp_quantize_input(const struct mlp_model *m, const float x[MLP_N_IN], int8_t q[MLP_N_IN])
{
	for (int i = 0; i < MLP_N_IN; i++) {
		/* roundf rounds halfway cases away from zero; NumPy rounds to even.
		 * The difference only matters for exact .5 values. */
		float v = roundf(x[i] * m->in_scale[i]);

		q[i] = (int8_t)(v > 127.0f ? 127 : (v < -127.0f ? -127 : (int)v));
	}
}

float mlp_control(const struct mlp_model *m, float theta, float gyro, float wheel_speed)
{
	const float x[MLP_N_IN] = {theta, gyro, wheel_speed};
	int8_t q[MLP_N_IN];

	mlp_quantize_input(m, x, q);
	float u = (float)mlp_forward_q(m, q) * m->out_scale;

	return u > 1.0f ? 1.0f : (u < -1.0f ? -1.0f : u);
}
