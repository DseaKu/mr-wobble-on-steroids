#include <math.h>

#include "mlp_int8.h"

static int16_t clamp_i16(int64_t v, int32_t lo, int32_t hi)
{
	return (int16_t)(v < lo ? lo : (v > hi ? hi : v));
}

int16_t mlp_forward_q(const struct mlp_model *m, const int16_t in[MLP_N_IN])
{
	int16_t buf_a[MLP_MAX_WIDTH];
	int16_t buf_b[MLP_MAX_WIDTH];
	const int16_t *x = in;
	int16_t *y = buf_a;

	for (uint8_t l = 0; l < m->n_layers; l++) {
		const struct mlp_layer *L = &m->layers[l];
		const int32_t lo = L->relu ? 0 : -MLP_AMAX;

		for (uint8_t o = 0; o < L->n_out; o++) {
			const int8_t *w = &L->w[o * L->n_in];
			int32_t acc = L->b[o];

			for (uint8_t i = 0; i < L->n_in; i++) {
				acc += (int32_t)w[i] * (int32_t)x[i];
			}
			const uint8_t sh = L->shift[o];
			/* Arithmetic right shift of a signed value (GCC and Clang). */
			int64_t r = ((int64_t)acc * L->mult[o] + ((int64_t)1 << (sh - 1))) >> sh;

			y[o] = clamp_i16(r, lo, MLP_AMAX);
		}
		x = y;
		y = (y == buf_a) ? buf_b : buf_a;
	}
	return x[0];
}

void mlp_quantize_input(const struct mlp_model *m, const float x[MLP_N_IN], int16_t q[MLP_N_IN])
{
	for (int i = 0; i < MLP_N_IN; i++) {
		/* roundf rounds halfway cases away from zero, like quant.py. */
		float v = roundf(x[i] * m->in_scale[i]);

		q[i] = (int16_t)(v > (float)MLP_AMAX ? MLP_AMAX
						    : (v < -(float)MLP_AMAX ? -MLP_AMAX : (int)v));
	}
}

float mlp_control(const struct mlp_model *m, float theta, float gyro, float wheel_speed)
{
	const float x[MLP_N_IN] = {theta, gyro, wheel_speed};
	int16_t q[MLP_N_IN];

	mlp_quantize_input(m, x, q);
	float u = (float)mlp_forward_q(m, q) * m->out_scale;

	return u > 1.0f ? 1.0f : (u < -1.0f ? -1.0f : u);
}
