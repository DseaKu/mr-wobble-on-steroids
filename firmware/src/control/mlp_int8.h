/*
 * int8 MLP inference. Bit-exact with sim/wobble/quant.py (QMlp.forward_q).
 *
 * Per layer: acc = b + sum(w * x) in int32,
 *            y = clamp((acc * mult + 2^(shift-1)) >> shift)
 * Hidden layers clamp to [0, 127] (ReLU), the output layer to [-127, 127].
 */
#ifndef MLP_INT8_H
#define MLP_INT8_H

#include <stdbool.h>
#include <stdint.h>

#define MLP_MAX_WIDTH 32
#define MLP_N_IN      3

struct mlp_layer {
	uint8_t n_in;
	uint8_t n_out;
	const int8_t *w;  /* row-major: w[out * n_in + in] */
	const int32_t *b;
	int32_t mult;
	uint8_t shift;
	bool relu;
};

struct mlp_model {
	uint8_t n_layers;
	const struct mlp_layer *layers;
	float in_scale[MLP_N_IN]; /* q_in = round(x_raw * in_scale) */
	float out_scale;          /* u = q_out * out_scale */
};

/* Integer inference. Returns the int8 output of the last layer (one output). */
int8_t mlp_forward_q(const struct mlp_model *m, const int8_t in[MLP_N_IN]);

/* Quantize the raw inputs (theta [rad], gyro [rad/s], wheel speed [rad/s]). */
void mlp_quantize_input(const struct mlp_model *m, const float x[MLP_N_IN], int8_t q[MLP_N_IN]);

/* Full step: quantize, infer, scale. Returns u in [-1, 1]. */
float mlp_control(const struct mlp_model *m, float theta, float gyro, float wheel_speed);

#endif /* MLP_INT8_H */
