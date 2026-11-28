/*
 * MLP inference with int8 weights and int16 activations ("A16W8").
 * Bit-exact with sim/wobble/quant.py (QMlp.forward_q).
 *
 * Per output neuron r: acc = b[r] + sum(w[r][i] * x[i]) in int32,
 *                      y = clamp((acc * mult[r] + 2^(shift[r]-1)) >> shift[r])
 * Hidden layers clamp to [0, 32767] (ReLU), the output layer to [-32767, 32767].
 */
#ifndef MLP_INT8_H
#define MLP_INT8_H

#include <stdbool.h>
#include <stdint.h>

#define MLP_MAX_WIDTH 32
#define MLP_N_IN      3
#define MLP_AMAX      32767

struct mlp_layer {
	uint8_t n_in;
	uint8_t n_out;
	const int8_t *w;      /* row-major: w[out * n_in + in] */
	const int32_t *b;
	const int32_t *mult;  /* per output neuron */
	const uint8_t *shift; /* per output neuron */
	bool relu;
};

struct mlp_model {
	uint8_t n_layers;
	const struct mlp_layer *layers;
	float in_scale[MLP_N_IN]; /* q_in = round(x_raw * in_scale) */
	float out_scale;          /* u = q_out * out_scale */
};

/* Integer inference. Returns the int16 output of the last layer (one output). */
int16_t mlp_forward_q(const struct mlp_model *m, const int16_t in[MLP_N_IN]);

/* Quantize the raw inputs (theta [rad], gyro [rad/s], wheel speed [rad/s]). */
void mlp_quantize_input(const struct mlp_model *m, const float x[MLP_N_IN], int16_t q[MLP_N_IN]);

/* Full step: quantize, infer, scale. Returns u in [-1, 1]. */
float mlp_control(const struct mlp_model *m, float theta, float gyro, float wheel_speed);

#endif /* MLP_INT8_H */
