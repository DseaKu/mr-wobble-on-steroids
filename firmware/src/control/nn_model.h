/* Trained network and the PID gains it copies. Data in nn_model.c (generated). */
#ifndef NN_MODEL_H
#define NN_MODEL_H

#include "mlp_int8.h"
#include "pid.h"

extern const struct mlp_model nn_model;
extern const struct pid_gains nn_teacher_gains;

#endif /* NN_MODEL_H */
