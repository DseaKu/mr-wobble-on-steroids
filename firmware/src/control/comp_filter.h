/* Complementary filter for the body angle. Same as sim/wobble/sensors.py. */
#ifndef COMP_FILTER_H
#define COMP_FILTER_H

#include <stdbool.h>

struct comp_filter {
	float alpha;  /* gyro weight, for example 0.98 */
	float angle;  /* [rad] */
	bool initialized;
};

void comp_filter_init(struct comp_filter *f, float alpha);

/*
 * acc_y, acc_z: accelerometer [g] (only the ratio is used).
 * gyro: angular speed about the balance axis [rad/s].
 * dt: time since the last update [s].
 * Returns the filtered angle [rad]. The first call uses only the accelerometer.
 */
float comp_filter_update(struct comp_filter *f, float acc_y, float acc_z, float gyro, float dt);

#endif /* COMP_FILTER_H */
