#include <math.h>

#include "comp_filter.h"

void comp_filter_init(struct comp_filter *f, float alpha)
{
	f->alpha = alpha;
	f->angle = 0.0f;
	f->initialized = false;
}

float comp_filter_update(struct comp_filter *f, float acc_y, float acc_z, float gyro, float dt)
{
	float acc_angle = atan2f(acc_y, acc_z);

	if (!f->initialized) {
		f->angle = acc_angle;
		f->initialized = true;
	} else {
		f->angle = f->alpha * (f->angle + gyro * dt) + (1.0f - f->alpha) * acc_angle;
	}
	return f->angle;
}
