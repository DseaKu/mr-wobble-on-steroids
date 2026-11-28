#include "wheel_observer.h"

void wheel_observer_init(struct wheel_observer *o, const struct wheel_observer_params *p)
{
	o->p = *p;
	o->w_abs = 0.0f;
}

void wheel_observer_reset(struct wheel_observer *o, float gyro)
{
	o->w_abs = gyro;
}

float wheel_observer_speed(const struct wheel_observer *o, float gyro)
{
	return o->w_abs - gyro;
}

float wheel_observer_update(struct wheel_observer *o, float u, bool motor_on, float gyro, float dt)
{
	const struct wheel_observer_params *p = &o->p;
	float w_rel = o->w_abs - gyro;
	float tau = motor_on ? p->tau_stall * (u - w_rel / p->w_noload) : 0.0f;

	o->w_abs += dt * (tau - p->b_w * w_rel) / p->I_w;
	return o->w_abs - gyro;
}

void wheel_observer_hall(struct wheel_observer *o, float speed_abs, float gyro)
{
	float w_rel = o->w_abs - gyro;
	float meas = (w_rel >= 0.0f) ? speed_abs : -speed_abs;

	o->w_abs += o->p.hall_gain * (meas - w_rel);
}
