/*
 * Wheel-speed observer without an encoder. Same as sim/wobble/observer.py.
 *
 *   I_w * d(w_abs)/dt = tau(u, w_rel) - b_w * w_rel,   w_rel = w_abs - gyro
 *   tau = tau_stall * (u - w_rel / w_noload)   (0 when the motor is off)
 *
 * w_abs is integrated from the applied u. w_rel follows from the gyro rate.
 */
#ifndef WHEEL_OBSERVER_H
#define WHEEL_OBSERVER_H

#include <stdbool.h>

struct wheel_observer_params {
	float tau_stall; /* [N m] at u = 1, all motors together */
	float w_noload;  /* [rad/s] at u = 1 */
	float I_w;       /* [kg m^2], all wheels together */
	float b_w;       /* [N m s] */
	float hall_gain; /* share of the error corrected per Hall update */
};

struct wheel_observer {
	struct wheel_observer_params p;
	float w_abs; /* [rad/s] */
};

void wheel_observer_init(struct wheel_observer *o, const struct wheel_observer_params *p);
void wheel_observer_reset(struct wheel_observer *o, float gyro);
float wheel_observer_speed(const struct wheel_observer *o, float gyro);

/* Advance by dt with the applied u. Returns the new w_rel estimate. */
float wheel_observer_update(struct wheel_observer *o, float u, bool motor_on, float gyro, float dt);

/* Correct with a measured |w_rel| (Hall sensor). The sign comes from the estimate. */
void wheel_observer_hall(struct wheel_observer *o, float speed_abs, float gyro);

#endif /* WHEEL_OBSERVER_H */
