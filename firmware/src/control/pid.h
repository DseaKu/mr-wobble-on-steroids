/*
 * Balance controller: PID on the angle plus wheel-speed feedback.
 * Same as sim/wobble/pid.py.
 *
 *   u = kp*theta + ki*integral(theta) + kd*theta_dot + kw*wheel_speed
 *
 * The output is clamped to [-1, 1]. The integrator stops while the output
 * saturates (anti-windup). |ki * integral| is limited to i_limit.
 */
#ifndef PID_H
#define PID_H

struct pid_gains {
	float kp;
	float ki;
	float kd;
	float kw;
	float i_limit;
};

struct pid {
	struct pid_gains g;
	float integral;
};

void pid_init(struct pid *c, const struct pid_gains *g);
void pid_reset(struct pid *c);
float pid_update(struct pid *c, float theta, float theta_dot, float wheel_speed, float dt);

#endif /* PID_H */
