#include "pid.h"

static float clampf(float v, float lo, float hi)
{
	return v < lo ? lo : (v > hi ? hi : v);
}

void pid_init(struct pid *c, const struct pid_gains *g)
{
	c->g = *g;
	c->integral = 0.0f;
}

void pid_reset(struct pid *c)
{
	c->integral = 0.0f;
}

float pid_update(struct pid *c, float theta, float theta_dot, float wheel_speed, float dt)
{
	const struct pid_gains *g = &c->g;
	float u_pd = g->kp * theta + g->kd * theta_dot + g->kw * wheel_speed;
	float new_integral = c->integral + theta * dt;
	float i_term = g->ki * new_integral;

	if (g->ki != 0.0f) {
		i_term = clampf(i_term, -g->i_limit, g->i_limit);
		new_integral = i_term / g->ki;
	}

	float u = u_pd + i_term;

	if (u > -1.0f && u < 1.0f) {
		c->integral = new_integral;
	}
	return clampf(u, -1.0f, 1.0f);
}
