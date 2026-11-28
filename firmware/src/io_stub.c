/* Placeholder hardware: the body stands still and upright, the motor does nothing. */

#include "board_io.h"

int board_io_init(void)
{
	return 0;
}

int imu_read(struct imu_sample *s)
{
	s->acc_y = 0.0f;
	s->acc_z = 1.0f;
	s->gyro = 0.0f;
	return 0;
}

float encoder_wheel_speed(void)
{
	return 0.0f;
}

void motor_set(float u)
{
	(void)u;
}
