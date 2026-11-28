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

void imu_last_raw(float acc[3], float gyro[3])
{
	for (int i = 0; i < 3; i++) {
		acc[i] = (i == 2) ? 9.81f : 0.0f;
		gyro[i] = 0.0f;
	}
}
