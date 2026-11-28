/*
 * Hardware interface for the control loop.
 *
 * io_stub.c is a placeholder until the IMU, the encoder and the motor driver
 * are connected. Replace it with real drivers (MPU-6050 over I2C, encoder
 * with PCNT, motor with LEDC PWM) when the pin numbers are known.
 */
#ifndef BOARD_IO_H
#define BOARD_IO_H

struct imu_sample {
	float acc_y; /* [g] */
	float acc_z; /* [g] */
	float gyro;  /* about the balance axis [rad/s] */
};

int board_io_init(void);

/* Last raw IMU values: acc [m/s^2] X, Y, Z and gyro [rad/s] X, Y, Z. For setup. */
void imu_last_raw(float acc[3], float gyro[3]);
int imu_read(struct imu_sample *s);
float encoder_wheel_speed(void); /* wheel speed relative to the body [rad/s] */
void motor_set(float u);         /* normalized voltage in [-1, 1] */

#endif /* BOARD_IO_H */
