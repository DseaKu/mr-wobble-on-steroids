/*
 * Hardware interface for the control loop.
 *
 * io_hw.c:   MPU-6050 over I2C, two motors on a DRV8833 (inputs A and B tied
 *            together, so both motors get the same command).
 * io_stub.c: no hardware (CONFIG_WOBBLE_IO_STUB=y).
 *
 * There is no wheel encoder. The wheel speed comes from the observer in
 * control/wheel_observer.c.
 */
#ifndef BOARD_IO_H
#define BOARD_IO_H

#include <stdbool.h>

struct imu_sample {
	float acc_y; /* [m/s^2] along the axis that tilts with the body */
	float acc_z; /* [m/s^2] along the axis that points up when upright */
	float gyro;  /* about the balance axis [rad/s] */
};

int board_io_init(void);
int imu_read(struct imu_sample *s);

/* Normalized motor voltage in [-1, 1]. 0 puts the driver to sleep (coast). */
void motor_set(float u);

/* Last raw IMU values: acc [m/s^2] X, Y, Z and gyro [rad/s] X, Y, Z. For setup. */
void imu_last_raw(float acc[3], float gyro[3]);

#endif /* BOARD_IO_H */
