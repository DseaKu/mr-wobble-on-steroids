/*
 * Hardware IO: MPU-6050 (I2C) and two motors on a DRV8833 (LEDC PWM).
 * Pins are in boards/esp32s3_devkitc_procpu.overlay.
 *
 * DRV8833 drive mode "slow decay" (brake between PWM pulses), which gives an
 * almost linear relation between duty and average voltage:
 *   forward:  IN1 = 1,       IN2 = PWM with duty (1 - |u|)
 *   reverse:  IN1 = PWM with duty (1 - |u|),  IN2 = 1
 *   off:      nSLEEP = 0 (outputs open, the wheels coast)
 */

#include <math.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "board_io.h"

#define USER_NODE DT_PATH(zephyr_user)

static const struct device *const imu = DEVICE_DT_GET(DT_ALIAS(imu0));
static const struct device *const imu_bus = DEVICE_DT_GET(DT_BUS(DT_ALIAS(imu0)));
static const struct pwm_dt_spec motor_in1 = PWM_DT_SPEC_GET_BY_NAME(USER_NODE, in1);
static const struct pwm_dt_spec motor_in2 = PWM_DT_SPEC_GET_BY_NAME(USER_NODE, in2);
static const struct gpio_dt_spec motor_sleep = GPIO_DT_SPEC_GET(USER_NODE, motor_sleep_gpios);

static bool imu_ok;
static bool motor_ok;
static float raw_acc[3];
static float raw_gyr[3];

void imu_last_raw(float acc[3], float gyro[3])
{
	for (int i = 0; i < 3; i++) {
		acc[i] = raw_acc[i];
		gyro[i] = raw_gyr[i];
	}
}

/*
 * Diagnostic: ask both possible MPU-6050 addresses for WHO_AM_I (reg 0x75).
 * -5 (no answer) = no device; -116 (timeout) = wiring or ground problem.
 */
static void i2c_probe(void)
{
	if (!device_is_ready(imu_bus)) {
		printk("i2c probe: bus not ready\n");
		return;
	}
	for (uint16_t addr = 0x68; addr <= 0x69; addr++) {
		uint8_t who = 0;
		int ret = i2c_reg_read_byte(imu_bus, addr, 0x75, &who);

		if (ret == 0) {
			printk("i2c probe: 0x%02x answers, WHO_AM_I=0x%02x\n", addr, who);
		} else {
			printk("i2c probe: 0x%02x no answer (%d)\n", addr, ret);
		}
	}
}

static int motor_init(void)
{
	if (!pwm_is_ready_dt(&motor_in1) || !pwm_is_ready_dt(&motor_in2) ||
	    !gpio_is_ready_dt(&motor_sleep)) {
		return -ENODEV;
	}
	int ret = gpio_pin_configure_dt(&motor_sleep, GPIO_OUTPUT_INACTIVE);

	ret = ret ?: pwm_set_pulse_dt(&motor_in1, 0);
	ret = ret ?: pwm_set_pulse_dt(&motor_in2, 0);
	return ret;
}

int board_io_init(void)
{
	imu_ok = device_is_ready(imu);
	if (!imu_ok) {
		i2c_probe();
	}
	motor_ok = motor_init() == 0;

	printk("board_io: imu %s, motor driver %s\n", imu_ok ? "ok" : "MISSING",
	       motor_ok ? "ok" : "MISSING");
	return imu_ok ? 0 : -ENODEV;
}

int imu_read(struct imu_sample *s)
{
	struct sensor_value acc[3];
	struct sensor_value gyr[3];

	if (!imu_ok) {
		return -ENODEV;
	}
	int ret = sensor_sample_fetch(imu);

	ret = ret ?: sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, acc);
	ret = ret ?: sensor_channel_get(imu, SENSOR_CHAN_GYRO_XYZ, gyr);
	if (ret != 0) {
		return ret;
	}
	for (int i = 0; i < 3; i++) {
		raw_acc[i] = (float)sensor_value_to_double(&acc[i]);
		raw_gyr[i] = (float)sensor_value_to_double(&gyr[i]);
	}
	s->acc_y = raw_acc[CONFIG_WOBBLE_IMU_ANGLE_AXIS];
	s->acc_z = raw_acc[CONFIG_WOBBLE_IMU_UP_AXIS];
	s->gyro = raw_gyr[CONFIG_WOBBLE_IMU_GYRO_AXIS];
	if (IS_ENABLED(CONFIG_WOBBLE_IMU_ANGLE_INVERT)) {
		s->acc_y = -s->acc_y;
	}
	if (IS_ENABLED(CONFIG_WOBBLE_IMU_UP_INVERT)) {
		s->acc_z = -s->acc_z;
	}
	if (IS_ENABLED(CONFIG_WOBBLE_IMU_GYRO_INVERT)) {
		s->gyro = -s->gyro;
	}
	return 0;
}

void motor_set(float u)
{
	if (!motor_ok) {
		return;
	}
	if (IS_ENABLED(CONFIG_WOBBLE_MOTOR_INVERT)) {
		u = -u;
	}
	if (u == 0.0f || !IS_ENABLED(CONFIG_WOBBLE_MOTOR_ENABLE)) {
		gpio_pin_set_dt(&motor_sleep, 0);
		pwm_set_pulse_dt(&motor_in1, 0);
		pwm_set_pulse_dt(&motor_in2, 0);
		return;
	}
	const uint32_t period = motor_in1.period;
	uint32_t off = (uint32_t)((1.0f - fminf(fabsf(u), 1.0f)) * (float)period);

	if (u > 0.0f) {
		pwm_set_pulse_dt(&motor_in1, period);
		pwm_set_pulse_dt(&motor_in2, off);
	} else {
		pwm_set_pulse_dt(&motor_in1, off);
		pwm_set_pulse_dt(&motor_in2, period);
	}
	gpio_pin_set_dt(&motor_sleep, 1);
}
