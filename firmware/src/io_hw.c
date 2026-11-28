/*
 * Hardware IO: MPU-6050 (I2C), wheel encoder (PCNT), motor (TB6612FNG with
 * LEDC PWM). Pins are in boards/esp32s3_devkitc_procpu.overlay.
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
#define TWO_PI    6.2831853f

static const struct device *const imu = DEVICE_DT_GET(DT_ALIAS(imu0));
static const struct device *const imu_bus = DEVICE_DT_GET(DT_BUS(DT_ALIAS(imu0)));
static const struct device *const qdec = DEVICE_DT_GET(DT_ALIAS(qdec0));
static const struct pwm_dt_spec motor_pwm = PWM_DT_SPEC_GET_BY_NAME(USER_NODE, motor);
static const struct gpio_dt_spec motor_in1 = GPIO_DT_SPEC_GET(USER_NODE, motor_in1_gpios);
static const struct gpio_dt_spec motor_in2 = GPIO_DT_SPEC_GET(USER_NODE, motor_in2_gpios);
static const struct gpio_dt_spec motor_stby = GPIO_DT_SPEC_GET(USER_NODE, motor_stby_gpios);

static bool imu_ok;
static bool qdec_ok;
static bool motor_ok;

static int32_t enc_last;
static int64_t enc_last_cyc;
static float wheel_speed;
static float raw_acc[3];
static float raw_gyr[3];

void imu_last_raw(float acc[3], float gyro[3])
{
	for (int i = 0; i < 3; i++) {
		acc[i] = raw_acc[i];
		gyro[i] = raw_gyr[i];
	}
}

static int motor_init(void)
{
	if (!pwm_is_ready_dt(&motor_pwm) || !gpio_is_ready_dt(&motor_in1) ||
	    !gpio_is_ready_dt(&motor_in2) || !gpio_is_ready_dt(&motor_stby)) {
		return -ENODEV;
	}
	int ret = gpio_pin_configure_dt(&motor_stby, GPIO_OUTPUT_INACTIVE);

	ret = ret ?: gpio_pin_configure_dt(&motor_in1, GPIO_OUTPUT_INACTIVE);
	ret = ret ?: gpio_pin_configure_dt(&motor_in2, GPIO_OUTPUT_INACTIVE);
	ret = ret ?: pwm_set_pulse_dt(&motor_pwm, 0);
	return ret;
}

static int encoder_read(int32_t *count)
{
	struct sensor_value v;
	int ret = sensor_sample_fetch_chan(qdec, SENSOR_CHAN_ENCODER_COUNT);

	ret = ret ?: sensor_channel_get(qdec, SENSOR_CHAN_ENCODER_COUNT, &v);
	if (ret == 0) {
		*count = IS_ENABLED(CONFIG_WOBBLE_ENCODER_INVERT) ? -v.val1 : v.val1;
	}
	return ret;
}

/*
 * Diagnostic: ask both possible MPU-6050 addresses for WHO_AM_I (reg 0x75).
 * A full bus scan with empty reads blocks in the ESP32 I2C driver.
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

int board_io_init(void)
{
	imu_ok = device_is_ready(imu);
	qdec_ok = device_is_ready(qdec) && encoder_read(&enc_last) == 0;
	enc_last_cyc = k_cycle_get_64();
	motor_ok = motor_init() == 0;

	if (!imu_ok) {
		i2c_probe();
	}
	printk("board_io: imu %s, encoder %s, motor %s\n", imu_ok ? "ok" : "MISSING",
	       qdec_ok ? "ok" : "MISSING", motor_ok ? "ok" : "MISSING");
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
	/* Units: acc [m/s^2] (only the ratio matters), gyro [rad/s]. */
	s->acc_y = (float)sensor_value_to_double(&acc[CONFIG_WOBBLE_IMU_ANGLE_AXIS]);
	s->acc_z = (float)sensor_value_to_double(&acc[CONFIG_WOBBLE_IMU_UP_AXIS]);
	s->gyro = (float)sensor_value_to_double(&gyr[CONFIG_WOBBLE_IMU_GYRO_AXIS]);
	if (IS_ENABLED(CONFIG_WOBBLE_IMU_GYRO_INVERT)) {
		s->gyro = -s->gyro;
	}
	return 0;
}

float encoder_wheel_speed(void)
{
	int32_t count;

	if (!qdec_ok || encoder_read(&count) != 0) {
		return 0.0f;
	}
	int64_t now = k_cycle_get_64();
	float dt = (float)(now - enc_last_cyc) / (float)sys_clock_hw_cycles_per_sec();

	if (dt > 0.0f) {
		float raw = (float)(count - enc_last) * TWO_PI /
			    (CONFIG_WOBBLE_ENCODER_CPR * dt);

		/* Light low-pass: one count per tick is about 1 rad/s of noise. */
		wheel_speed += 0.5f * (raw - wheel_speed);
	}
	enc_last = count;
	enc_last_cyc = now;
	return wheel_speed;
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
		gpio_pin_set_dt(&motor_stby, 0);
		gpio_pin_set_dt(&motor_in1, 0);
		gpio_pin_set_dt(&motor_in2, 0);
		pwm_set_pulse_dt(&motor_pwm, 0);
		return;
	}
	float mag = fminf(fabsf(u), 1.0f);

	gpio_pin_set_dt(&motor_in1, u > 0.0f);
	gpio_pin_set_dt(&motor_in2, u < 0.0f);
	pwm_set_pulse_dt(&motor_pwm, (uint32_t)(mag * (float)motor_pwm.period));
	gpio_pin_set_dt(&motor_stby, 1);
}
