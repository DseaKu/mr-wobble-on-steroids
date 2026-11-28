import numpy as np

from wobble.sensors import CompFilter, ImuModel


def test_filter_converges_without_noise():
    f = CompFilter()
    imu = ImuModel(gyro_noise=0.0, acc_angle_noise=0.0)
    for _ in range(2000):
        f.update(*imu.read(0.1, 0.0), 0.005)
    assert abs(f.angle - 0.1) < 1e-4


def test_bias_error_is_bounded():
    f = CompFilter(alpha=0.98)
    imu = ImuModel(gyro_noise=0.0, acc_angle_noise=0.0, gyro_bias=0.02)
    for _ in range(4000):
        f.update(*imu.read(0.0, 0.0), 0.005)
    assert abs(f.angle - 0.02 * 0.005 * 0.98 / 0.02) < 2e-4


def test_filter_reduces_accelerometer_noise():
    f = CompFilter()
    imu = ImuModel(gyro_noise=0.0, acc_angle_noise=0.05, rng=np.random.default_rng(1))
    est = [f.update(*imu.read(0.0, 0.0), 0.005) for _ in range(2000)]
    assert np.std(est[200:]) < 0.05 / 3
