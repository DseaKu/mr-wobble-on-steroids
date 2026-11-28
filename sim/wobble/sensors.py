"""IMU model and complementary filter.

The filter is the same as `firmware/src/control/comp_filter.c`.
"""

from dataclasses import dataclass, field

import numpy as np


@dataclass
class ImuModel:
    gyro_noise: float = 0.01  # [rad/s] std
    gyro_bias: float = 0.0  # [rad/s]
    acc_angle_noise: float = 0.02  # [rad] std of the accelerometer angle
    rng: np.random.Generator = field(default_factory=lambda: np.random.default_rng(0))

    def read(self, theta: float, theta_dot: float) -> tuple[float, float, float]:
        """Return (acc_y, acc_z, gyro) in units of g and rad/s."""
        a = theta + self.rng.normal(0.0, self.acc_angle_noise)
        gyro = theta_dot + self.gyro_bias + self.rng.normal(0.0, self.gyro_noise)
        return float(np.sin(a)), float(np.cos(a)), float(gyro)


@dataclass
class CompFilter:
    alpha: float = 0.98
    angle: float = 0.0
    initialized: bool = False

    def update(self, acc_y: float, acc_z: float, gyro: float, dt: float) -> float:
        acc_angle = float(np.arctan2(acc_y, acc_z))
        if not self.initialized:
            self.angle = acc_angle
            self.initialized = True
        else:
            self.angle = self.alpha * (self.angle + gyro * dt) + (1.0 - self.alpha) * acc_angle
        return self.angle
