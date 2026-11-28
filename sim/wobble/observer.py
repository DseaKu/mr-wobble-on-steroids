"""Wheel-speed observer without an encoder.

Same algorithm as `firmware/src/control/wheel_observer.c`.

The wheel speed relative to the body is w_rel = w_abs - theta_dot.
The absolute wheel speed only changes through the motor torque and friction:

  I_w * d(w_abs)/dt = tau(u, w_rel) - b_w * w_rel
  tau(u, w_rel)     = tau_stall * (u - w_rel / w_noload)

So the observer integrates w_abs from the commanded u and the model, and
gets w_rel by subtracting the gyro rate. There is no differentiation.

With a Hall sensor (one pulse per wheel turn), |w_rel| is measured and the
sign comes from the estimate. The estimate is then pulled to the measurement.

When the motor is off (driver in sleep), the wheel coasts: tau = 0.
"""

from dataclasses import dataclass


@dataclass
class ObserverParams:
    tau_stall: float
    w_noload: float
    I_w: float
    b_w: float
    hall_gain: float = 0.2  # share of the error corrected per Hall update


@dataclass
class WheelObserver:
    p: ObserverParams
    w_abs: float = 0.0

    def reset(self, gyro: float = 0.0) -> None:
        self.w_abs = gyro

    def wheel_speed(self, gyro: float) -> float:
        return self.w_abs - gyro

    def update(self, u: float, motor_on: bool, gyro: float, dt: float) -> float:
        """Advance by dt with the applied u. Returns the new w_rel estimate."""
        p = self.p
        w_rel = self.w_abs - gyro
        tau = p.tau_stall * (u - w_rel / p.w_noload) if motor_on else 0.0
        self.w_abs += dt * (tau - p.b_w * w_rel) / p.I_w
        return self.w_abs - gyro

    def hall_correct(self, speed_abs_meas: float, gyro: float) -> None:
        """speed_abs_meas: |w_rel| from the Hall sensor [rad/s]."""
        w_rel = self.w_abs - gyro
        meas = speed_abs_meas if w_rel >= 0.0 else -speed_abs_meas
        self.w_abs += self.p.hall_gain * (meas - w_rel)
