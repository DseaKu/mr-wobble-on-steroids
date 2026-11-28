import numpy as np

from wobble.closed_loop import DT, run
from wobble.observer import ObserverParams, WheelObserver
from wobble.pid import Pid, design_gains
from wobble.plant import wobble_man_params
from wobble.sensors import ImuModel

P = ObserverParams(tau_stall=0.004, w_noload=575.0, I_w=1e-5, b_w=0.0, hall_gain=0.5)


def test_matches_c_tests():
    o = WheelObserver(P)
    assert abs(o.update(0.5, True, 0.0, DT) - 1.0) < 1e-9  # ZTEST test_first_step
    o = WheelObserver(P)
    assert abs(o.update(0.0, False, 1.0, DT) + 1.0) < 1e-12
    o = WheelObserver(P, w_abs=-10.0)
    o.hall_correct(20.0, 0.0)
    assert abs(o.wheel_speed(0.0) + 15.0) < 1e-9


def test_tracks_true_wheel_speed_with_model_error():
    p = wobble_man_params()
    g = design_gains(p, DT)
    obs = WheelObserver(ObserverParams(p.tau_stall * 0.7, p.w_noload, p.I_w * 1.3, p.b_w))
    offset = p.m * p.g * p.l * np.sin(np.deg2rad(2.0))
    tr = run(Pid(g).update, [0.05, 0.0, 0.0], seconds=10.0, p=p, imu=ImuModel(),
             observer=obs, dist=lambda t: offset)
    assert not tr.fell
    assert np.max(np.abs(tr.obs[-200:, 2] - tr.x[-200:, 2])) < 3.0
