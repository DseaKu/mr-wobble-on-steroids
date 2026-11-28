import numpy as np

from wobble.closed_loop import DT, run
from wobble.pid import Pid, PidGains, design_gains
from wobble.plant import PlantParams


def test_terms_match_c_test():
    # Same numbers as ZTEST(pid, test_terms) in firmware/tests/control.
    c = Pid(PidGains(kp=10.0, ki=2.0, kd=1.0, kw=0.01, i_limit=0.3))
    assert abs(c.update(0.01, 0.1, 5.0, DT) - 0.2501) < 1e-9


def test_anti_windup():
    c = Pid(PidGains(kp=10.0, ki=2.0, kd=1.0, kw=0.01, i_limit=0.3))
    for _ in range(1000):
        c.update(0.5, 0.0, 0.0, DT)
    assert c.integral == 0.0


def test_designed_gains_balance():
    g = design_gains(PlantParams(), DT)
    assert g.kp > 0 and g.kd > 0
    for deg in (2, 10, 15):
        tr = run(Pid(g).update, [np.deg2rad(deg), 0.0, 0.0], seconds=4.0)
        assert not tr.fell
        assert abs(tr.x[-1, 0]) < np.deg2rad(1.0)
