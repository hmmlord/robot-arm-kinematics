from math import isclose, pi

import pytest

from armkin.kinematics import Arm, UnreachableError

ARM = Arm(1.0, 0.8)


def test_forward_straight_arm():
    _, tip = ARM.forward(0.0, 0.0)
    assert isclose(tip[0], 1.8) and isclose(tip[1], 0.0, abs_tol=1e-12)


def test_forward_right_angle_elbow():
    elbow, tip = ARM.forward(0.0, pi / 2)
    assert isclose(elbow[0], 1.0) and isclose(tip[0], 1.0) and isclose(tip[1], 0.8)


@pytest.mark.parametrize("target", [(1.2, 0.9), (-0.5, 1.1), (0.3, -1.4), (1.7, 0.1)])
@pytest.mark.parametrize("elbow_up", [True, False])
def test_inverse_then_forward_returns_target(target, elbow_up):
    t1, t2 = ARM.inverse(*target, elbow_up=elbow_up)
    _, tip = ARM.forward(t1, t2)
    assert isclose(tip[0], target[0], abs_tol=1e-9) and isclose(tip[1], target[1], abs_tol=1e-9)


def test_unreachable_far_target():
    with pytest.raises(UnreachableError):
        ARM.inverse(3.0, 0.0)


def test_unreachable_too_close_target():
    with pytest.raises(UnreachableError):
        ARM.inverse(0.05, 0.0)  # inside the dead zone (|l1 - l2| = 0.2)


def test_fully_extended_edge_case():
    t1, t2 = ARM.inverse(1.8, 0.0)
    assert isclose(t2, 0.0, abs_tol=1e-6)


def test_trajectory_is_a_straight_line():
    path = ARM.trajectory((1.0, 0.5), (0.5, 1.0), steps=10)
    assert len(path) == 11
    for t1, t2 in path:
        _, (x, y) = ARM.forward(t1, t2)
        assert isclose(x + y, 1.5, abs_tol=1e-9)  # points on the line x + y = 1.5
