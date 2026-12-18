"""Unit tests for angle wrapping and the yaw/roll/loop control helpers."""

import math

import pytest

from auv_control.angles import (
    accumulate_turn, clamp, downward_thrust_body, loop_velocities,
    normalize_angle, p_turn_rate,
    ned_yaw_to_enu, enu_yaw_to_ned, ned_rpy_to_enu, enu_rpy_to_ned,
    yaw_from_quaternion,
)

DEG = math.radians


@pytest.mark.parametrize('angle_deg, expected_deg', [
    (0.0, 0.0),
    (10.0, 10.0),
    (370.0, 10.0),
    (-370.0, -10.0),
    (190.0, -170.0),
    (-190.0, 170.0),
    (720.0 + 45.0, 45.0),
    (-1080.0 - 30.0, -30.0),
])
def test_normalize_angle_wraps_into_minus_pi_pi(angle_deg, expected_deg):
    assert normalize_angle(DEG(angle_deg)) == pytest.approx(DEG(expected_deg), abs=1e-9)


def test_normalize_angle_keeps_both_boundaries():
    assert normalize_angle(math.pi) == math.pi
    assert normalize_angle(-math.pi) == -math.pi


def test_yaw_error_takes_shortest_path_across_180():
    # target 170 deg, current -170 deg -> turn -20 deg, not +340 deg
    error = normalize_angle(DEG(170.0) - DEG(-170.0))
    assert error == pytest.approx(DEG(-20.0))
    error = normalize_angle(DEG(-170.0) - DEG(170.0))
    assert error == pytest.approx(DEG(20.0))


def test_p_turn_rate_is_proportional_inside_limits():
    assert p_turn_rate(0.5, 0.4, 1.0, 0.05, 0.0) == pytest.approx(0.2)
    assert p_turn_rate(-0.5, 0.4, 1.0, 0.05, 0.0) == pytest.approx(-0.2)
    assert p_turn_rate(0.0, 0.4, 1.0, 0.05, 0.0) == 0.0


def test_p_turn_rate_saturates_at_max_speed_with_sign():
    assert p_turn_rate(5.0, 0.4, 0.3, 0.05, 0.0) == 0.3
    assert p_turn_rate(-5.0, 0.4, 0.3, 0.05, 0.0) == -0.3


def test_p_turn_rate_min_speed_only_far_from_target():
    # |error| = 0.2 > 3 * 0.05 -> boosted from 0.08 to min speed 0.1
    assert p_turn_rate(0.2, 0.4, 1.0, 0.05, 0.1) == 0.1
    assert p_turn_rate(-0.2, 0.4, 1.0, 0.05, 0.1) == -0.1
    # |error| = 0.1 <= 0.15 -> plain P output, no boost
    assert p_turn_rate(0.1, 0.4, 1.0, 0.05, 0.1) == pytest.approx(0.04)


def test_accumulate_turn_handles_wraparound():
    # 179 deg -> -179 deg is a +2 deg step, not -358 deg
    assert accumulate_turn(0.0, DEG(179.0), DEG(-179.0)) == pytest.approx(DEG(2.0))
    assert accumulate_turn(0.0, DEG(-179.0), DEG(179.0)) == pytest.approx(DEG(-2.0))


def test_accumulate_turn_full_revolution_through_wrapped_samples():
    total = 0.0
    prev = normalize_angle(DEG(100.0))
    for step in range(1, 37):  # 36 steps of 10 deg starting at 100 deg
        current = normalize_angle(DEG(100.0 + 10.0 * step))
        total = accumulate_turn(total, prev, current)
        prev = current
    assert total == pytest.approx(2.0 * math.pi)


def test_loop_velocities_one_circle_in_duration():
    v, w = loop_velocities(10.0, 2.0)
    assert w == pytest.approx(2.0 * math.pi / 10.0)
    assert v == pytest.approx(2.0 * 2.0 * math.pi / 10.0)
    assert w * 10.0 == pytest.approx(2.0 * math.pi)


def test_loop_velocities_negative_radius_reverses_turn_only():
    v_pos, w_pos = loop_velocities(10.0, 2.0)
    v_neg, w_neg = loop_velocities(10.0, -2.0)
    assert v_neg == pytest.approx(v_pos)
    assert v_neg > 0
    assert w_neg == pytest.approx(-w_pos)


def test_clamp():
    assert clamp(0.9, -0.4, 0.4) == 0.4
    assert clamp(-0.9, -0.4, 0.4) == -0.4
    assert clamp(0.1, -0.4, 0.4) == 0.1


@pytest.mark.parametrize('roll_deg, expected_y, expected_z', [
    (0.0, 0.0, -0.25),     # upright: push straight down in body z
    (90.0, -0.25, 0.0),    # rolled 90 deg: world down is body -y
    (180.0, 0.0, 0.25),    # upside down: body +z points to world down
    (-90.0, 0.25, 0.0),
])
def test_downward_thrust_body(roll_deg, expected_y, expected_z):
    y, z = downward_thrust_body(DEG(roll_deg), 0.25)
    assert y == pytest.approx(expected_y, abs=1e-12)
    assert z == pytest.approx(expected_z, abs=1e-12)
    assert math.hypot(y, z) == pytest.approx(0.25)



# --- NED (Pixhawk) <-> ENU (ROS/EKF) yaw conventions ---

@pytest.mark.parametrize('heading, ned_deg, enu_deg', [
    ('north', 0.0, 90.0),
    ('east', 90.0, 0.0),
    ('south', 180.0, -90.0),
    ('west', -90.0, 180.0),
    ('north-east', 45.0, 45.0),
    ('north-west', -45.0, 135.0),
])
def test_ned_enu_yaw_known_headings(heading, ned_deg, enu_deg):
    assert normalize_angle(ned_yaw_to_enu(DEG(ned_deg)) - DEG(enu_deg)) == pytest.approx(0.0, abs=1e-9)
    assert normalize_angle(enu_yaw_to_ned(DEG(enu_deg)) - DEG(ned_deg)) == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize('yaw_deg', [-179.0, -120.0, -30.0, 0.0, 17.0, 90.0, 179.0])
def test_ned_enu_yaw_round_trip(yaw_deg):
    yaw = DEG(yaw_deg)
    assert enu_yaw_to_ned(ned_yaw_to_enu(yaw)) == pytest.approx(yaw, abs=1e-9)
    assert ned_yaw_to_enu(enu_yaw_to_ned(yaw)) == pytest.approx(yaw, abs=1e-9)


def test_clockwise_turn_in_ned_is_negative_in_enu():
    # Turning right (clockwise) by 10 deg increases NED yaw, decreases ENU yaw.
    start_ned, end_ned = DEG(20.0), DEG(30.0)
    delta_enu = normalize_angle(ned_yaw_to_enu(end_ned) - ned_yaw_to_enu(start_ned))
    assert delta_enu == pytest.approx(DEG(-10.0))


def test_rpy_round_trip_flips_pitch_only():
    roll, pitch, yaw = DEG(5.0), DEG(12.0), DEG(40.0)
    r_enu, p_enu, y_enu = ned_rpy_to_enu(roll, pitch, yaw)
    assert r_enu == pytest.approx(roll)
    assert p_enu == pytest.approx(-pitch)
    assert enu_rpy_to_ned(r_enu, p_enu, y_enu) == pytest.approx((roll, pitch, yaw))


@pytest.mark.parametrize('yaw_deg', [-150.0, -90.0, 0.0, 57.2958, 179.0])
def test_yaw_from_quaternion(yaw_deg):
    yaw = DEG(yaw_deg)
    q = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    assert yaw_from_quaternion(*q) == pytest.approx(yaw, abs=1e-9)
