"""Pure angle / attitude-control helpers shared by the control nodes (no ROS imports)."""

import math


def normalize_angle(angle):
    """Wrap an angle in radians into [-pi, pi] (both ends are kept as-is)."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def p_turn_rate(error, kp, max_speed, tolerance_rad, min_speed):
    """
    Proportional angular-rate command for a wrapped angle error (radians).

    The command is saturated to +/-max_speed. While the error is larger than
    3 * tolerance_rad, the magnitude is raised to at least min_speed.
    """
    calculated_speed = error * kp

    if abs(calculated_speed) > max_speed:
        calculated_speed = math.copysign(max_speed, calculated_speed)
    if abs(error) > tolerance_rad * 3 and abs(calculated_speed) < min_speed:
        calculated_speed = math.copysign(min_speed, calculated_speed)
    return calculated_speed


def accumulate_turn(total_turned, prev_angle, current_angle):
    """Add the wrapped step between two angle samples to a running total."""
    return total_turned + normalize_angle(current_angle - prev_angle)


def loop_velocities(duration, radius):
    """
    Constant (linear, angular) velocities for one full circle in `duration` s.

    A negative radius turns the other way; the linear speed is always >= 0.
    """
    w_const = (2.0 * math.pi) / duration
    if radius < 0:
        w_const = -w_const
        radius = -radius
    v_const = radius * abs(w_const)
    return v_const, w_const


def clamp(value, low, high):
    """Clamp value into [low, high]."""
    return max(low, min(high, value))


def downward_thrust_body(roll, base_thrust):
    """
    Body-frame (linear.y, linear.z) that pushes along world -Z at a given roll.

    roll is in radians.
    """
    return -base_thrust * math.sin(roll), -base_thrust * math.cos(roll)



# --- Frame conventions -------------------------------------------------------
# Pixhawk / MAVLink ATTITUDE (and /current_attitude) use NED world + FRD body:
#   yaw 0 = North, positive clockwise seen from above.
# ROS (REP-103), Gazebo /odom and the EKF (/odometry/filtered) use ENU + FLU:
#   yaw 0 = East, positive counter-clockwise seen from above.
# Both are radians here; callers convert from/to degrees themselves.

def ned_yaw_to_enu(yaw_ned):
    """Pixhawk (NED) yaw -> ROS/EKF (ENU) yaw, radians, wrapped to [-pi, pi]."""
    return normalize_angle(math.pi / 2.0 - yaw_ned)


def enu_yaw_to_ned(yaw_enu):
    """ROS/EKF (ENU) yaw -> Pixhawk (NED) yaw, radians, wrapped to [-pi, pi]."""
    return normalize_angle(math.pi / 2.0 - yaw_enu)


def ned_rpy_to_enu(roll, pitch, yaw):
    """Pixhawk (NED/FRD) roll, pitch, yaw -> ROS (ENU/FLU), radians."""
    return roll, -pitch, ned_yaw_to_enu(yaw)


def enu_rpy_to_ned(roll, pitch, yaw):
    """ROS (ENU/FLU) roll, pitch, yaw -> Pixhawk (NED/FRD), radians."""
    return roll, -pitch, enu_yaw_to_ned(yaw)


def yaw_from_quaternion(x, y, z, w):
    """Yaw (rotation about +Z) of a ROS quaternion, radians."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
