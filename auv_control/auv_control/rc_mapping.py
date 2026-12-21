"""AxisDemand -> ArduSub RC channel PWM, without ROS.

Kept out of rc_output_node so it can be unit-tested without rclpy.
See rc_output_node for the channel layout and the deadzone reasoning.
"""

NEUTRAL = 1500


def demand_to_channels(surge, sway, heave, yaw, signs, pwm_range=400, pwm_min=1100, pwm_max=1900,
                       deadzones=None):
    """Return [ch1..ch6].

    signs     dict(surge=, sway=, heave=, yaw=), each +1 or -1
    deadzones dict(surge=, sway=, heave=, yaw=) in microseconds; missing = 0
    """
    deadzones = deadzones or {}

    def pwm(axis, value, sign):
        value = max(-1.0, min(1.0, value))
        if value == 0.0:
            return NEUTRAL
        dz = deadzones.get(axis, 0)
        offset = dz + (pwm_range - dz) * abs(value)
        out = NEUTRAL + sign * offset * (1 if value > 0 else -1)
        return int(round(max(pwm_min, min(pwm_max, out))))

    return [
        NEUTRAL,                              # ch1 pitch
        NEUTRAL,                              # ch2 roll
        pwm('heave', heave, signs['heave']),  # ch3 throttle
        pwm('yaw', yaw, signs['yaw']),        # ch4 yaw
        pwm('surge', surge, signs['surge']),  # ch5 forward
        pwm('sway', sway, signs['sway']),     # ch6 lateral
    ]
