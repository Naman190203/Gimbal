"""Offline tests (no ROS, no hardware). Run:  python3 -m pytest test/   or   python3 test/test_math_utils.py"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from gimbal_stabilizer.math_utils import (GRAVITY, PID, MahonyAHRS, euler_from_quat,  # noqa: E402
                                          quat_from_euler, tilt_from_accel, wrap_deg)
from gimbal_stabilizer.protocol import format_servo_cmd, parse_imu_line  # noqa: E402


def accel_for(roll, pitch):
    """Accelerometer reading (m/s^2) of a body at rest with the given roll/pitch (rad)."""
    return (-math.sin(pitch) * GRAVITY,
            math.sin(roll) * math.cos(pitch) * GRAVITY,
            math.cos(roll) * math.cos(pitch) * GRAVITY)


def test_euler_roundtrip():
    for r, p, y in [(0.3, -0.2, 1.0), (-0.5, 0.4, -2.0), (0, 0, 0)]:
        r2, p2, y2 = euler_from_quat(*quat_from_euler(r, p, y))
        assert abs(r - r2) < 1e-9 and abs(p - p2) < 1e-9 and abs(y - y2) < 1e-9


def test_tilt_from_accel():
    r, p = tilt_from_accel(*accel_for(math.radians(20), math.radians(-10)))
    assert abs(math.degrees(r) - 20) < 1e-6 and abs(math.degrees(p) + 10) < 1e-6


def test_static_convergence():
    f = MahonyAHRS(kp=2.0, ki=0.01)       # start level, real tilt is roll 20, pitch -10
    a = accel_for(math.radians(20), math.radians(-10))
    for _ in range(500):
        f.update((0, 0, 0), a, 0.01)
    r, p, y = (math.degrees(v) for v in f.euler())
    assert abs(r - 20) < 0.3 and abs(p + 10) < 0.3
    # (yaw is not checked here: from a level start the filter takes the shortest rotation,
    #  which shifts yaw a little. The estimator node avoids this by initialising from the tilt.)

    g = MahonyAHRS(kp=2.0, ki=0.01)       # initialised like attitude_estimator does
    g.set_euler(*tilt_from_accel(*a), 0.0)
    for _ in range(500):
        g.update((0, 0, 0), a, 0.01)
    r, p, y = (math.degrees(v) for v in g.euler())
    assert abs(r - 20) < 0.05 and abs(p + 10) < 0.05 and abs(y) < 0.05


def test_yaw_gyro_integration():
    f = MahonyAHRS()
    a = accel_for(0, 0)
    for _ in range(500):                  # 5 s at 0.1 rad/s about Z
        f.update((0, 0, 0.1), a, 0.01)
    assert abs(f.euler()[2] - 0.5) < 0.01


def test_dynamic_tracking_with_gyro_bias():
    """Roll swings +-20 deg at 0.5 Hz, gyro has a 0.02 rad/s (1.1 deg/s) bias:
    the accelerometer must keep the error small."""
    f = MahonyAHRS(kp=2.0, ki=0.01)
    dt, bias = 0.01, 0.02
    worst = 0.0
    for k in range(3000):
        t = k * dt
        roll = math.radians(20) * math.sin(2 * math.pi * 0.5 * t)
        droll = math.radians(20) * 2 * math.pi * 0.5 * math.cos(2 * math.pi * 0.5 * t)
        f.update((droll + bias, bias, bias), accel_for(roll, 0), dt)
        if t > 20:
            worst = max(worst, abs(math.degrees(f.euler()[0]) - math.degrees(roll)))
    assert worst < 2.5, worst


def test_accel_gating_ignores_garbage():
    f = MahonyAHRS()
    for _ in range(200):                  # accel says "tilted" but we gate it off
        f.update((0, 0, 0), (5.0, 5.0, 0.0), 0.01, use_accel=False)
    r, p, _ = f.euler()
    assert abs(r) < 1e-9 and abs(p) < 1e-9


def test_pid_signs_and_antiwindup_limit():
    pid = PID()
    u = pid.step(10.0, 0.0, 0.01, kp=1.0, ki=0.0, kd=0.0, i_limit=5)
    assert abs(u - 10.0) < 1e-9
    u = pid.step(0.0, 50.0, 0.01, kp=1.0, ki=0.0, kd=0.1, i_limit=5)
    assert abs(u + 5.0) < 1e-9            # derivative on measured rate opposes motion
    for _ in range(10000):
        pid.step(10.0, 0.0, 0.01, 0.0, 1.0, 0.0, 5.0)
    assert abs(pid.i - 5.0) < 1e-9        # integrator clamped


def test_wrap():
    assert abs(wrap_deg(190) + 170) < 1e-9 and abs(wrap_deg(-190) - 170) < 1e-9


def test_protocol():
    assert parse_imu_line('I,123456,10,-20,16384,1,2,-3\n') == (123456, [10, -20, 16384, 1, 2, -3])
    assert parse_imu_line('I,1,2,3') is None
    assert parse_imu_line('garbage') is None
    assert parse_imu_line('I,abc,1,2,3,4,5,6') is None
    assert format_servo_cmd(90, 91.234, 88.0) == 'S,90.00,91.23,88.00\n'


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok  ', name)
