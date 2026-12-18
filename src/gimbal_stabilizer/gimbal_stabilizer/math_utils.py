"""Pure-python helpers (no ROS imports) so they can be unit-tested anywhere.

Frame convention (IMU mounted on the platform):
    X forward, Y left, Z up  (right-handed).
    roll  = rotation about X, pitch = rotation about Y, yaw = rotation about Z.
    Euler order ZYX (yaw outer, pitch middle, roll inner) - this matches a gimbal
    whose servos are stacked  base -> yaw -> pitch -> roll -> platform(IMU).
    Positive pitch = nose (X axis) DOWN, as for any right-handed rotation about +Y.
"""
import math

GRAVITY = 9.80665


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def wrap_deg(a):
    """Wrap an angle in degrees to [-180, 180)."""
    return (a + 180.0) % 360.0 - 180.0


def quat_from_euler(roll, pitch, yaw):
    """Radians -> (w, x, y, z), ZYX order."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return (w, x, y, z)


def euler_from_quat(w, x, y, z):
    """(w, x, y, z) -> (roll, pitch, yaw) in radians, ZYX order."""
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = clamp(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def tilt_from_accel(ax, ay, az):
    """Roll, pitch (rad) from a static accelerometer reading."""
    roll = math.atan2(ay, az)
    pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
    return roll, pitch


class MahonyAHRS:
    """6-axis (gyro + accelerometer) Mahony complementary filter on a quaternion.

    * The gyro is integrated every step (fast, smooth, but drifts).
    * The accelerometer gives the direction of gravity. The cross product between the
      measured and the predicted gravity direction is fed back (Kp) and integrated (Ki)
      to cancel roll/pitch drift and gyro bias.
    * Gravity carries NO information about yaw, so yaw stays gyro-only.
      (That is physics, not a bug: a magnetometer would be needed to observe it.)
    """

    def __init__(self, kp=2.0, ki=0.01, integral_limit=0.2):
        self.kp = kp
        self.ki = ki
        self.integral_limit = integral_limit
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.integral = [0.0, 0.0, 0.0]

    def set_euler(self, roll, pitch, yaw):
        self.q = list(quat_from_euler(roll, pitch, yaw))
        self.integral = [0.0, 0.0, 0.0]

    def update(self, gyro, accel, dt, use_accel=True):
        """gyro in rad/s (bias already removed), accel in any unit, dt in s."""
        gx, gy, gz = gyro
        q0, q1, q2, q3 = self.q

        if use_accel:
            ax, ay, az = accel
            n = math.sqrt(ax * ax + ay * ay + az * az)
            if n > 1e-6:
                ax, ay, az = ax / n, ay / n, az / n
                # gravity direction predicted by the current quaternion (body frame)
                vx = 2.0 * (q1 * q3 - q0 * q2)
                vy = 2.0 * (q0 * q1 + q2 * q3)
                vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3
                # error = measured x predicted
                ex = ay * vz - az * vy
                ey = az * vx - ax * vz
                ez = ax * vy - ay * vx
                if self.ki > 0.0:
                    lim = self.integral_limit
                    self.integral[0] = clamp(self.integral[0] + self.ki * ex * dt, -lim, lim)
                    self.integral[1] = clamp(self.integral[1] + self.ki * ey * dt, -lim, lim)
                    self.integral[2] = clamp(self.integral[2] + self.ki * ez * dt, -lim, lim)
                gx += self.kp * ex
                gy += self.kp * ey
                gz += self.kp * ez

        gx += self.integral[0]
        gy += self.integral[1]
        gz += self.integral[2]

        # integrate quaternion rate  q_dot = 0.5 * q (x) (0, g)
        gx *= 0.5 * dt
        gy *= 0.5 * dt
        gz *= 0.5 * dt
        qa, qb, qc = q0, q1, q2
        q0 += -qb * gx - qc * gy - q3 * gz
        q1 += qa * gx + qc * gz - q3 * gy
        q2 += qa * gy - qb * gz + q3 * gx
        q3 += qa * gz + qb * gy - qc * gx

        n = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
        self.q = [q0 / n, q1 / n, q2 / n, q3 / n]

    def euler(self):
        return euler_from_quat(*self.q)


class PID:
    """Positional PID with a clamped integrator. Derivative acts on the measured
    RATE (from the gyro), not on the differentiated error: no derivative kick on
    setpoint changes and no noisy numerical differentiation."""

    def __init__(self):
        self.i = 0.0

    def reset(self):
        self.i = 0.0

    def step(self, error, rate, dt, kp, ki, kd, i_limit):
        self.i = clamp(self.i + ki * error * dt, -i_limit, i_limit)
        return kp * error + self.i - kd * rate
