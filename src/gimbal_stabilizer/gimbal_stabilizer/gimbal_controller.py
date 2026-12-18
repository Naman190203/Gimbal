"""gimbal_controller: three independent PID loops (roll, pitch, yaw).

Subscribes  /imu/data          sensor_msgs/Imu        (orientation + rates from the estimator)
            /gimbal/setpoint   geometry_msgs/Vector3  desired roll, pitch, yaw in DEGREES (default 0,0,0)
Publishes   /servo_cmd         std_msgs/Float32MultiArray  [roll, pitch, yaw] servo angles, degrees
            /gimbal/error      geometry_msgs/Vector3Stamped  error in degrees (for rqt_plot)
Service     /gimbal/enable     std_srvs/SetBool       false = park servos at centre

Control law (per axis, IMU is on the platform so this is a closed loop):
    e      = setpoint - measured_angle              [deg]
    u      = Kp*e + integral(Ki*e) - Kd*measured_rate
    servo  = center + sign*u + trim                 (clamped to [min_angle, max_angle])
`sign` must be +1 if a positive servo move makes the measured angle INCREASE, otherwise -1.
"""
import math

import rclpy
from geometry_msgs.msg import Vector3, Vector3Stamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import SetBool

from .math_utils import PID, clamp, euler_from_quat, wrap_deg

AXES = ('roll', 'pitch', 'yaw')
AXIS_DEFAULTS = {
    'roll':  dict(kp=1.0, ki=2.0, kd=0.03, i_limit=25.0, sign=1.0, center=90.0,
                  min_angle=30.0, max_angle=150.0, trim=0.0),
    'pitch': dict(kp=1.0, ki=2.0, kd=0.03, i_limit=25.0, sign=1.0, center=90.0,
                  min_angle=30.0, max_angle=150.0, trim=0.0),
    'yaw':   dict(kp=0.8, ki=0.5, kd=0.02, i_limit=25.0, sign=1.0, center=90.0,
                  min_angle=30.0, max_angle=150.0, trim=0.0),
}


class GimbalController(Node):
    def __init__(self):
        super().__init__('gimbal_controller')
        self.declare_parameter('cmd_deadband_deg', 0.3)   # ignore servo moves smaller than this
        self.declare_parameter('imu_timeout', 0.25)       # s without IMU -> park at centre
        self.declare_parameter('nominal_dt', 0.01)
        for ax in AXES:
            for key, val in AXIS_DEFAULTS[ax].items():
                self.declare_parameter('%s.%s' % (ax, key), float(val))

        self.pids = [PID() for _ in AXES]
        self.setpoint = [0.0, 0.0, 0.0]
        self.enabled = True
        self.last_ns = None
        self.last_imu_wall = self.get_clock().now()
        self.sent = [self.p(ax, 'center') for ax in AXES]

        self.pub_cmd = self.create_publisher(Float32MultiArray, '/servo_cmd', 10)
        self.pub_err = self.create_publisher(Vector3Stamped, '/gimbal/error', 50)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)
        self.create_subscription(Vector3, '/gimbal/setpoint', self.on_setpoint, 10)
        self.create_service(SetBool, '/gimbal/enable', self.on_enable)
        self.create_timer(0.05, self.watchdog)
        self.get_logger().info('Gimbal controller ready (waiting for /imu/data).')

    def p(self, axis, key):
        return float(self.get_parameter('%s.%s' % (axis, key)).value)

    # ------------------------------------------------------------ interfaces
    def on_setpoint(self, msg):
        self.setpoint = [msg.x, msg.y, msg.z]

    def on_enable(self, request, response):
        self.enabled = bool(request.data)
        for pid in self.pids:
            pid.reset()
        if not self.enabled:
            self.publish_center()
        response.success = True
        response.message = 'enabled' if self.enabled else 'disabled (servos centred)'
        return response

    def publish_center(self):
        self.sent = [self.p(ax, 'center') for ax in AXES]
        self.pub_cmd.publish(Float32MultiArray(data=[float(v) for v in self.sent]))

    def watchdog(self):
        age = (self.get_clock().now() - self.last_imu_wall).nanoseconds * 1e-9
        if age > float(self.get_parameter('imu_timeout').value):
            for pid in self.pids:
                pid.reset()
            self.publish_center()      # no attitude -> safe pose

    # ------------------------------------------------------------ control
    def on_imu(self, msg):
        self.last_imu_wall = self.get_clock().now()
        if not self.enabled:
            return

        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        dt = float(self.get_parameter('nominal_dt').value)
        if self.last_ns is not None:
            d = (stamp_ns - self.last_ns) * 1e-9
            if 0.0005 < d < 0.1:
                dt = d
        self.last_ns = stamp_ns

        o = msg.orientation
        r, p, y = euler_from_quat(o.w, o.x, o.y, o.z)
        meas = [math.degrees(r), math.degrees(p), math.degrees(y)]
        rate = [math.degrees(msg.angular_velocity.x),
                math.degrees(msg.angular_velocity.y),
                math.degrees(msg.angular_velocity.z)]

        deadband = float(self.get_parameter('cmd_deadband_deg').value)
        errs = []
        cmd = []
        for i, ax in enumerate(AXES):
            e = self.setpoint[i] - meas[i]
            if ax == 'yaw':
                e = wrap_deg(e)
            errs.append(e)

            ki = self.p(ax, 'ki')
            u = self.pids[i].step(e, rate[i], dt, self.p(ax, 'kp'), ki, self.p(ax, 'kd'),
                                  self.p(ax, 'i_limit'))
            raw = self.p(ax, 'center') + self.p(ax, 'sign') * u + self.p(ax, 'trim')
            ang = clamp(raw, self.p(ax, 'min_angle'), self.p(ax, 'max_angle'))
            if ang != raw:                       # saturated -> undo this step's integration (anti-windup)
                self.pids[i].i -= ki * e * dt
            if abs(ang - self.sent[i]) >= deadband:
                self.sent[i] = ang
            cmd.append(self.sent[i])

        self.pub_cmd.publish(Float32MultiArray(data=[float(v) for v in cmd]))
        em = Vector3Stamped()
        em.header = msg.header
        em.vector.x, em.vector.y, em.vector.z = errs
        self.pub_err.publish(em)


def main(args=None):
    rclpy.init(args=args)
    node = GimbalController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_center()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
