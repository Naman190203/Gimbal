"""attitude_estimator: accelerometer + gyroscope fusion (Mahony filter).

Subscribes  /imu/raw       sensor_msgs/Imu
Publishes   /imu/data      sensor_msgs/Imu            orientation + bias-corrected gyro
            /gimbal/attitude geometry_msgs/Vector3Stamped   roll, pitch, yaw in DEGREES
Service     /gimbal/recalibrate  std_srvs/Trigger     re-zero gyro bias + level reference

Start-up: keep the gimbal still for ~3 s while the gyro bias and the initial tilt are measured.
Nothing is published on /imu/data until that finishes (the controller then holds the servos
at centre).

Drift handling
  roll/pitch : drift-free, the accelerometer continuously corrects the gyro.
  yaw        : gravity cannot observe yaw, so we (1) subtract the gyro bias measured at
               start-up, (2) keep tracking the bias slowly whenever the platform is
               essentially motionless, and (3) ignore tiny residual yaw rates (deadband).
"""
import math

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

from .math_utils import GRAVITY, MahonyAHRS, tilt_from_accel


class AttitudeEstimator(Node):
    def __init__(self):
        super().__init__('attitude_estimator')
        self.declare_parameter('kp', 2.0)                     # accel correction gain
        self.declare_parameter('ki', 0.01)                    # gyro-bias integral gain
        self.declare_parameter('accel_gate', 0.15)            # ignore accel if | |a|/g - 1 | > this
        self.declare_parameter('calib_samples', 300)          # ~3 s at 100 Hz
        self.declare_parameter('calib_max_gyro_std', 0.05)    # rad/s; larger = "you moved it"
        self.declare_parameter('stationary_gyro_thresh', 0.01)  # rad/s
        self.declare_parameter('bias_track_alpha', 0.0005)    # online bias tracking speed
        self.declare_parameter('gyro_z_deadband', 0.004)      # rad/s (~0.23 deg/s)
        self.declare_parameter('nominal_dt', 0.01)
        self.declare_parameter('frame_id', 'imu_link')

        self.filter = MahonyAHRS(self.get_parameter('kp').value, self.get_parameter('ki').value)
        self.state = 'CALIB'
        self.cal_g = []
        self.cal_a = []
        self.bias = [0.0, 0.0, 0.0]
        self.lp = [0.0, 0.0, 0.0]
        self.last_ns = None

        self.pub_imu = self.create_publisher(Imu, '/imu/data', 50)
        self.pub_att = self.create_publisher(Vector3Stamped, '/gimbal/attitude', 50)
        self.create_subscription(Imu, '/imu/raw', self.on_imu, 50)
        self.create_service(Trigger, '/gimbal/recalibrate', self.on_recal)
        self.get_logger().info('Calibrating gyro bias - keep the gimbal STILL for ~3 s...')

    # --------------------------------------------------------------- service
    def on_recal(self, request, response):
        self.state = 'CALIB'
        self.cal_g.clear()
        self.cal_a.clear()
        self.last_ns = None
        self.get_logger().info('Recalibrating - keep the gimbal STILL for ~3 s...')
        response.success = True
        response.message = 'Recalibration started'
        return response

    # ----------------------------------------------------------- calibration
    def calibrate(self, g, a):
        self.cal_g.append(g)
        self.cal_a.append(a)
        n_need = int(self.get_parameter('calib_samples').value)
        if len(self.cal_g) < n_need:
            return
        n = float(len(self.cal_g))
        mean_g = [sum(s[i] for s in self.cal_g) / n for i in range(3)]
        std_g = [math.sqrt(sum((s[i] - mean_g[i]) ** 2 for s in self.cal_g) / n) for i in range(3)]
        mean_a = [sum(s[i] for s in self.cal_a) / n for i in range(3)]
        self.cal_g.clear()
        self.cal_a.clear()
        if max(std_g) > float(self.get_parameter('calib_max_gyro_std').value):
            self.get_logger().warn('Gimbal was moving during calibration (gyro std %.3f rad/s). '
                                   'Restarting - hold it still.' % max(std_g))
            return
        self.bias = mean_g
        self.lp = list(mean_g)
        roll0, pitch0 = tilt_from_accel(*mean_a)
        self.filter.kp = float(self.get_parameter('kp').value)
        self.filter.ki = float(self.get_parameter('ki').value)
        self.filter.set_euler(roll0, pitch0, 0.0)      # yaw reference = 0 at this moment
        self.state = 'RUN'
        self.get_logger().info(
            'Calibrated. gyro bias [rad/s] = (%.4f, %.4f, %.4f); start tilt roll=%.1f pitch=%.1f deg'
            % (self.bias[0], self.bias[1], self.bias[2], math.degrees(roll0), math.degrees(pitch0)))

    # ------------------------------------------------------------- main loop
    def on_imu(self, msg):
        g = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        a = (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z)
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds

        if self.state == 'CALIB':
            self.calibrate(g, a)
            self.last_ns = stamp_ns
            return

        nominal = float(self.get_parameter('nominal_dt').value)
        dt = nominal
        if self.last_ns is not None:
            d = (stamp_ns - self.last_ns) * 1e-9
            if 0.0005 < d < 0.1:
                dt = d
        self.last_ns = stamp_ns

        # --- slow gyro-bias tracking while (almost) motionless -> limits yaw drift
        thresh = float(self.get_parameter('stationary_gyro_thresh').value)
        alpha = float(self.get_parameter('bias_track_alpha').value)
        for i in range(3):
            self.lp[i] += 0.05 * (g[i] - self.lp[i])
        if all(abs(self.lp[i] - self.bias[i]) < thresh for i in range(3)):
            for i in range(3):
                self.bias[i] += alpha * (g[i] - self.bias[i])

        gc = [g[i] - self.bias[i] for i in range(3)]
        if abs(gc[2]) < float(self.get_parameter('gyro_z_deadband').value):
            gc[2] = 0.0

        # --- accelerometer gating: during shaking |a| != g, so don't trust it
        gate = float(self.get_parameter('accel_gate').value)
        anorm = math.sqrt(a[0] ** 2 + a[1] ** 2 + a[2] ** 2)
        use_acc = abs(anorm - GRAVITY) / GRAVITY < gate

        self.filter.update(gc, a, dt, use_acc)
        self.publish(msg, gc, a)

    def publish(self, src, gc, a):
        w, x, y, z = self.filter.q
        out = Imu()
        out.header = src.header
        out.header.frame_id = self.get_parameter('frame_id').value
        out.orientation.w, out.orientation.x, out.orientation.y, out.orientation.z = w, x, y, z
        out.orientation_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.5]
        out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z = gc
        out.linear_acceleration.x, out.linear_acceleration.y, out.linear_acceleration.z = a
        self.pub_imu.publish(out)

        r, p, yw = self.filter.euler()
        att = Vector3Stamped()
        att.header = out.header
        att.vector.x, att.vector.y, att.vector.z = math.degrees(r), math.degrees(p), math.degrees(yw)
        self.pub_att.publish(att)


def main(args=None):
    rclpy.init(args=args)
    node = AttitudeEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
