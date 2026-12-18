"""serial_bridge: USB-serial <-> ROS 2.

Publishes   /imu/raw     sensor_msgs/Imu          (m/s^2, rad/s, NOT bias-corrected)
Subscribes  /servo_cmd   std_msgs/Float32MultiArray  [roll, pitch, yaw] servo angles in degrees
"""
import math

import rclpy
import serial
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray

from .math_utils import GRAVITY
from .protocol import format_servo_cmd, parse_imu_line


class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 460800)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('accel_lsb_per_g', 16384.0)   # +-2 g
        self.declare_parameter('gyro_lsb_per_dps', 65.5)     # +-500 dps

        self.frame_id = self.get_parameter('frame_id').value
        self.a_scale = GRAVITY / float(self.get_parameter('accel_lsb_per_g').value)
        self.g_scale = math.radians(1.0) / float(self.get_parameter('gyro_lsb_per_dps').value)

        self.pub = self.create_publisher(Imu, '/imu/raw', 50)
        self.sub = self.create_subscription(Float32MultiArray, '/servo_cmd', self.on_cmd, 10)

        self.ser = None
        self.buf = bytearray()
        self.n_ok = 0
        self.n_bad = 0
        self.last_data_ns = 0
        # ESP32 micros() -> ROS time mapping
        self.have_anchor = False
        self.anchor_ns = 0
        self.last_us = 0
        self.abs_us = 0

        self.create_timer(0.002, self.poll)        # 500 Hz poll of the serial buffer
        self.create_timer(1.0, self.housekeeping)  # reconnect + status
        self.open_port()

    # ------------------------------------------------------------------ serial
    def open_port(self):
        port = self.get_parameter('port').value
        baud = int(self.get_parameter('baud').value)
        try:
            s = serial.Serial()
            s.port = port
            s.baudrate = baud
            s.timeout = 0
            s.write_timeout = 0.05
            s.dtr = False      # try not to reset the ESP32 when opening the port
            s.rts = False
            s.open()
            self.ser = s
            self.buf.clear()
            self.have_anchor = False
            self.get_logger().info('Opened %s @ %d baud' % (port, baud))
        except (serial.SerialException, OSError) as e:
            self.ser = None
            self.get_logger().warn('Cannot open %s (%s). Retrying...' % (port, e),
                                   throttle_duration_sec=5.0)

    def close_port(self):
        try:
            if self.ser is not None:
                self.ser.close()
        finally:
            self.ser = None

    def housekeeping(self):
        if self.ser is None:
            self.open_port()
            return
        now = self.get_clock().now().nanoseconds
        if self.last_data_ns and (now - self.last_data_ns) > 2e9:
            self.get_logger().warn('No IMU data for >2 s (ESP32 reset? MPU wiring?)',
                                   throttle_duration_sec=5.0)
        if self.n_bad > 0 and self.n_ok > 0:
            self.get_logger().debug('IMU lines ok=%d bad=%d' % (self.n_ok, self.n_bad))

    # --------------------------------------------------------------- ESP32 -> ROS
    def esp_stamp_ns(self, t_us):
        now_ns = self.get_clock().now().nanoseconds
        if not self.have_anchor:
            self.have_anchor = True
            self.anchor_ns = now_ns
            self.abs_us = 0
        else:
            self.abs_us += (t_us - self.last_us) & 0xFFFFFFFF   # 32-bit wrap safe
        self.last_us = t_us
        stamp = self.anchor_ns + self.abs_us * 1000
        if abs(stamp - now_ns) > 0.5e9:       # clocks drifted / USB stalled: re-anchor
            self.anchor_ns = now_ns - self.abs_us * 1000
            stamp = now_ns
        return stamp

    def poll(self):
        if self.ser is None:
            return
        try:
            n = self.ser.in_waiting
            if n:
                self.buf.extend(self.ser.read(n))
        except (serial.SerialException, OSError) as e:
            self.get_logger().error('Serial read failed: %s' % e)
            self.close_port()
            return

        if len(self.buf) > 8192:
            self.buf.clear()
        while True:
            idx = self.buf.find(b'\n')
            if idx < 0:
                break
            raw = bytes(self.buf[:idx])
            del self.buf[:idx + 1]
            line = raw.decode('ascii', errors='ignore').strip()
            if not line:
                continue
            if line.startswith('#'):
                self.get_logger().info('ESP32: %s' % line[1:].strip())
                continue
            parsed = parse_imu_line(line)
            if parsed is None:
                self.n_bad += 1
                continue
            self.n_ok += 1
            self.publish_imu(*parsed)

    def publish_imu(self, t_us, v):
        stamp_ns = self.esp_stamp_ns(t_us)
        self.last_data_ns = self.get_clock().now().nanoseconds
        m = Imu()
        m.header.stamp = Time(nanoseconds=int(stamp_ns)).to_msg()
        m.header.frame_id = self.frame_id
        m.linear_acceleration.x = v[0] * self.a_scale
        m.linear_acceleration.y = v[1] * self.a_scale
        m.linear_acceleration.z = v[2] * self.a_scale
        m.angular_velocity.x = v[3] * self.g_scale
        m.angular_velocity.y = v[4] * self.g_scale
        m.angular_velocity.z = v[5] * self.g_scale
        m.orientation_covariance[0] = -1.0     # "no orientation in this message"
        self.pub.publish(m)

    # --------------------------------------------------------------- ROS -> ESP32
    def on_cmd(self, msg):
        if self.ser is None or len(msg.data) < 3:
            return
        line = format_servo_cmd(msg.data[0], msg.data[1], msg.data[2])
        try:
            self.ser.write(line.encode('ascii'))
        except (serial.SerialException, OSError, serial.SerialTimeoutException) as e:
            self.get_logger().warn('Serial write failed: %s' % e, throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_port()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
