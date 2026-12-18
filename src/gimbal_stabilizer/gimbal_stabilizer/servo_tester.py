"""servo_tester: sweep ONE servo with a sine wave to check wiring and the `sign` parameters.

    ros2 run gimbal_stabilizer servo_tester --ros-args -p axis:=0 -p amplitude:=25.0

axis: 0 = roll, 1 = pitch, 2 = yaw.  Do NOT run it together with gimbal_controller
(both publish /servo_cmd).  Watch /gimbal/attitude from the estimator while it moves:
if a servo angle INCREASE makes the measured angle increase -> sign = +1, otherwise -1.
"""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class ServoTester(Node):
    def __init__(self):
        super().__init__('servo_tester')
        self.declare_parameter('axis', 0)
        self.declare_parameter('amplitude', 25.0)
        self.declare_parameter('period', 4.0)
        self.declare_parameter('center', 90.0)
        self.pub = self.create_publisher(Float32MultiArray, '/servo_cmd', 10)
        self.t0 = self.get_clock().now()
        self.create_timer(0.02, self.tick)
        self.get_logger().info('Sweeping axis %d (0=roll,1=pitch,2=yaw)' % self.get_parameter('axis').value)

    def tick(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        c = float(self.get_parameter('center').value)
        cmd = [c, c, c]
        ax = int(self.get_parameter('axis').value)
        cmd[ax] = c + float(self.get_parameter('amplitude').value) * math.sin(
            2.0 * math.pi * t / float(self.get_parameter('period').value))
        self.pub.publish(Float32MultiArray(data=cmd))


def main(args=None):
    rclpy.init(args=args)
    node = ServoTester()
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
