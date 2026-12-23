import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


class MotorBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__('motor_bridge_node')

        self.declare_parameter('max_rpm', 3000.0)
        self.declare_parameter('max_linear_vel', 2.0)
        self.declare_parameter('max_angular_vel', 2.0)
        self.declare_parameter('time_constant_sec', 0.15)
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('noise_std_rpm', 5.0)

        self.max_rpm = float(self.get_parameter('max_rpm').value)
        self.max_lin = float(self.get_parameter('max_linear_vel').value)
        self.max_ang = float(self.get_parameter('max_angular_vel').value)
        self.tau = max(1e-3, float(self.get_parameter('time_constant_sec').value))
        self.rate_hz = max(1.0, float(self.get_parameter('control_rate_hz').value))
        self.noise_std = float(self.get_parameter('noise_std_rpm').value)
        self.dt = 1.0 / self.rate_hz

        self.target_rpms = [0.0, 0.0]
        self.actual_rpms = [0.0, 0.0]
        self.last_cmd_time = self.get_clock().now()
        self.timeout_sec = 0.5

        self.cmd_sub = self.create_subscription(
            Twist, 'cmd_vel', self.cmd_vel_callback, 10
        )
        self.target_pub = self.create_publisher(
            Float64MultiArray, 'motor_rpm_target', 10
        )
        self.telemetry_pub = self.create_publisher(
            Float64MultiArray, 'motor_rpm_telemetry', 10
        )
        self.timer = self.create_timer(self.dt, self.step_simulation)

    @staticmethod
    def clamp(val: float, low: float, high: float) -> float:
        return max(low, min(high, val))

    def cmd_vel_callback(self, msg: Twist) -> None:
        self.last_cmd_time = self.get_clock().now()
        surge = self.clamp(msg.linear.x / self.max_lin, -1.0, 1.0)
        yaw = self.clamp(msg.angular.z / self.max_ang, -1.0, 1.0)
        port_norm = self.clamp(surge - yaw, -1.0, 1.0)
        stbd_norm = self.clamp(surge + yaw, -1.0, 1.0)
        self.target_rpms = [port_norm * self.max_rpm, stbd_norm * self.max_rpm]

    def step_simulation(self) -> None:
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        targets = [0.0, 0.0] if elapsed > self.timeout_sec else list(self.target_rpms)
        alpha = 1.0 - math.exp(-self.dt / self.tau)
        for i in range(2):
            self.actual_rpms[i] += alpha * (targets[i] - self.actual_rpms[i])

        self.target_pub.publish(Float64MultiArray(data=targets))
        telem_data = [rpm + random.gauss(0.0, self.noise_std) for rpm in self.actual_rpms]
        self.telemetry_pub.publish(Float64MultiArray(data=telem_data))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MotorBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
