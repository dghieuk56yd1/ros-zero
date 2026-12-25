"""Stands between whoever drives (Nav2, keyboard) and the wheels:  cmd_vel_in + scan -> cmd_vel."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool

from my_robot.gate_logic import clearance, limit_twist, speed_limit

# name: (default, smallest, largest, meaning)
PARAMETERS = {
    "half_width": (0.16, 0.0, 1.0, "half width of the corridor to keep clear [m]"),
    "margin": (0.20, 0.0, 2.0, "gap left between the LiDAR and the obstacle [m]"),
    "reaction": (0.35, 0.0, 2.0, "time from obstacle to brakes [s]"),
    "decel": (0.5, 0.05, 5.0, "braking deceleration of the robot [m/s^2]"),
    "timeout": (0.5, 0.05, 5.0, "older commands and scans are not trusted [s]"),
}


class SafetyGate(Node):
    # --8<-- [start:init]
    def __init__(self):
        super().__init__("safety_gate")
        self.declare_all_parameters()
        self.cmd, self.cmd_time = Twist(), -math.inf
        self.distance, self.scan_time = 0.0, -math.inf
        self.held, self.state = False, ""

        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, "cmd_vel_in", self.on_cmd, latest)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, "cmd_vel", 1)
        self.create_service(SetBool, "~/hold", self.on_hold)
        self.create_timer(0.05, self.on_timer)
    # --8<-- [end:init]

    # --8<-- [start:callbacks]
    def on_cmd(self, msg):
        self.cmd, self.cmd_time = msg, time.monotonic()     # store and leave

    def on_scan(self, msg):
        self.distance = clearance(msg.ranges, msg.angle_min, msg.angle_increment,
                                  msg.range_min, msg.range_max, self.p["half_width"])
        self.scan_time = time.monotonic()

    def on_timer(self):
        now, out = time.monotonic(), Twist()                # out is a stop until proven otherwise
        if self.held:
            state = "held by the operator"
        elif now - self.cmd_time > self.p["timeout"]:
            state = "no fresh command"
        elif now - self.scan_time > self.p["timeout"]:
            state = "no fresh scan"
        else:
            v_max = speed_limit(self.distance, self.p["margin"], self.p["reaction"], self.p["decel"])
            out.linear.x, out.angular.z = limit_twist(self.cmd.linear.x, self.cmd.angular.z, v_max)
            state = "driving" if out.linear.x == self.cmd.linear.x else "slowed by an obstacle"
        self.pub.publish(out)
        if state != self.state:                             # one line per change, not 20 per second
            self.get_logger().info(state)
            self.state = state
    # --8<-- [end:callbacks]

    # --8<-- [start:hold]
    def on_hold(self, request, response):
        self.held = request.data
        response.success, response.message = True, "stopped" if self.held else "released"
        return response
    # --8<-- [end:hold]

    # --8<-- [start:parameters]
    def declare_all_parameters(self):
        self.p = {}
        for name, (default, low, high, text) in PARAMETERS.items():
            limits = [FloatingPointRange(from_value=low, to_value=high)]
            about = ParameterDescriptor(description=text, floating_point_range=limits)
            self.p[name] = self.declare_parameter(name, default, about).value
        self.add_on_set_parameters_callback(self.on_parameters)

    def on_parameters(self, changes):
        new = {**self.p, **{c.name: c.value for c in changes if c.name in self.p}}
        if new["decel"] * new["reaction"] > 1.0:            # a rule that needs two values at once
            return SetParametersResult(successful=False, reason="decel * reaction must stay below 1 m/s")
        self.p = new
        return SetParametersResult(successful=True)
    # --8<-- [end:parameters]


def main():
    rclpy.init()
    node = SafetyGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
