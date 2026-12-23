"""Exercise the ROS graph with three simulated differential-drive plants."""

import argparse
import json
import math
import os
from pathlib import Path
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from irobot_create_msgs.msg import HazardDetectionVector
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage


class GraphTrial(Node):
    """Publish simulated sensor streams and consume only guarded base commands."""

    def __init__(self, scenario):
        super().__init__('formation_graph_trial')
        self.scenario = scenario
        self.positions = [[0.0, 0.0, 0.0], [-0.8, 0.0, 0.0], [-1.6, 0.0, 0.0]]
        self.commands = [(0.0, 0.0, -math.inf)] * 3
        self.robots = []
        for index in range(3):
            namespace = f'/robot{index + 1}'
            self.create_subscription(Twist, f'{namespace}/cmd_vel',
                                     lambda msg, i=index: self.receive(i, msg), 10)
            self.robots.append((
                self.create_publisher(Odometry, f'{namespace}/odom', qos_profile_sensor_data),
                self.create_publisher(TFMessage, f'{namespace}/tf', 10),
                self.create_publisher(LaserScan, f'{namespace}/scan', qos_profile_sensor_data),
                self.create_publisher(HazardDetectionVector, f'{namespace}/hazard_detection',
                                      qos_profile_sensor_data),
            ))
        self.teleop = self.create_publisher(Twist, '/robot1/formation/teleop_cmd_vel', 10)
        self.relay = None
        if scenario == 'command_loss':
            self.relay = self.create_publisher(TwistStamped, '/robot2/formation/cmd_vel', 10)
            self.create_subscription(TwistStamped, '/trial/robot2_coordinator_cmd',
                                     self.relay_command, 10)
        self.events = self.create_publisher(String, '/formation/trial_event', 10)
        self.create_subscription(String, '/formation/state', self.read_state, 10)
        self.guard_reasons = set()
        self.create_subscription(DiagnosticArray, '/robot2/formation/guard_status',
                                 self.read_guard, 10)
        self.arm = self.create_client(SetBool, '/formation/arm')
        self.arm_future = None
        self.started = time.monotonic()
        self.last_update = self.started
        self.armed_at = None
        self.fault_at = None
        self.stopped_at = None
        self.moving_at_fault = False
        self.state = ''
        self.final_state = ''
        self.phase = ''
        self.max_speed = [0.0] * 3
        self.min_gap = math.inf
        self.done = False
        self.create_timer(0.05, self.update)

    def receive(self, index, msg):
        self.commands[index] = (msg.linear.x, msg.angular.z, time.monotonic())

    def relay_command(self, msg):
        if self.fault_at is None:
            self.relay.publish(msg)

    def read_guard(self, msg):
        if self.fault_at is not None and msg.status:
            self.guard_reasons.add(msg.status[0].message)

    def read_state(self, msg):
        self.state = msg.data

    def set_phase(self, phase):
        if phase != self.phase:
            self.phase = phase
            self.events.publish(String(data=phase))

    def publish_sensors(self, index, linear, angular, blocked):
        odom_pub, tf_pub, scan_pub, hazard_pub = self.robots[index]
        stamp = self.get_clock().now().to_msg()
        x, y, yaw = self.positions[index]
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = math.sin(yaw / 2)
        odom.pose.pose.orientation.w = math.cos(yaw / 2)
        odom.twist.twist.linear.x = linear
        odom.twist.twist.angular.z = angular
        odom_pub.publish(odom)
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation = odom.pose.pose.orientation
        tf_pub.publish(TFMessage(transforms=[transform]))
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'base_link'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = math.pi / 90
        scan.range_min = 0.05
        scan.range_max = 8.0
        scan.scan_time = 0.05
        ranges = [5.0] * 181
        if blocked:
            ranges[85:96] = [0.16] * 11
        scan.ranges = ranges
        scan_pub.publish(scan)
        hazard = HazardDetectionVector()
        hazard.header.stamp = stamp
        hazard_pub.publish(hazard)

    def update(self):
        if self.done:
            return
        now = time.monotonic()
        dt = min(0.1, now - self.last_update)
        self.last_update = now
        if self.armed_at is None and now - self.started > 3:
            if self.arm_future is not None and self.arm_future.done():
                response = self.arm_future.result()
                self.arm_future = None
                if response and response.success:
                    self.armed_at = now
            if self.arm_future is None and self.armed_at is None and self.arm.service_is_ready():
                request = SetBool.Request()
                request.data = True
                self.arm_future = self.arm.call_async(request)
        elapsed = 0.0 if self.armed_at is None else now - self.armed_at
        fault = self.scenario != 'nominal' and elapsed >= 13.0
        if fault and self.fault_at is None:
            self.fault_at = now
            linear, angular, received = self.commands[1]
            self.moving_at_fault = now - received <= 0.1 and (abs(linear) > 0.05 or abs(angular) > 0.1)
        phase = 'warmup' if self.armed_at is None else 'drive'
        if fault:
            phase = self.scenario
        elif elapsed >= 18.0:
            phase = 'leader_stop'
        self.set_phase(phase)

        actuator_commands = []
        for index, (linear, angular, received) in enumerate(self.commands):
            if now - received > 0.5:  # Simulated base watchdog, independent of the ROS guard.
                linear = angular = 0.0
            actuator_commands.append((linear, angular))
            x, y, yaw = self.positions[index]
            midpoint = yaw + angular * dt / 2.0
            self.positions[index] = [
                x + linear * dt * math.cos(midpoint),
                y + linear * dt * math.sin(midpoint),
                math.remainder(yaw + angular * dt, math.tau),
            ]
            self.max_speed[index] = max(self.max_speed[index], abs(linear))
            if not (fault and self.scenario == 'sensor_loss' and index == 1):
                self.publish_sensors(index, linear, angular,
                                     fault and self.scenario == 'obstacle' and index == 1)

        for index, previous in enumerate(self.positions[:-1]):
            for following in self.positions[index + 1:]:
                self.min_gap = min(self.min_gap, math.dist(previous[:2], following[:2]))
        quiet = all(abs(linear) < 1e-5 and abs(angular) < 1e-5
                    for linear, angular in actuator_commands)
        measuring_stop = fault or elapsed >= 18.0
        if measuring_stop and quiet and self.stopped_at is None:
            self.stopped_at = now
        if measuring_stop and not quiet:
            self.stopped_at = None

        request = Twist()
        if self.armed_at is not None and elapsed < 18.0:
            request.linear.x = 0.18
            request.angular.z = 0.26 if 6.0 <= elapsed < 12.0 else 0.0
        self.teleop.publish(request)
        if (fault and now - self.fault_at >= 3.0) or elapsed >= 23.0:
            self.final_state = self.state
            # Leave the fleet disarmed so another trial can be started explicitly.
            self.arm.call_async(SetBool.Request(data=False))
            self.done = True
        if self.armed_at is None and now - self.started > 18:
            self.final_state = self.state
            self.done = True

    def result(self):
        moved = all(speed >= 0.06 for speed in self.max_speed)
        stop_latency = None
        if self.fault_at is not None and self.stopped_at is not None:
            stop_latency = self.stopped_at - self.fault_at
        expected_reasons = {
            'obstacle': {'OBSTACLE'},
            'sensor_loss': {'STALE_SCAN', 'STALE_HAZARD_DATA'},
            'command_loss': {'STALE_COMMAND'},
        }
        valid_stop = self.stopped_at is not None and self.last_update - self.stopped_at >= 1.0
        expected_state = 'BLOCKED' if self.scenario == 'obstacle' else 'FAULT'
        fault_passed = (
            self.moving_at_fault and stop_latency is not None and stop_latency <= 1.0
            and self.final_state == expected_state
            and bool(self.guard_reasons & expected_reasons.get(self.scenario, set()))
        )
        return {
            'scenario': self.scenario,
            'armed': self.armed_at is not None,
            'final_state': self.final_state,
            'max_speed_mps': self.max_speed,
            'min_pairwise_center_distance_m': self.min_gap if math.isfinite(self.min_gap) else None,
            'fault_to_sustained_zero_s': stop_latency,
            'robot2_moving_at_fault': self.moving_at_fault if self.fault_at else None,
            'robot2_guard_reasons_after_fault': sorted(self.guard_reasons),
            'passed': self.done and moved and self.min_gap > 0.49 and valid_stop and (
                self.final_state == 'TRACKING' if self.scenario == 'nominal' else fault_passed
            ),
        }


def main():
    arguments = argparse.ArgumentParser(description=__doc__)
    arguments.add_argument('scenario', choices=['nominal', 'obstacle', 'sensor_loss', 'command_loss'])
    arguments.add_argument('--output', type=Path)
    args = arguments.parse_args()
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '73':
        arguments.error('the simulated graph requires ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID=73')
    rclpy.init(args=[])
    trial = GraphTrial(args.scenario)
    try:
        while rclpy.ok() and not trial.done:
            rclpy.spin_once(trial, timeout_sec=0.1)
        if trial.done and rclpy.ok():
            for _ in range(5):
                rclpy.spin_once(trial, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        trial.destroy_node()
        rclpy.try_shutdown()
    result = trial.result()
    report = json.dumps(result, indent=2, allow_nan=False)
    print(report)
    if args.output:
        args.output.write_text(report + '\n', encoding='utf-8')
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
