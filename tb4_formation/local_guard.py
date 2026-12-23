"""Last velocity gate, intended to run on each TurtleBot 4 Raspberry Pi."""

from math import cos, isfinite, pi, sin
from uuid import uuid4

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist, TwistStamped
from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
from tf2_ros import TransformException

from .ros_support import (
    LATEST, RELIABLE_LATEST, STEADY, ClockMonitor, NamespaceTF, diagnostic, fresh,
    planar_transform, run_node, steady_seconds,
)


def scan_clearance(scan, rows, stop_radius, min_returns=0):
    """Return clear, obstructed, or invalid for the expanded base footprint."""
    if len(scan.ranges) < 32:
        return "BAD_SCAN"
    metadata = (scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
    if not all(isfinite(value) for value in metadata):
        return "BAD_SCAN"
    span = abs(scan.angle_increment) * (len(scan.ranges) - 1)
    if not 1.9*pi <= span <= 2.1*pi or not 0 <= scan.range_min < stop_radius < scan.range_max:
        return "BAD_SCAN"

    (xx, xy, tx), (yx, yy, ty) = rows
    radius2 = stop_radius**2
    valid = 0
    returns = 0
    for index, distance in enumerate(scan.ranges):
        if distance == float("-inf"):
            return "OBSTACLE"
        if distance == float("inf"):
            valid += 1
            continue
        if not isfinite(distance) or distance > scan.range_max:
            continue
        valid += 1
        returns += 1
        angle = scan.angle_min + index * scan.angle_increment
        x, y = max(0.0, distance) * cos(angle), max(0.0, distance) * sin(angle)
        px, py = xx*x + xy*y + tx, yx*x + yy*y + ty
        if px*px + py*py <= radius2:
            return "OBSTACLE"
    return "CLEAR" if valid >= 0.95 * len(scan.ranges) and returns >= min_returns else "BAD_SCAN"


class LocalGuard(Node):
    def __init__(self):
        super().__init__("local_guard")
        defaults = {
            "base_frame": "base_link",
            "command_timeout": 0.25,
            "sensor_timeout": 0.40,
            "hazard_timeout": 0.50,
            "require_hazards": True,
            "min_scan_returns": 3,
            "obstacle_clear_dwell": 0.50,
            "max_speed": 0.28,
            "max_angular_speed": 1.20,
            "footprint_radius": 0.22,
            "reaction_time": 0.49,
            "braking_deceleration": 0.60,
            "frequency": 30.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.settings = {name: self.get_parameter(name).value for name in defaults}
        for name, value in self.settings.items():
            if isinstance(value, float) and (not isfinite(value) or value <= 0):
                raise ValueError(f"{name} must be positive and finite")
        if self.settings["reaction_time"] < (
            self.settings["sensor_timeout"] + 1.0 / self.settings["frequency"]
        ):
            raise ValueError("reaction_time must include the sensor watchdog and one guard cycle")
        speed = self.settings["max_speed"]
        self.stop_radius = (
            self.settings["footprint_radius"] + speed * self.settings["reaction_time"]
            + speed**2 / (2 * self.settings["braking_deceleration"])
        )
        if self.settings["min_scan_returns"] < 0:
            raise ValueError("min_scan_returns must be nonnegative")
        self.enabled = True
        self.boot_id = uuid4().hex
        self.accept_nonzero = False
        self.pending_hazard = False
        self.fault = ""
        self.obstacle_seen = False
        self.clear_since = None
        self.was_moving = False
        self.clock_monitor = ClockMonitor()
        self.command = self.scan = self.hazards = (None, 0.0)
        self.tf = NamespaceTF(self, dynamic=False)
        self.output = self.create_publisher(Twist, "cmd_vel", RELIABLE_LATEST)
        self.status = self.create_publisher(DiagnosticArray, "formation/guard_status", RELIABLE_LATEST)
        self.create_subscription(TwistStamped, "formation/cmd_vel", self.on_command, LATEST)
        self.create_subscription(LaserScan, "scan", self.on_scan, LATEST)
        if self.settings["require_hazards"]:
            self.create_subscription(HazardDetectionVector, "hazard_detection", self.on_hazard, qos_profile_sensor_data)
        self.create_service(SetBool, "formation/local_enable", self.set_enabled)
        self.create_timer(1.0 / self.settings["frequency"], self.tick, clock=STEADY)

    def set_enabled(self, request, response):
        self.enabled = request.data
        self.accept_nonzero = False
        self.fault = ""
        self.was_moving = False
        self.command = (None, 0.0)
        self.output.publish(Twist())
        response.success = True
        response.message = "Local gate enabled" if self.enabled else "Local stop latched"
        return response

    def on_command(self, message):
        self.command = message, steady_seconds()

    def on_scan(self, message):
        self.scan = message, steady_seconds()

    def on_hazard(self, message):
        now = steady_seconds()
        self.hazards = message, now
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        if fresh(message, now, now, ros_now, self.settings["hazard_timeout"]):
            self.pending_hazard |= any(
                detection.type != HazardDetection.BACKUP_LIMIT for detection in message.detections
            )

    def assessment(self, now, ros_now):
        if not self.enabled:
            return DiagnosticStatus.ERROR, "LOCAL_STOP"
        if self.fault:
            return DiagnosticStatus.ERROR, self.fault
        if self.count_publishers("cmd_vel") != 1:
            return DiagnosticStatus.ERROR, "BASE_PUBLISHER_CONFLICT"
        if self.count_publishers("formation/cmd_vel") != 1:
            return DiagnosticStatus.ERROR, "COORDINATOR_PUBLISHER_MISSING_OR_CONFLICT"
        if not fresh(*self.command, now, ros_now, self.settings["command_timeout"]):
            return DiagnosticStatus.ERROR, "STALE_COMMAND"
        if self.command[0].header.frame_id != self.settings["base_frame"]:
            return DiagnosticStatus.ERROR, "COMMAND_FRAME_MISMATCH"
        command = self.command[0].twist
        axes = (command.linear.x, command.linear.y, command.linear.z,
                command.angular.x, command.angular.y, command.angular.z)
        if (not all(isfinite(value) for value in axes)
                or any(axes[index] != 0 for index in (1, 2, 3, 4))
                or command.linear.x < 0):
            return DiagnosticStatus.ERROR, "INVALID_COMMAND"
        if not self.accept_nonzero:
            if command.linear.x != 0.0 or command.angular.z != 0.0:
                return DiagnosticStatus.ERROR, "AWAITING_ZERO_AFTER_START"
            self.accept_nonzero = True

        if self.settings["require_hazards"]:
            if not fresh(*self.hazards, now, ros_now, self.settings["hazard_timeout"]):
                return DiagnosticStatus.ERROR, "STALE_HAZARD_DATA"
            active_hazard = any(detection.type != HazardDetection.BACKUP_LIMIT
                                for detection in self.hazards[0].detections)
            if self.pending_hazard or active_hazard:
                self.pending_hazard = False
                return DiagnosticStatus.ERROR, "CREATE3_HAZARD"
        if not fresh(*self.scan, now, ros_now, self.settings["sensor_timeout"]):
            return DiagnosticStatus.ERROR, "STALE_SCAN"
        scan = self.scan[0]
        base = self.settings["base_frame"]
        try:
            if scan.header.frame_id == base:
                rows = ((1, 0, 0), (0, 1, 0))
            else:
                transform = self.tf.buffer.lookup_transform(base, scan.header.frame_id, Time())
                rows = planar_transform(transform.transform)
        except (TransformException, ValueError):
            return DiagnosticStatus.ERROR, "SCAN_TF_MISSING"
        clearance = scan_clearance(
            scan, rows, self.stop_radius, self.settings["min_scan_returns"]
        )
        if clearance == "BAD_SCAN":
            return DiagnosticStatus.ERROR, clearance
        if clearance == "OBSTACLE":
            return DiagnosticStatus.WARN, clearance
        return DiagnosticStatus.OK, clearance

    def tick(self):
        stamp = self.get_clock().now()
        now = steady_seconds()
        ros_now = stamp.nanoseconds * 1e-9
        clock_ok, jumped = self.clock_monitor.check(now, ros_now, self.settings["command_timeout"])
        if jumped:
            self.accept_nonzero = False
            self.pending_hazard = False
            self.command = self.scan = self.hazards = (None, 0.0)
        if clock_ok:
            level, reason = self.assessment(now, ros_now)
        else:
            level, reason = DiagnosticStatus.ERROR, "CLOCK_STOPPED_OR_REWOUND"
        if level == DiagnosticStatus.ERROR and (self.was_moving or reason == "CREATE3_HAZARD"):
            self.fault = reason
        if level != DiagnosticStatus.OK:
            self.clear_since = None
        if level == DiagnosticStatus.WARN:
            self.obstacle_seen = True
        if level == DiagnosticStatus.OK and self.obstacle_seen:
            if self.clear_since is None:
                self.clear_since = now
            if now - self.clear_since < self.settings["obstacle_clear_dwell"]:
                level, reason = DiagnosticStatus.WARN, "OBSTACLE_CLEAR_DWELL"
            else:
                self.obstacle_seen = False

        output = Twist()
        if level == DiagnosticStatus.OK:
            requested = self.command[0].twist
            output.linear.x = min(requested.linear.x, self.settings["max_speed"])
            limit = self.settings["max_angular_speed"]
            angular = requested.angular.z
            if requested.linear.x > output.linear.x:
                angular *= output.linear.x / requested.linear.x
            output.angular.z = max(-limit, min(angular, limit))
        self.was_moving = output.linear.x != 0.0 or output.angular.z != 0.0
        self.output.publish(output)
        self.status.publish(diagnostic(
            self.get_fully_qualified_name(), stamp.to_msg(), level, reason,
            (("stop_radius_m", self.stop_radius), ("fault_latched", bool(self.fault)),
             ("boot_id", self.boot_id)),
        ))

    def destroy_node(self):
        if self.context.ok():
            self.output.publish(Twist())
        return super().destroy_node()


def main(args=None):
    run_node(LocalGuard, args)
