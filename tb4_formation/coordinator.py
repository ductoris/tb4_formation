"""Laptop controller for one Leader and two Followers in a common map."""

from collections import deque
from dataclasses import fields, replace
from functools import partial
from math import cos, isfinite, sin

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import (
    Pose as PoseMsg, PoseArray, PoseStamped, PoseWithCovarianceStamped, Twist, TwistStamped,
)
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Empty, SetBool, Trigger
from tf2_ros import TransformException

from .control import Config, FormationController, Motion, Observation, Pose
from .ros_support import (
    LATEST, RELIABLE_LATEST, STEADY, ClockMonitor, NamespaceTF,
    diagnostic, fresh, header, run_node, stamp_seconds, steady_seconds, yaw,
)


class RobotInputs:
    def __init__(self, node, name, require_amcl):
        self.name = name
        self.topic = "/" + name + "/"
        self.tf = NamespaceTF(node, self.topic)
        self.odom = self.guard = self.amcl = (None, 0.0)
        self.guard_boot_id = ""
        self.update_client = None
        self.update_future = None
        self.last_update = 0.0
        for attribute, msg_type, suffix in (
            ("odom", Odometry, "odom"),
            ("guard", DiagnosticArray, "formation/guard_status"),
        ):
            node.create_subscription(msg_type, self.topic + suffix,
                                     partial(self.store, attribute), LATEST)
        if require_amcl:
            node.create_subscription(PoseWithCovarianceStamped, self.topic + "amcl_pose",
                                     partial(self.store, "amcl"), LATEST)
            self.update_client = node.create_client(Empty, self.topic + "request_nomotion_update")

    def store(self, attribute, message):
        setattr(self, attribute, (message, steady_seconds()))

    def refresh_amcl(self, now, period):
        if self.update_client is None or now - self.last_update < period:
            return
        if self.update_future is not None and not self.update_future.done():
            self.update_client.remove_pending_request(self.update_future)
            self.update_future.cancel()
        self.last_update = now
        if self.update_client.service_is_ready():
            self.update_future = self.update_client.call_async(Empty.Request())

    def clear(self):
        self.odom = self.guard = self.amcl = (None, 0.0)
        self.tf.clear_dynamic()


def pose_message(pose):
    message = PoseMsg()
    message.position.x = pose.x
    message.position.y = pose.y
    message.orientation.z = sin(pose.yaw / 2)
    message.orientation.w = cos(pose.yaw / 2)
    return message


class Coordinator(Node):
    def __init__(self):
        super().__init__("coordinator")
        defaults = {
            "robots": ["robot1", "robot2", "robot3"],
            "leader_mode": "teleop",
            "map_frame": "map",
            "base_frame": "base_link",
            "frequency": 20.0,
            "status_frequency": 5.0,
            "input_timeout": 0.45,
            "intent_timeout": 0.35,
            "pose_skew_limit": 0.18,
            "require_amcl": True,
            "amcl_timeout": 2.4,
            "amcl_update_period": 0.9,
            "amcl_max_xy_variance": 0.06,
            "amcl_max_yaw_variance": 0.16,
            "arm_max_measured_speed": 0.035,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.settings = {name: self.get_parameter(name).value for name in defaults}
        for name, value in self.settings.items():
            if isinstance(value, float) and (not isfinite(value) or value <= 0):
                raise ValueError(f"{name} must be positive and finite")
        mode = self.settings["leader_mode"]
        if mode not in ("teleop", "nav2"):
            raise ValueError("leader_mode must be teleop or nav2")
        robots = self.settings["robots"]
        if len(robots) != 3 or len(set(robots)) != 3 or any(
                not name or name.startswith("/") or name.endswith("/") for name in robots):
            raise ValueError("robots must contain three distinct relative namespaces in leader order")

        default_config = Config(leader_max_speed=0.22, follower_max_speed=0.28)
        config_overrides = {}
        for field in fields(default_config):
            parameter = self.declare_parameter("control." + field.name, getattr(default_config, field.name))
            config_overrides[field.name] = parameter.value
        self.controller = FormationController(Config(**config_overrides))
        self.robots = [RobotInputs(self, name, self.settings["require_amcl"]) for name in robots]
        self.outputs = [
            self.create_publisher(TwistStamped, robot.topic + "formation/cmd_vel", RELIABLE_LATEST)
            for robot in self.robots
        ]
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state = self.create_publisher(String, "/formation/state", latched)
        self.status = self.create_publisher(DiagnosticArray, "/formation/status", RELIABLE_LATEST)
        self.pose_array = self.create_publisher(PoseArray, "/formation/poses", RELIABLE_LATEST)
        self.leader_path = self.create_publisher(Path, "/formation/leader_path", RELIABLE_LATEST)
        self.trajectories = [deque(maxlen=600) for _ in robots]
        self.trajectory_outputs = [
            self.create_publisher(Path, robot.topic + "formation/trajectory", RELIABLE_LATEST)
            for robot in self.robots
        ]
        self.intent_topic = self.robots[0].topic + f"formation/{mode}_cmd_vel"
        self.create_subscription(Twist, self.intent_topic, self.on_intent, LATEST)
        self.create_service(SetBool, "/formation/arm", self.set_armed)
        self.create_service(Trigger, "/formation/resume", self.resume)
        self.armed = False
        self.fault = ""
        self.obstacle_latched = False
        self.intent = Motion()
        self.intent_received = 0.0
        self.clock_monitor = ClockMonitor()
        self.last_state = ""
        self.last_status = 0.0
        self.create_timer(1.0 / self.settings["frequency"], self.tick, clock=STEADY)

    def on_intent(self, message):
        linear = message.linear.x
        angular = message.angular.z
        unused_axes = (message.linear.y, message.linear.z, message.angular.x, message.angular.y)
        if not isfinite(linear) or not isfinite(angular) or any(value != 0.0 for value in unused_axes):
            self.intent = None
        else:
            self.intent = Motion(linear, angular)
        self.intent_received = steady_seconds()

    def read_robot(self, robot, now, ros_now):
        timeout = self.settings["input_timeout"]
        if not fresh(*robot.odom, now, ros_now, timeout):
            return None, "STALE_ODOM", 0.0
        odom = robot.odom[0].twist.twist
        if not isfinite(odom.linear.x) or not isfinite(odom.angular.z):
            return None, "INVALID_ODOM", 0.0
        if not fresh(*robot.guard, now, ros_now, timeout) or len(robot.guard[0].status) != 1:
            return None, "STALE_GUARD_STATUS", 0.0
        report = robot.guard[0].status[0]
        boot_id = next((item.value for item in report.values if item.key == "boot_id"), "")
        if not boot_id:
            return None, "MISSING_GUARD_BOOT_ID", 0.0
        if self.armed and boot_id != robot.guard_boot_id:
            return None, "LOCAL_GUARD_RESTARTED", 0.0
        robot.guard_boot_id = boot_id
        if report.level not in (DiagnosticStatus.OK, DiagnosticStatus.WARN):
            return None, report.message, 0.0

        map_frame = self.settings["map_frame"]
        if self.settings["require_amcl"]:
            if not fresh(*robot.amcl, now, ros_now, self.settings["amcl_timeout"]):
                return None, "STALE_AMCL", 0.0
            amcl = robot.amcl[0]
            covariance = amcl.pose.covariance
            if (amcl.header.frame_id != map_frame
                or not 0 <= covariance[0] <= self.settings["amcl_max_xy_variance"]
                or not 0 <= covariance[7] <= self.settings["amcl_max_xy_variance"]
                or not 0 <= covariance[35] <= self.settings["amcl_max_yaw_variance"]):
                return None, "UNCERTAIN_LOCALIZATION", 0.0

        try:
            transform = robot.tf.buffer.lookup_transform(map_frame, self.settings["base_frame"], Time())
            stamp = stamp_seconds(transform.header.stamp)
            if stamp <= 0 or not -0.08 <= ros_now - stamp <= timeout:
                return None, "STALE_MAP_TF", 0.0
            translation = transform.transform.translation
            pose = Pose(translation.x, translation.y, yaw(transform.transform.rotation))
            if not isfinite(pose.x) or not isfinite(pose.y):
                return None, "INVALID_MAP_TF", 0.0
        except (TransformException, ValueError):
            return None, "MISSING_MAP_TF", 0.0

        blocked = report.level == DiagnosticStatus.WARN
        return Observation(pose, odom.linear.x, blocked=blocked), report.message, stamp

    def observations(self, now, ros_now):
        readings = [self.read_robot(robot, now, ros_now) for robot in self.robots]
        observations, reasons, stamps = map(list, zip(*readings))
        fault = ""
        if None in observations:
            index = observations.index(None)
            fault = f"{self.robots[index].name}: {reasons[index]}"
        elif max(stamps) - min(stamps) > self.settings["pose_skew_limit"]:
            fault = "ROBOT_POSE_STAMP_SKEW"
        return observations, reasons, fault

    def stopped_and_clear(self):
        now = steady_seconds()
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.clock_monitor.last_progress > self.settings["intent_timeout"]:
            return "ROS clock is not progressing"
        observations, _, fault = self.observations(now, ros_now)
        if fault:
            return fault
        if any(observation.blocked for observation in observations):
            return "A local guard reports an obstacle or is waiting for a clear scan"
        speed_limit = self.settings["arm_max_measured_speed"]
        if any(abs(observation.speed) > speed_limit
               or abs(robot.odom[0].twist.twist.angular.z) > 0.10
               for observation, robot in zip(observations, self.robots)):
            return "Wait for all robots to stop"
        if self.count_publishers(self.intent_topic) > 1:
            return "Leader input has multiple publishers"
        return ""

    def resume(self, _request, response):
        if not self.armed or not self.obstacle_latched:
            response.message = "No obstacle stop to resume on an armed fleet"
            return response
        response.message = self.stopped_and_clear()
        if response.message:
            return response
        self.obstacle_latched = False
        self.intent = None
        self.intent_received = steady_seconds()
        response.success = True
        response.message = "Obstacle stop acknowledged. Fleet awaits the next leader command."
        return response

    def set_armed(self, request, response):
        if not request.data:
            self.armed = False
            self.fault = ""
            self.obstacle_latched = False
            self.controller.reset()
            self.publish_commands((Motion(),) * 3, self.get_clock().now().to_msg())
            response.success = True
            response.message = "Fleet disarmed"
            return response
        if self.armed:
            response.success = True
            response.message = "Fleet is already armed"
            return response
        if self.fault:
            response.message = "Disarm to acknowledge fault: " + self.fault
            return response
        response.message = self.stopped_and_clear()
        if response.message:
            return response

        self.controller.reset()
        self.intent = None
        self.intent_received = steady_seconds()
        self.armed = True
        for trajectory in self.trajectories:
            trajectory.clear()
        response.success = True
        response.message = "Fleet armed. Motion requires valid inputs and initial formation alignment."
        return response

    def publish_commands(self, commands, stamp):
        for publisher, command in zip(self.outputs, commands):
            twist = Twist()
            twist.linear.x = command.linear
            twist.angular.z = command.angular
            publisher.publish(TwistStamped(header=header(stamp, self.settings["base_frame"]), twist=twist))

    def publish_state(self, state, reason, readings, observations, result, requested, stamp):
        self.state.publish(String(data=state))
        level = DiagnosticStatus.OK
        if state in ("BLOCKED", "WAITING_INPUT", "WAITING_ALIGNMENT", "LEADER_WAIT"):
            level = DiagnosticStatus.WARN
        if state == "FAULT":
            level = DiagnosticStatus.ERROR
        values = [("state", state), ("armed", self.armed),
                  ("leader_linear_request", requested.linear if requested else "stale")]
        values.extend((robot.name, reading) for robot, reading in zip(self.robots, readings))
        values.extend((key, value) for key, value in zip(
            ("arc_gap_12", "arc_gap_23", "cross_track_2", "cross_track_3"),
            (*result.arc_gaps, *result.cross_tracks),
        ) if value is not None)
        self.status.publish(diagnostic("/formation", stamp, level, reason or state, values))

        output_header = header(stamp, self.settings["map_frame"])
        poses = [pose_message(obs.pose) for obs in observations] if None not in observations else []
        self.pose_array.publish(PoseArray(header=output_header, poses=poses))
        plan = [PoseStamped(header=output_header, pose=pose_message(pose)) for pose in result.path]
        self.leader_path.publish(Path(header=output_header, poses=plan))
        for path, publisher in zip(self.trajectories, self.trajectory_outputs):
            publisher.publish(Path(header=output_header, poses=list(path)))

    def tick(self):
        stamp = self.get_clock().now()
        now = steady_seconds()
        ros_now = stamp.nanoseconds * 1e-9
        previous = self.clock_monitor.previous
        clock_ok, jumped = self.clock_monitor.check(now, ros_now, self.settings["intent_timeout"])
        if jumped:
            for robot in self.robots:
                robot.clear()
            self.intent = Motion()
        for robot in self.robots:
            robot.refresh_amcl(now, self.settings["amcl_update_period"])

        observations, readings, fault = self.observations(now, ros_now)
        if not clock_ok:
            fault = "CLOCK_STOPPED_OR_REWOUND"
        if self.count_publishers(self.intent_topic) > 1:
            fault = "LEADER_INTENT_PUBLISHER_CONFLICT"

        requested = self.intent
        if requested != Motion() and now - self.intent_received > self.settings["intent_timeout"]:
            requested = None

        if self.armed and fault:
            self.fault = fault
            self.armed = False

        control_inputs = observations
        if self.armed:
            self.obstacle_latched |= any(observation.blocked for observation in observations)
            if self.obstacle_latched:
                control_inputs = [replace(observations[0], blocked=True), *observations[1:]]

        dt = max(0.001, min(0.10, ros_now - previous))
        result = self.controller.step(control_inputs, requested, dt, enabled=self.armed)
        state, reason = result.state, result.reason
        if self.armed and self.obstacle_latched and state != "FAULT":
            state = "BLOCKED"
            reason = "Obstacle stop latched. Clear the area and request /formation/resume."
        if state == "FAULT":
            self.fault = reason or state
            self.armed = False
        if self.fault:
            state, reason = "FAULT", self.fault
        elif not self.armed and fault:
            reason = fault
        self.publish_commands(result.commands, stamp.to_msg())

        if state != self.last_state or now - self.last_status >= 1.0 / self.settings["status_frequency"]:
            self.last_state, self.last_status = state, now
            stamp_msg = stamp.to_msg()
            if self.armed and None not in observations:
                trace_header = header(stamp_msg, self.settings["map_frame"])
                for path, observation in zip(self.trajectories, observations):
                    pose = pose_message(observation.pose)
                    if not path or (
                        (pose.position.x - path[-1].pose.position.x)**2
                        + (pose.position.y - path[-1].pose.position.y)**2 > 0.0004
                    ):
                        path.append(PoseStamped(header=trace_header, pose=pose))
            self.publish_state(state, reason, readings, observations, result, requested, stamp_msg)

    def destroy_node(self):
        if self.context.ok():
            self.publish_commands((Motion(),) * 3, self.get_clock().now().to_msg())
        return super().destroy_node()


def main(args=None):
    run_node(Coordinator, args)
