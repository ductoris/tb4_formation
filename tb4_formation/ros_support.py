"""ROS transport and geometry shared by the coordinator and onboard guard."""

from math import atan2, isfinite, sqrt

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer


LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
RELIABLE_LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
STEADY = Clock(clock_type=ClockType.STEADY_TIME)


def steady_seconds():
    return STEADY.now().nanoseconds * 1e-9


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def fresh(message, received, now, ros_now, timeout, future=0.08):
    """Reject samples stale on either the receipt or source clock."""
    if message is None or not 0 <= now - received <= timeout:
        return False
    stamp = stamp_seconds(message.header.stamp)
    return stamp > 0 and -future <= ros_now - stamp <= timeout


def quaternion_values(q):
    values = (q.x, q.y, q.z, q.w)
    norm_squared = sum(value * value for value in values)
    if not isfinite(norm_squared) or abs(norm_squared - 1.0) > 0.01:
        raise ValueError("invalid quaternion")
    norm = sqrt(norm_squared)
    return tuple(value / norm for value in values)


def yaw(q):
    x, y, z, w = quaternion_values(q)
    return atan2(2.0 * (w*z + x*y), 1.0 - 2.0 * (y*y + z*z))


def planar_transform(transform):
    """Return the first two rows of a rigid transform for points in the XY plane."""
    x, y, z, w = quaternion_values(transform.rotation)
    t = transform.translation
    if not all(isfinite(value) for value in (t.x, t.y, t.z)):
        raise ValueError("invalid translation")
    return (
        (1 - 2*(y*y + z*z), 2*(x*y - z*w), t.x),
        (2*(x*y + z*w), 1 - 2*(x*x + z*z), t.y),
    )


class NamespaceTF:
    """Keep identical vendor TF frame IDs isolated by DDS topic namespace."""

    def __init__(self, node, prefix="", dynamic=True):
        self.buffer = Buffer()
        self.static_transforms = {}
        if dynamic:
            dynamic_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
            node.create_subscription(TFMessage, prefix + "tf", self.dynamic, dynamic_qos)
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(TFMessage, prefix + "tf_static", self.static, static_qos)

    def dynamic(self, message):
        for transform in message.transforms:
            self.buffer.set_transform(transform, "robot_tf")

    def static(self, message):
        for transform in message.transforms:
            self.static_transforms[transform.child_frame_id] = transform
            self.buffer.set_transform_static(transform, "robot_tf_static")

    def clear_dynamic(self):
        self.buffer.clear()
        for transform in self.static_transforms.values():
            self.buffer.set_transform_static(transform, "robot_tf_static")


def diagnostic(node, stamp, level, reason, values=()):
    status = DiagnosticStatus(
        level=level,
        name=node,
        message=reason,
        hardware_id=node,
        values=[KeyValue(key=key, value=str(value)) for key, value in values],
    )
    return DiagnosticArray(status=[status], header=header(stamp))


def header(stamp, frame=""):
    return Header(stamp=stamp, frame_id=frame)


def run_node(node_type, args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = node_type()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


class ClockMonitor:
    """Reject a stopped or rewound source clock even if stale samples arrive again."""

    def __init__(self):
        self.previous = 0.0
        self.last_progress = 0.0

    def check(self, now, source_now, timeout):
        jumped = source_now < self.previous
        if source_now > self.previous:
            self.last_progress = now
        if jumped:
            self.last_progress = 0.0
        self.previous = source_now
        return source_now > 0 and now - self.last_progress <= timeout, jumped
