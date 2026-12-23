"""Convert fleet poses and status into labels for RViz."""

import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseArray
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class FormationDisplay(Node):
    def __init__(self):
        super().__init__('formation_display')
        self.state = 'UNKNOWN'
        self.state_received = float('-inf')
        self.last_leader = None
        self.last_frame = 'map'
        self.names = tuple(self.declare_parameter(f'robot{index}', f'robot{index}').value
                           for index in range(1, 4))
        self.output = self.create_publisher(MarkerArray, '/formation/markers', 10)
        self.create_subscription(
            String, '/formation/state', self.on_state,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(PoseArray, '/formation/poses', self.on_poses, 10)
        self.create_timer(0.2, self.publish_state, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_state(self, msg):
        self.state = msg.data
        self.state_received = time.monotonic()

    def marker(self, marker_id, namespace, frame, text, x, y, z, color):
        marker = Marker()
        marker.header.frame_id = frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = z
        marker.pose.orientation.w = 1.0
        marker.scale.z = 0.18
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        marker.lifetime = Duration(sec=1)
        marker.text = text
        return marker

    def on_poses(self, msg):
        if len(msg.poses) != 3:
            return
        self.last_leader = msg.poses[0].position
        self.last_frame = msg.header.frame_id
        names = (f'{self.names[0]} · Leader', *(f'{name} · Follower' for name in self.names[1:]))
        self.output.publish(MarkerArray(markers=[
            self.marker(i, 'robots', self.last_frame, name, pose.position.x, pose.position.y,
                        0.30, (0.3, 0.95, 1.0))
            for i, (name, pose) in enumerate(zip(names, msg.poses))
        ]))

    def publish_state(self):
        state = self.state if time.monotonic() - self.state_received < 1.0 else 'NO FORMATION DATA'
        x = self.last_leader.x if self.last_leader else 0.0
        y = self.last_leader.y if self.last_leader else 0.0
        self.output.publish(MarkerArray(markers=[
            self.marker(0, 'state', self.last_frame, state, x, y, 0.60, (1.0, 0.78, 0.25)),
        ]))


def main():
    rclpy.init()
    node = FormationDisplay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
