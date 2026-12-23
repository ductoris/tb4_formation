import math

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("irobot_create_msgs.msg")

from geometry_msgs.msg import Transform, TwistStamped
from sensor_msgs.msg import LaserScan

from tb4_formation.local_guard import scan_clearance
from tb4_formation.ros_support import ClockMonitor, fresh, planar_transform


IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0))


def scan():
    return LaserScan(
        angle_min=-math.pi,
        angle_max=math.pi,
        angle_increment=math.pi / 180,
        range_min=0.10,
        range_max=10.0,
        ranges=[float("inf")] * 361,
    )


@pytest.mark.parametrize("ray", [0, 90, 180, 270, 360])
def test_guard_sees_obstacles_around_robot(ray):
    frame = scan()
    frame.ranges[ray] = 0.26
    assert scan_clearance(frame, IDENTITY, 0.40) == "OBSTACLE"


def test_guard_stops_on_a_single_too_close_rep117_return():
    frame = scan()
    frame.ranges[90] = 2.0
    frame.ranges[180] = 2.0
    frame.ranges[270] = 2.0
    assert scan_clearance(frame, IDENTITY, 0.40, min_returns=3) == "CLEAR"
    frame.ranges[135] = -math.inf
    assert scan_clearance(frame, IDENTITY, 0.40, min_returns=3) == "OBSTACLE"


def test_guard_requires_finite_returns_for_the_hardware_profile():
    assert scan_clearance(scan(), IDENTITY, 0.40, min_returns=3) == "BAD_SCAN"


def test_guard_uses_lidar_extrinsics():
    frame = scan()
    frame.ranges[0] = 0.32
    transform = Transform()
    transform.rotation.w = math.sqrt(0.5)
    transform.rotation.z = math.sqrt(0.5)
    transform.translation.y = 0.12
    rows = planar_transform(transform)
    assert scan_clearance(frame, IDENTITY, 0.30) == "CLEAR"
    assert scan_clearance(frame, rows, 0.30) == "OBSTACLE"


@pytest.mark.parametrize("malformed", ["too_few", "blind_arc", "nan_ranges", "nan_angle"])
def test_guard_rejects_malformed_scan(malformed):
    frame = scan()
    if malformed == "too_few":
        frame.ranges = frame.ranges[:20]
    elif malformed == "blind_arc":
        frame.angle_increment = math.pi / 360
    elif malformed == "nan_ranges":
        frame.ranges = [float("nan")] * 30 + list(frame.ranges[30:])
    else:
        frame.angle_min = float("nan")
    assert scan_clearance(frame, IDENTITY, 0.40) == "BAD_SCAN"


@pytest.mark.parametrize(("received", "source_time", "expected"), [
    (1.90, 10.1, True),
    (1.70, 10.1, False),
    (2.05, 10.1, False),
    (1.90, 9.8, False),
    (1.90, 10.4, False),
    (1.90, 0.0, False),
])
def test_message_freshness_uses_receipt_clock_and_source_clock(received, source_time, expected):
    msg = TwistStamped()
    msg.header.stamp.sec = int(source_time)
    msg.header.stamp.nanosec = round((source_time - int(source_time)) * 1e9)
    assert fresh(msg, received, 2.0, 10.2, 0.25) is expected


def test_paused_or_rewound_clock_is_unhealthy():
    clock = ClockMonitor()
    assert clock.check(1.0, 10.0, 0.25) == (True, False)
    assert clock.check(1.3, 10.0, 0.25) == (False, False)
    assert clock.check(1.4, 9.0, 0.25) == (False, True)
    assert clock.check(1.5, 9.1, 0.25) == (True, False)
