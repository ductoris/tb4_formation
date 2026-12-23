import math
from dataclasses import replace

import pytest

from tb4_formation.control import Config, FormationController, Motion, Observation, Pose, _Path


def straight_observations(config: Config = Config()):
    return tuple(Observation(Pose(-index * config.desired_gap, 0.0, 0.0))
                 for index in range(3))


def assert_stopped(result):
    assert result.commands == (Motion(), Motion(), Motion())


@pytest.mark.parametrize("changes", [
    {"lookahead": 0.02},
    {"minimum_clearance": 0.77},
    {"leader_wait_error": 0.11},
    {"path_length": 1.2},
    {"path_spacing": float("nan")},
])
def test_rejects_invalid_config(changes):
    with pytest.raises(ValueError):
        Config(**changes)


def test_arming_requires_a_line():
    controller = FormationController()
    leader, first, second = straight_observations()
    result = controller.step(
        (leader, first, replace(second, pose=Pose(-1.6, 0.30, math.pi / 4))),
        Motion(0.20, 0.0),
        0.05,
    )
    assert result.state == "WAITING_ALIGNMENT"
    assert_stopped(result)
    assert result.path == ()


def test_first_command_honors_acceleration_and_preserves_curvature():
    config = Config()
    result = FormationController(config).step(
        straight_observations(), Motion(0.60, 0.84), 0.05
    )
    leader = result.commands[0]
    assert result.state == "TRACKING"
    assert leader.linear == pytest.approx(config.max_linear_acceleration * 0.05)
    assert leader.angular / leader.linear == pytest.approx(0.84 / 0.60)
    assert result.arc_gaps == pytest.approx((config.desired_gap, config.desired_gap))


@pytest.mark.parametrize(("leader_request", "dt"), [
    (None, 0.05),
    (Motion(-0.1, 0.0), 0.05),
    (Motion(float("nan"), 0.0), 0.05),
    (Motion(0.1, float("inf")), 0.05),
    (Motion(0.1, 0.0), 0.0),
])
def test_invalid_leader_input_requests_stop(leader_request, dt):
    result = FormationController().step(straight_observations(), leader_request, dt)
    assert result.state == "WAITING_INPUT"
    assert_stopped(result)


def test_invalid_pose_latches_fault_until_disarm():
    controller = FormationController()
    poses = straight_observations()
    request = Motion(0.2, 0.0)
    assert controller.step(poses, request, 0.05).commands[0].linear > 0
    bad_pose = replace(poses[1], pose=Pose(float("nan"), 0.0, 0.0))
    fault = controller.step((poses[0], bad_pose, poses[2]), request, 0.05)
    assert fault.state == "FAULT"
    assert_stopped(fault)
    assert controller.step(poses, request, 0.05).state == "FAULT"
    assert_stopped(controller.step(poses, request, 0.05, enabled=False))
    assert controller.step(poses, request, 0.05).state == "TRACKING"


def test_nonadjacent_clearance_stops_the_entire_fleet():
    controller = FormationController()
    poses = straight_observations()
    near_leader = replace(poses[2], pose=Pose(0.0, 0.40, 0.0))
    result = controller.step((*poses[:2], near_leader), Motion(0.2, 0.0), 0.05)
    assert result.state == "FAULT"
    assert "clearance" in result.reason.lower()
    assert_stopped(result)


@pytest.mark.parametrize(("previous", "expected_station"), [(0.0, 0.0), (3.95, 4.0)])
def test_path_projection_stays_in_the_prior_branch_at_a_crossing(previous, expected_station):
    path = _Path([Pose(0.0, 0.0, 0.0), Pose(1.0, 0.0, 0.0)], Config())
    for x, y in ((1.0, 1.0), (0.0, 1.0), (0.0, -1.0)):
        path.observe(Pose(x, y, 0.0))
    assert path.project(Pose(0.0, 0.0, 0.0), previous) == pytest.approx(
        (expected_station, 0.0)
    )
