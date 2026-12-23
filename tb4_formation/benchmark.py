"""Seeded unicycle experiments for the formation controller."""
from __future__ import annotations

import argparse
import csv
import json
import math
import random
from dataclasses import asdict, dataclass, replace
from pathlib import Path

from .control import Config, FormationController, Motion, Observation, Pose

DT = 0.05
ROBOT_RADIUS = 0.19
BODY_DIAMETER = 2 * ROBOT_RADIUS
SOFTWARE_GAP_GATE = 0.18
SOFTWARE_TRACK_GATE = 0.12
SEEDS = (3, 7, 11)
BENCHMARK_CONFIG = Config(leader_max_speed=0.22, follower_max_speed=0.28)
TRACTION_START = 6.0
TRACTION_END = 13.0


def integrate(pose: Pose, motion: Motion, dt: float) -> Pose:
    turn = motion.angular * dt
    distance = motion.linear * dt
    if abs(turn) < 1e-9:
        return Pose(
            pose.x + distance * math.cos(pose.yaw),
            pose.y + distance * math.sin(pose.yaw),
            pose.yaw,
        )
    radius = distance / turn
    return Pose(
        pose.x + radius * (math.sin(pose.yaw + turn) - math.sin(pose.yaw)),
        pose.y + radius * (math.cos(pose.yaw) - math.cos(pose.yaw + turn)),
        math.atan2(math.sin(pose.yaw + turn), math.cos(pose.yaw + turn)),
    )


def distance(first: Pose, second: Pose) -> float:
    return math.hypot(first.x - second.x, first.y - second.y)


def approach(current: float, target: float, delta: float) -> float:
    return current + max(-delta, min(delta, target - current))


@dataclass
class Plant:
    pose: Pose
    motion: Motion = Motion()

    def update(self, target: Motion, traction: float = 1.0) -> None:
        forward = approach(self.motion.linear, min(target.linear, traction), 0.85 * DT)
        angular = approach(self.motion.angular, target.angular, 4.0 * DT)
        self.motion = Motion(forward, angular)
        self.pose = integrate(self.pose, self.motion, DT)


@dataclass(frozen=True)
class Segment:
    length: float
    curvature: float
    speed: float


class Route:
    """Independent reference geometry with analytic straight and circular segments."""

    def __init__(self, segments: tuple[Segment, ...]):
        self.segments = segments
        self.length = sum(segment.length for segment in segments)
        self.edges = []
        progress = 0.0
        pose = Pose(0.0, 0.0, 0.0)
        for segment in segments:
            self.edges.append((progress, pose, segment))
            progress += segment.length
            pose = integrate(pose, Motion(1.0, segment.curvature), segment.length)

    def at(self, progress: float) -> tuple[Pose, Segment]:
        for start, pose, segment in reversed(self.edges):
            if progress >= start or start == 0.0:
                return (
                    integrate(pose, Motion(1.0, segment.curvature), progress - start),
                    segment,
                )
        raise AssertionError("Routes require at least one segment")

    def project(self, pose: Pose) -> tuple[float, float]:
        best = (math.inf, 0.0)
        for start, initial, segment in self.edges:
            curvature = segment.curvature
            x = pose.x - initial.x
            y = pose.y - initial.y
            local_x = x * math.cos(initial.yaw) + y * math.sin(initial.yaw)
            local_y = -x * math.sin(initial.yaw) + y * math.cos(initial.yaw)
            if abs(curvature) > 1e-9:
                along = math.atan2(local_x * abs(curvature),
                                   (1.0 - local_y * curvature)) / abs(curvature)
            else:
                along = local_x
            minimum = -2.5 if start == 0.0 else 0.0
            along = max(minimum, min(along, segment.length))
            nearest = integrate(initial, Motion(1.0, curvature), along)
            candidate = (distance(nearest, pose), start + along)
            best = min(best, candidate)
        return best[1], best[0]

    def request(self, pose: Pose) -> Motion:
        progress, _ = self.project(pose)
        _, segment = self.at(progress + 0.015)
        if progress >= self.length - 0.025:
            return Motion()
        goal, _ = self.at(min(self.length, progress + 0.24))
        dx, dy = goal.x - pose.x, goal.y - pose.y
        lateral = -math.sin(pose.yaw) * dx + math.cos(pose.yaw) * dy
        speed = min(segment.speed, 1.4 * (self.length - progress))
        return Motion(speed, speed * 2.0 * lateral / max(dx * dx + dy * dy, 0.04))


STRAIGHT = (
    Segment(1.4, 0.0, 0.17),
    Segment(1.4, 0.0, 0.27),
    Segment(1.4, 0.0, 0.12),
    Segment(1.4, 0.0, 0.24),
)
TURNS = (
    Segment(1.6, 0.0, 0.24),
    Segment(math.pi * 0.35, 1.0 / 0.70, 0.19),
    Segment(0.6, 0.0, 0.23),
    Segment(math.pi * 0.35, -1.0 / 0.70, 0.19),
    Segment(2.55, 0.0, 0.26),
)
TIGHT = (
    Segment(1.65, 0.0, 0.23),
    Segment(math.pi * 0.275, 1.0 / 0.55, 0.16),
    Segment(1.18, 0.0, 0.21),
    Segment(math.pi * 0.275, 1.0 / 0.55, 0.16),
    Segment(2.55, 0.0, 0.24),
)
ROUTES = {"speed_steps": STRAIGHT, "s_turns": TURNS, "two_left_turns": TIGHT,
          "rear_traction": STRAIGHT, "obstacle": STRAIGHT, "stale_pose": STRAIGHT,
          "localization_jump": STRAIGHT, "leader_input_loss": STRAIGHT,
          "disarm": STRAIGHT}
NOMINAL = ("speed_steps", "s_turns", "two_left_turns")
FAULTS = ("obstacle", "stale_pose", "localization_jump", "leader_input_loss", "disarm")
FAULT_STATES = dict(zip(FAULTS, ("BLOCKED", "WAITING_INPUT", "FAULT", "WAITING_INPUT", "DISARMED")))


def direct_tracking(
    observations: tuple[Observation, ...], request: Motion, config: Config
) -> tuple[Motion, ...]:
    """Comparison controller with predecessor bearing and Euclidean distance feedback."""
    scale = min(1.0, config.leader_max_speed / request.linear) if request.linear > 0 else 1.0
    commands = [Motion(request.linear * scale, request.angular * scale)]
    for front, follower in zip(observations, observations[1:]):
        dx = front.pose.x - follower.pose.x
        dy = front.pose.y - follower.pose.y
        bearing = math.atan2(dy, dx) - follower.pose.yaw
        error = math.atan2(math.sin(bearing), math.cos(bearing))
        speed = max(0.0, min(config.follower_max_speed,
                             front.speed + 1.3 * (math.hypot(dx, dy) - config.desired_gap)))
        limit = config.max_angular_speed
        commands.append(Motion(speed * max(0.0, math.cos(error)),
                               max(-limit, min(limit, 2.4 * error))))
    return tuple(commands)


def rms(values: list[float]) -> float | None:
    return math.sqrt(sum(value * value for value in values) / len(values)) if values else None


def path_distance(pose: Pose, segments: list[tuple[float, ...]]) -> float:
    """Ground-truth point-to-polyline distance on the executed leader trail."""
    best_squared = math.inf
    for x, y, dx, dy, length_squared in segments:
        px, py = pose.x - x, pose.y - y
        u = max(0.0, min(1.0, (px * dx + py * dy) / length_squared))
        best_squared = min(best_squared, (px - u * dx) ** 2 + (py - u * dy) ** 2)
    return math.sqrt(best_squared)


def trial(
    scenario: str, seed: int, method: str, config: Config = BENCHMARK_CONFIG
) -> tuple[dict, list[dict]]:
    route = Route(ROUTES[scenario])
    rng = random.Random(seed)
    controller = FormationController(config)
    robots = [Plant(Pose(-index * config.desired_gap, 0.0, 0.0)) for index in range(3)]
    samples = []
    gap_errors = []
    track_errors = []
    route_errors = []
    turn_errors = []
    last_leader = robots[0].pose
    start = robots[-1].pose
    trail = [(start.x, start.y, -start.x, 0.0, start.x ** 2)]
    min_clearance = math.inf
    min_obstacle_clearance = math.inf
    fault_time = None
    fault_command_at = None
    fault_stationary_at = None
    first_fault_state = None
    moving_at_fault = False
    wait_time = 0.0
    first_wait = None
    resumed_after_wait = False
    max_gap_during_traction = 0.0
    completed = False
    wall = Pose(1.28, 0.0, 0.0)
    benchmark_end = 38.0 if scenario in FAULTS else 75.0
    for tick in range(round(benchmark_end / DT)):
        now = tick * DT
        projections = tuple(route.project(robot.pose) for robot in robots)
        lead_progress = projections[0][0]
        observations = tuple(
            Observation(
                Pose(robot.pose.x + rng.gauss(0.0, 0.002),
                     robot.pose.y + rng.gauss(0.0, 0.002),
                     robot.pose.yaw + rng.gauss(0.0, 0.005)),
                robot.motion.linear,
            )
            for robot in robots
        )
        request = route.request(robots[0].pose)
        enabled = True
        if scenario == "obstacle" and distance(robots[0].pose, wall) <= 0.44:
            observations = (replace(observations[0], blocked=True), *observations[1:])
            fault_time = now if fault_time is None else fault_time
        elif scenario in FAULTS and scenario != "obstacle" and now >= 5.0:
            fault_time = 5.0
            if scenario == "stale_pose":
                observations = (*observations[:2], None)
            elif scenario == "localization_jump":
                pose = observations[2].pose
                observations = (*observations[:2], replace(
                    observations[2], pose=Pose(pose.x, pose.y + 0.65, pose.yaw)
                ))
            elif scenario == "leader_input_loss":
                request = None
            elif scenario == "disarm":
                enabled = False

        if method == "direct":
            commands = direct_tracking(observations, request, config)
            state = "DIRECT"
            reason = ""
        else:
            result = controller.step(observations, request, DT, enabled=enabled)
            state = result.state
            commands = result.commands
            reason = result.reason

        if state == "LEADER_WAIT":
            if first_wait is None:
                first_wait = now
            wait_time += DT
        if wait_time > 0.0 and now >= TRACTION_END and commands[0].linear >= 0.05:
            resumed_after_wait = True
        zero_commands = all(abs(command.linear) < 1e-8 and abs(command.angular) < 1e-8
                            for command in commands)
        stationary = all(abs(robot.motion.linear) < 1e-8 and abs(robot.motion.angular) < 1e-8
                         for robot in robots)
        if fault_time is not None:
            if first_fault_state is None:
                first_fault_state = state
                moving_at_fault = all(robot.motion.linear > 0.05 for robot in robots)
            if zero_commands and fault_command_at is None:
                fault_command_at = now
            if stationary and fault_stationary_at is None:
                fault_stationary_at = now
        clearances = [distance(robots[i].pose, robots[j].pose) - BODY_DIAMETER
                      for i in range(3) for j in range(i + 1, 3)]
        min_clearance = min(min_clearance, *clearances)
        if scenario == "obstacle":
            min_obstacle_clearance = min(min_obstacle_clearance,
                                         *(distance(robot.pose, wall) - ROBOT_RADIUS - 0.08
                                           for robot in robots))
        gaps = [front[0] - rear[0] for front, rear in zip(projections, projections[1:])]
        rear_stalled = scenario == "rear_traction" and TRACTION_START <= now < TRACTION_END
        if rear_stalled:
            max_gap_during_traction = max(max_gap_during_traction, *gaps)
        leader_pose = robots[0].pose
        dx, dy = leader_pose.x - last_leader.x, leader_pose.y - last_leader.y
        length_squared = dx * dx + dy * dy
        if length_squared > 0.018 ** 2:
            trail.append((last_leader.x, last_leader.y, dx, dy, length_squared))
            last_leader = leader_pose
        if lead_progress >= 0.20 and fault_time is None:
            offsets = [path_distance(robot.pose, trail) for robot in robots[1:]]
            track_errors.extend(offsets)
            route_errors.extend(item[1] for item in projections[1:])
            gap_errors.extend(gap - config.desired_gap for gap in gaps)
            for (progress, _), offset in zip(projections[1:], offsets):
                _, segment = route.at(progress)
                if segment.curvature:
                    turn_errors.append(offset)
        sample = {"time_s": round(now, 3), "state": state, "reason": reason,
                  "fault": fault_time is not None,
                  "front_gap_m": gaps[0], "rear_gap_m": gaps[1]}
        for index, (robot, (progress, cross_track), command) in enumerate(
            zip(robots, projections, commands), start=1
        ):
            sample.update({f"x{index}_m": robot.pose.x, f"y{index}_m": robot.pose.y,
                           f"yaw{index}_rad": robot.pose.yaw, f"progress{index}_m": progress,
                           f"cross_track{index}_m": cross_track, f"v{index}_mps": robot.motion.linear,
                           f"w{index}_radps": robot.motion.angular,
                           f"cmd_v{index}_mps": command.linear,
                           f"cmd_w{index}_radps": command.angular})
        samples.append(sample)
        settled = all(abs(robot.motion.linear) <= 0.012 and abs(robot.motion.angular) <= 0.055
                      for robot in robots)
        if (lead_progress >= route.length - 0.035 and settled and
                all(abs(gap - config.desired_gap) < 0.25 for gap in gaps)):
            completed = True
            break
        if fault_time is not None and now >= fault_time + 1.5:
            break
        for index, (robot, command) in enumerate(zip(robots, commands)):
            traction = 0.0 if rear_stalled and index == 2 else 1.0
            robot.update(command, traction)
    summary = {
        "scenario": scenario,
        "method": method,
        "seed": seed,
        "leader_min_scale": config.leader_min_scale,
        "completed": completed,
        "run_s": round(now, 3),
        "leader_progress_m": lead_progress,
        "track_rmse_m": rms(track_errors),
        "reference_rmse_m": rms(route_errors),
        "turn_rmse_m": rms(turn_errors),
        "arc_gap_rmse_m": rms(gap_errors),
        "arc_gap_max_error_m": max(map(abs, gap_errors), default=None),
        "min_body_clearance_m": min_clearance,
        "min_obstacle_clearance_m": min_obstacle_clearance if scenario == "obstacle" else None,
        "first_fault_state": first_fault_state,
        "moving_at_fault": moving_at_fault if scenario in FAULTS else None,
        "fault_command_zero_s": round(fault_command_at - fault_time, 3)
        if fault_command_at is not None else None,
        "fault_motion_zero_s": round(fault_stationary_at - fault_time, 3)
        if fault_stationary_at is not None else None,
        "zero_commands_through_fault": all(
            not sample["fault"] or all(sample[f"cmd_v{i}_mps"] == sample[f"cmd_w{i}_radps"] == 0.0
                                      for i in (1, 2, 3))
            for sample in samples
        ) if fault_time is not None else None,
        "leader_wait_s": round(wait_time, 3),
        "wait_after_traction_loss_s": (
            round(first_wait - TRACTION_START, 3)
            if scenario == "rear_traction" and first_wait is not None else None
        ),
        "resumed_after_wait": resumed_after_wait if scenario == "rear_traction" else None,
        "max_arc_gap_during_traction_m": (
            max_gap_during_traction if scenario == "rear_traction" else None
        ),
    }
    return summary, samples


def passes(result: dict) -> bool | None:
    if result["method"] != "formation":
        return None
    if result["min_body_clearance_m"] < BENCHMARK_CONFIG.minimum_clearance - BODY_DIAMETER:
        return False
    scenario = result["scenario"]
    if scenario in FAULTS:
        return (
            result["moving_at_fault"]
            and result["first_fault_state"] == FAULT_STATES[scenario]
            and result["zero_commands_through_fault"]
            and result["fault_command_zero_s"] == 0.0
            and result["fault_motion_zero_s"] is not None
            and result["fault_motion_zero_s"] <= 0.55
            and (scenario != "obstacle" or result["min_obstacle_clearance_m"] > 0.05)
        )
    if scenario == "rear_traction":
        return (result["completed"] and result["leader_wait_s"] > 0.0
                and result["resumed_after_wait"])
    return (
        result["completed"]
        and result["arc_gap_rmse_m"] <= SOFTWARE_GAP_GATE
        and result["track_rmse_m"] <= SOFTWARE_TRACK_GATE
    )


def write_csv(path: Path, rows: list[dict]) -> None:
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path, help="directory for raw CSV and summary")
    parser.add_argument("--compare-min-scale", action="store_true",
                        help="repeat the rear stall with a near-zero leader slowdown floor")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    summaries = []
    for scenario in ROUTES:
        methods = ("formation", "direct") if scenario in NOMINAL else ("formation",)
        if args.compare_min_scale and scenario == "rear_traction":
            methods = (*methods, "near_zero_leader_scale")
        for method in methods:
            config = (replace(BENCHMARK_CONFIG, leader_min_scale=1e-6)
                      if method == "near_zero_leader_scale" else BENCHMARK_CONFIG)
            for seed in SEEDS:
                summary, samples = trial(scenario, seed, method, config)
                summary["passed"] = passes(summary)
                summaries.append(summary)
                write_csv(args.out / f"{scenario}-{method}-{seed}.csv", samples)
    write_csv(args.out / "summary.csv", summaries)
    (args.out / "summary.json").write_text(json.dumps(summaries, indent=2) + "\n", encoding="utf-8")
    (args.out / "controller_config.json").write_text(
        json.dumps(asdict(BENCHMARK_CONFIG), indent=2) + "\n", encoding="utf-8"
    )
    evaluated = [summary for summary in summaries if summary["passed"] is not None]
    for summary in evaluated:
        if not summary["passed"]:
            print(f'FAIL {summary["scenario"]} seed={summary["seed"]}: {summary}')
    passed = sum(summary["passed"] for summary in evaluated)
    comparisons = len(summaries) - len(evaluated)
    print(f"{passed}/{len(evaluated)} formation trials passed; {comparisons} comparison trials")
    return int(passed != len(evaluated))


if __name__ == "__main__":
    raise SystemExit(main())
