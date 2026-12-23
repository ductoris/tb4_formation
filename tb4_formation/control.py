"""ROS-independent convoy coordination and arc-length path tracking."""

from dataclasses import dataclass, fields
import math
from typing import Sequence


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _angle(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def distance(self, other: "Pose") -> float:
        return math.hypot(self.x - other.x, self.y - other.y)


@dataclass(frozen=True)
class Motion:
    linear: float = 0.0
    angular: float = 0.0


@dataclass(frozen=True)
class Observation:
    pose: Pose
    speed: float = 0.0
    ready: bool = True
    blocked: bool = False


@dataclass(frozen=True)
class Config:
    desired_gap: float = 0.80
    minimum_clearance: float = 0.49
    slow_clearance: float = 0.68
    path_spacing: float = 0.035
    path_length: float = 8.0
    lookahead: float = 0.22
    leader_max_speed: float = 0.28
    follower_max_speed: float = 0.35
    max_angular_speed: float = 1.20
    max_linear_acceleration: float = 0.50
    max_lateral_acceleration: float = 0.30
    gap_gain: float = 1.45
    gap_deadband: float = 0.035
    leader_slow_error: float = 0.10
    leader_wait_error: float = 0.24
    leader_resume_error: float = 0.16
    leader_min_scale: float = 0.20
    alignment_gap_error: float = 0.20
    alignment_lateral_error: float = 0.12
    alignment_yaw_error: float = 0.45
    localization_jump: float = 0.25
    localization_yaw_jump: float = 0.85
    max_cross_track: float = 0.43
    projection_forward: float = 0.27
    projection_back: float = 0.10

    def __post_init__(self) -> None:
        for field in fields(self):
            value = getattr(self, field.name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{field.name} must be positive and finite")
        if not self.minimum_clearance < self.slow_clearance < self.desired_gap:
            raise ValueError("Require minimum_clearance < slow_clearance < desired_gap")
        if not self.leader_slow_error < self.leader_resume_error < self.leader_wait_error:
            raise ValueError("Require leader_slow_error < leader_resume_error < leader_wait_error")
        if self.leader_min_scale > 1.0:
            raise ValueError("leader_min_scale must not exceed one")
        if self.path_length <= 2 * (self.desired_gap + self.leader_wait_error):
            raise ValueError("path_length must retain at least two extended formation gaps")
        if self.path_spacing >= self.lookahead or self.lookahead >= self.desired_gap:
            raise ValueError("Require path_spacing < lookahead < desired_gap")


@dataclass(frozen=True)
class Result:
    commands: tuple[Motion, Motion, Motion]
    state: str
    arc_gaps: tuple[float | None, float | None]
    cross_tracks: tuple[float | None, float | None]
    path: tuple[Pose, ...]
    reason: str = ""


@dataclass(frozen=True)
class _Sample:
    station: float
    pose: Pose


class _Path:
    def __init__(self, poses: Sequence[Pose], config: Config) -> None:
        self._config = config
        self._samples = [_Sample(0.0, poses[0])]
        for pose in poses[1:]:
            self._extend(pose)

    @property
    def end(self) -> float:
        return self._samples[-1].station

    @property
    def poses(self) -> tuple[Pose, ...]:
        return tuple(sample.pose for sample in self._samples)

    def _extend(self, pose: Pose) -> None:
        last = self._samples[-1]
        self._samples.append(_Sample(last.station + last.pose.distance(pose), pose))

    def observe(self, pose: Pose) -> None:
        if self._samples[-1].pose.distance(pose) >= self._config.path_spacing:
            self._extend(pose)
            earliest = self.end - self._config.path_length
            while len(self._samples) > 2 and self._samples[1].station < earliest:
                self._samples.pop(0)

    def project(self, pose: Pose, previous: float) -> tuple[float, float] | None:
        """Find the closest point inside a bounded interval around prior progress."""
        low = max(self._samples[0].station, previous - self._config.projection_back)
        high = min(self.end, previous + self._config.projection_forward)
        if low > high:
            return None
        best_distance = math.inf
        best_station = low
        for start, end in zip(self._samples, self._samples[1:]):
            if end.station < low or start.station > high:
                continue
            length = end.station - start.station
            dx = end.pose.x - start.pose.x
            dy = end.pose.y - start.pose.y
            along = ((pose.x - start.pose.x) * dx + (pose.y - start.pose.y) * dy) / length
            station = _clamp(start.station + along, low, high)
            station = _clamp(station, start.station, end.station)
            share = (station - start.station) / length
            distance = math.hypot(
                pose.x - (start.pose.x + share * dx),
                pose.y - (start.pose.y + share * dy),
            )
            if distance < best_distance:
                best_distance, best_station = distance, station
        return best_station, best_distance

    def at(self, station: float) -> Pose:
        if station <= self._samples[0].station:
            return self._samples[0].pose
        for start, end in zip(self._samples, self._samples[1:]):
            if station <= end.station:
                share = (station - start.station) / (end.station - start.station)
                return Pose(
                    start.pose.x + share * (end.pose.x - start.pose.x),
                    start.pose.y + share * (end.pose.y - start.pose.y),
                    math.atan2(end.pose.y - start.pose.y, end.pose.x - start.pose.x),
                )
        return self._samples[-1].pose


_STILL = (Motion(), Motion(), Motion())
_UNAVAILABLE = (None, None)


class FormationController:
    """Coordinate exactly three forward-only robots in one common planar frame.

    A caller supplies fresh observations and applies local stop gates independently.
    Every controller output is a request and can be reduced to zero downstream.
    """

    def __init__(self, config: Config = Config()) -> None:
        self.config = config
        self.reset()

    def reset(self) -> None:
        self._path: _Path | None = None
        self._stations = (0.0, 0.0)
        self._last_poses: tuple[Pose, ...] | None = None
        self._last_commands = _STILL
        self._leader_waiting = False
        self._fault = ""

    def _stop(self, state: str, reason: str) -> Result:
        self._last_commands = _STILL
        path = self._path.poses if self._path else ()
        return Result(_STILL, state, _UNAVAILABLE, _UNAVAILABLE, path, reason)

    def _fail(self, reason: str) -> Result:
        self._fault = reason
        return self._stop("FAULT", reason)

    def _aligned(self, poses: tuple[Pose, ...]) -> bool:
        cfg = self.config
        heading = poses[0].yaw
        forward, left = math.cos(heading), math.sin(heading)
        for front, back in zip(poses, poses[1:]):
            dx, dy = front.x - back.x, front.y - back.y
            if abs(dx * forward + dy * left - cfg.desired_gap) > cfg.alignment_gap_error:
                return False
            if abs(-dx * left + dy * forward) > cfg.alignment_lateral_error:
                return False
            if abs(_angle(back.yaw - heading)) > cfg.alignment_yaw_error:
                return False
        dx, dy = poses[0].x - poses[2].x, poses[0].y - poses[2].y
        return abs(-dx * left + dy * forward) <= cfg.alignment_lateral_error

    def _clearance_scale(self, clearance: float) -> float:
        cfg = self.config
        return _clamp(
            (clearance - cfg.minimum_clearance) / (cfg.slow_clearance - cfg.minimum_clearance),
            0.0,
            1.0,
        )

    def _leader(self, request: Motion, largest_error: float, poses: tuple[Pose, ...]) -> Motion:
        cfg = self.config
        wait_threshold = cfg.leader_resume_error if self._leader_waiting else cfg.leader_wait_error
        self._leader_waiting = largest_error >= wait_threshold
        if self._leader_waiting:
            return Motion()
        gap_scale = _clamp(
            (cfg.leader_wait_error - largest_error) / (cfg.leader_wait_error - cfg.leader_slow_error),
            cfg.leader_min_scale,
            1.0,
        )
        scale = gap_scale
        if request.linear > 0.0:
            leader = poses[0]
            facing_x, facing_y = math.cos(leader.yaw), math.sin(leader.yaw)
            for follower in poses[1:]:
                approaching = (follower.x - leader.x) * facing_x + (follower.y - leader.y) * facing_y
                if approaching > 0.0:
                    scale = min(scale, self._clearance_scale(leader.distance(follower)))
        if request.linear > cfg.leader_max_speed:
            scale = min(scale, cfg.leader_max_speed / request.linear)
        if abs(request.angular) > cfg.max_angular_speed:
            scale = min(scale, cfg.max_angular_speed / abs(request.angular))
        return Motion(request.linear * scale, request.angular * scale)

    def _follower(
        self,
        pose: Pose,
        path: _Path,
        station: float,
        predecessor_station: float,
        predecessor_speed: float,
        clearance: float,
    ) -> Motion:
        cfg = self.config
        gap = predecessor_station - station
        gap_error = gap - cfg.desired_gap
        if predecessor_speed <= 0.02 and gap_error <= cfg.gap_deadband:
            return Motion()
        if gap <= cfg.minimum_clearance + cfg.path_spacing:
            return Motion()
        carrot = path.at(min(station + cfg.lookahead, predecessor_station - cfg.minimum_clearance))
        dx, dy = carrot.x - pose.x, carrot.y - pose.y
        distance = math.hypot(dx, dy)
        if distance < 1e-6:
            return Motion()
        bearing = _angle(math.atan2(dy, dx) - pose.yaw)
        if abs(bearing) > 0.90:
            return Motion(0.0, _clamp(2.0 * bearing, -cfg.max_angular_speed, cfg.max_angular_speed))

        curvature = 2.0 * math.sin(bearing) / distance
        speed = _clamp(predecessor_speed + cfg.gap_gain * gap_error, 0.0, cfg.follower_max_speed)
        speed *= self._clearance_scale(clearance) * math.cos(bearing)
        if abs(curvature) > 1e-6:
            speed = min(
                speed,
                cfg.max_angular_speed / abs(curvature),
                math.sqrt(cfg.max_lateral_acceleration / abs(curvature)),
            )
        return Motion(speed, speed * curvature)

    def _limit_acceleration(self, commands: tuple[Motion, ...], dt: float) -> tuple[Motion, ...]:
        limit = self.config.max_linear_acceleration * dt
        limited = []
        for command, previous in zip(commands, self._last_commands):
            if command.linear <= previous.linear + limit:
                limited.append(command)
            else:
                speed = previous.linear + limit
                limited.append(Motion(speed, command.angular * speed / command.linear))
        return tuple(limited)

    def step(
        self,
        observations: Sequence[Observation | None],
        leader_request: Motion | None,
        dt: float,
        enabled: bool = True,
    ) -> Result:
        if not enabled:
            self.reset()
            return self._stop("DISARMED", "Operator disabled formation")
        if self._fault:
            return self._stop("FAULT", self._fault)
        if len(observations) != 3:
            raise ValueError("Provide exactly three observations in leader-to-tail order")
        if not math.isfinite(dt) or dt <= 0.0:
            return self._stop("WAITING_INPUT", "Invalid controller time step")
        if any(item is None or not item.ready for item in observations):
            return self._stop("WAITING_INPUT", "Robot localization or health is unavailable")
        items = tuple(item for item in observations if item is not None)
        poses = tuple(item.pose for item in items)
        if any(
            not all(math.isfinite(value) for value in (item.pose.x, item.pose.y, item.pose.yaw, item.speed))
            for item in items
        ):
            return self._fail("Invalid robot pose or velocity")
        cfg = self.config
        if any(
            poses[index].distance(other) <= cfg.minimum_clearance
            for index in range(2)
            for other in poses[index + 1:]
        ):
            return self._fail("Robots inside minimum center clearance")
        if self._last_poses and any(
            pose.distance(last) > cfg.localization_jump
            or abs(_angle(pose.yaw - last.yaw)) > cfg.localization_yaw_jump
            for pose, last in zip(poses, self._last_poses)
        ):
            return self._fail("Discontinuous robot localization")

        if self._path is None:
            if not self._aligned(poses):
                return self._stop("WAITING_ALIGNMENT", "Place all robots in a straight line at nominal spacing")
            self._path = _Path(poses[::-1], cfg)
            self._stations = (poses[2].distance(poses[1]), 0.0)
        self._last_poses = poses
        path = self._path
        path.observe(poses[0])

        projections = tuple(path.project(pose, station) for pose, station in zip(poses[1:], self._stations))
        if any(item is None or item[1] > cfg.max_cross_track for item in projections):
            return self._fail("Follower lost its local path segment")
        first, second = (item for item in projections if item is not None)
        self._stations = (first[0], second[0])
        gaps = (path.end - first[0], first[0] - second[0])
        if any(gap <= 0.0 for gap in gaps):
            return self._fail("Follower order reversed along the path")

        if any(item.blocked for item in items):
            return self._stop("BLOCKED", "Local obstacle or motion guard blocked a robot")
        if leader_request is None:
            return self._stop("WAITING_INPUT", "Leader request unavailable")
        if not math.isfinite(leader_request.linear) or not math.isfinite(leader_request.angular):
            return self._stop("WAITING_INPUT", "Invalid leader request")
        if leader_request.linear < 0.0:
            return self._stop("WAITING_INPUT", "Formation supports forward leader travel")

        command = self._leader(leader_request, max(gaps) - cfg.desired_gap, poses)
        commands = [command]
        for index in (1, 2):
            predecessor_station = path.end if index == 1 else first[0]
            # A predecessor that has been commanded to stop will coast briefly. Limit
            # feedforward to its current command to avoid chasing residual odometry.
            speed = min(max(0.0, items[index - 1].speed), commands[-1].linear)
            clearance = min(poses[index].distance(other) for other in poses[:index])
            commands.append(self._follower(poses[index], path, self._stations[index - 1], predecessor_station, speed, clearance))
        leader, follower1, follower2 = self._limit_acceleration(tuple(commands), dt)
        self._last_commands = (leader, follower1, follower2)
        state = "LEADER_WAIT" if self._leader_waiting else "TRACKING"
        return Result(self._last_commands, state, gaps, (first[1], second[1]), path.poses)
