"""Calculate spacing, state and command metrics from a ROS 2 sqlite3 bag."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message


POSES = '/formation/poses'
STATE = '/formation/state'
EVENT = '/formation/trial_event'
COMMANDS = tuple(f'/robot{index}/cmd_vel' for index in range(1, 4))


def summary(bag, gap_target):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    wanted = {POSES, STATE, EVENT, *COMMANDS}
    types = {
        record.name: get_message(record.type)
        for record in reader.get_all_topics_and_types() if record.name in wanted
    }
    missing = {STATE, POSES, *COMMANDS} - types.keys()
    if missing:
        raise ValueError(f'Bag missing required topics {sorted(missing)}')

    commands = dict.fromkeys(COMMANDS)
    command_counts = Counter()
    moving_counts = Counter()
    states = Counter()
    events = {}
    last_nonzero = None
    pose_rows = 0
    squared_errors = [0.0, 0.0]
    minimum_gaps = [math.inf, math.inf]
    state = None
    last_bag_time = None
    last_zero = None
    first_fault = None
    saw_motion_at_or_after_fault = False
    zero_after_fault = {}
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if topic not in types:
            continue
        last_bag_time = timestamp
        msg = deserialize_message(data, types[topic])
        if topic == STATE:
            state = msg.data
            states[state] += 1
        elif topic == EVENT:
            events.setdefault(msg.data, timestamp)
            if msg.data in {'sensor_loss', 'obstacle', 'command_loss'} and first_fault is None:
                first_fault = timestamp
                saw_motion_at_or_after_fault = any(commands.values())
        elif topic in COMMANDS:
            moving = abs(msg.linear.x) > 1e-5 or abs(msg.angular.z) > 1e-5
            commands[topic] = moving
            command_counts[topic] += 1
            moving_counts[topic] += int(moving)
            if moving:
                saw_motion_at_or_after_fault |= first_fault is not None
                last_nonzero = timestamp
                last_zero = None
                zero_after_fault.pop(topic, None)
            else:
                if first_fault is not None:
                    zero_after_fault.setdefault(topic, timestamp)
                if last_zero is None and all(value is False for value in commands.values()):
                    last_zero = timestamp
        elif len(msg.poses) == 3 and state is not None:
            pose_rows += 1
            for index in range(2):
                left, right = (pose.position for pose in msg.poses[index:index + 2])
                distance = math.hypot(left.x - right.x, left.y - right.y)
                squared_errors[index] += (distance - gap_target) ** 2
                minimum_gaps[index] = min(minimum_gaps[index], distance)
    if not pose_rows or not states or not all(command_counts[name] for name in COMMANDS):
        raise ValueError('Bag did not contain usable formation poses, states and all base commands')

    fault_latency = None
    if first_fault is not None and saw_motion_at_or_after_fault and all(
        commands[name] is False and name in zero_after_fault for name in COMMANDS
    ):
        sustained_zero = max(zero_after_fault.values())
        fault_latency = (sustained_zero - first_fault) / 1e9
    return {
        'pose_samples': pose_rows,
        'center_distance_target_m': gap_target,
        'center_distance_rmse_m': [math.sqrt(value / pose_rows) for value in squared_errors],
        'minimum_center_distance_m': minimum_gaps,
        'state_samples': dict(states),
        'cmd_vel_samples': dict(command_counts),
        'nonzero_cmd_vel_samples': dict(moving_counts),
        'fault_to_last_sustained_zero_cmd_s': fault_latency,
        'seconds_all_cmd_vel_stayed_zero_at_end': (
            (last_bag_time - max(last_zero, last_nonzero or 0)) / 1e9 if last_zero else None
        ),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--gap', type=float, default=0.8)
    args = parser.parse_args()
    if not math.isfinite(args.gap) or args.gap <= 0.0:
        parser.error('--gap must be a positive finite distance')
    try:
        results = summary(args.bag, args.gap)
    except (ValueError, RuntimeError) as error:
        parser.error(str(error))
    report = json.dumps(results, indent=2, allow_nan=False)
    print(report)
    if args.output:
        args.output.write_text(report + '\n', encoding='utf-8')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
