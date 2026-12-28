"""Startup check of a ROS 2 replay of an adapted bag. Run inside the Kilted container.

Usage: python3 tools/start_check_ros2.py BAG RUN_DIR
  writes RUN_DIR/start_check.json; exit 0 = nominal, 1 = startup failure,
  2 = the check cannot be made (usage, unreadable bag, unusable LiDAR input)
Expected values come from the bag's LiDAR headers only:
  outputs       = one /Odometry per scan from FIRST_OUTPUT_SCAN on, stamped header + END_OFFSET_NS,
                  in order, none missing, extra or duplicated
  mat_pre.txt   = one line per output
  subscriptions = `ros2 node info` lists the LiDAR, IMU and /clock topics,
                  optionally /parameter_events and /tf_static, nothing else
"""
import json
import sys
from collections import Counter
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

LIDAR_TOPIC = '/husky/lidar/points'   # common.lid_topic in config/husky_sim.yaml
IMU_TOPIC = '/husky/imu/data'         # common.imu_topic
INPUTS = {LIDAR_TOPIC, IMU_TOPIC, '/clock'}
ALLOWED = INPUTS | {'/parameter_events', '/tf_static'}   # /tf_static: until the extrinsic is known
# Validated only for variant-A bags from tools/adapt_sim_bag.py (simulated VLP-16 at 10 Hz,
# IMU at 200 Hz) with config/husky_sim.yaml (P0.5 0.5.7 and 2.4); other inputs need new values.
FIRST_OUTPUT_SCAN = 3   # scan 0 is skipped, scan 1 initialises the IMU, scan 2 builds the map
END_OFFSET_NS = 1000    # [ns] variant A: lidar_end_time = scan header + 1 us


class BagError(Exception):
    """A bag that cannot be opened or read."""


def fail(message):
    """The check cannot be made: one error line, exit 2."""
    print(f'start_check_ros2: {message}', file=sys.stderr)
    sys.exit(2)


def header_stamps(bag, topic):
    """Header stamps [ns] on topic in bag order; None if the bag has no such topic."""
    try:
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions('', ''))
        types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        if topic not in types:
            return None
        listed = {t.topic_metadata.name: t.message_count
                  for t in reader.get_metadata().topics_with_message_count}
        reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
        stamps = []
        while reader.has_next():
            _, data, _ = reader.read_next()
            msg = deserialize_message(data, get_message(types[topic]))
            stamps.append(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
    except Exception as e:   # rosbag2_py raises several unrelated exception types
        raise BagError(f'{bag}: {type(e).__name__}: {e}') from e
    if len(stamps) != listed.get(topic, 0):   # a damaged file is read short without an error
        raise BagError(f'{bag}: read {len(stamps)} of the {listed.get(topic, 0)} {topic} '
                       'messages listed in its metadata')
    return stamps


def expected_stamps(bag):
    """Expected /Odometry stamps [ns] from the bag's LiDAR headers; exit 2 if unusable."""
    try:
        headers = header_stamps(bag, LIDAR_TOPIC)
    except BagError as e:
        fail(f'cannot read the input bag {e}')
    if headers is None:
        fail(f'input bag {bag} has no topic {LIDAR_TOPIC}')
    if len(headers) <= FIRST_OUTPUT_SCAN:
        fail(f'input bag {bag} has {len(headers)} LiDAR scans, '
             f'at least {FIRST_OUTPUT_SCAN + 1} are needed')
    if any(b <= a for a, b in zip(headers, headers[1:])):
        fail(f'input bag {bag}: LiDAR header stamps are not strictly increasing')
    return [s + END_OFFSET_NS for s in headers[FIRST_OUTPUT_SCAN:]]


def subscriptions(node_info):
    """Topic names listed under 'Subscribers:' in `ros2 node info` output."""
    topics, inside = set(), False
    for line in node_info.read_text(errors='replace').splitlines():
        s = line.strip()
        if s == 'Subscribers:':
            inside = True
        elif inside and s.startswith('/'):
            topics.add(s.split(':')[0])
        elif inside and s.endswith(':'):
            break
    return topics


def first_mismatch(got, expected):
    """Index of the first output that differs from the expected sequence; None if equal."""
    for i, (a, b) in enumerate(zip(got, expected)):
        if a != b:
            return i
    return None if len(got) == len(expected) else min(len(got), len(expected))


def main(bag, run):
    run = Path(run)
    expected = expected_stamps(bag)
    got, outputs_error = None, None
    if (run / 'outputs').is_dir():
        try:
            got = header_stamps(run / 'outputs', '/Odometry')
        except BagError as e:
            outputs_error = str(e)
    odometry_found = got is not None
    got = got or []
    mat_pre = run / 'Log' / 'mat_pre.txt'
    lines = len(mat_pre.read_text().splitlines()) if mat_pre.exists() else 0
    info = run / 'node_info.txt'
    subs = subscriptions(info) if info.exists() else set()
    checks = {
        'first_output': bool(got) and got[0] == expected[0],
        'output_sequence': got == expected,
        'scan_count': len(got) == len(expected) == lines,
        'subscriptions': INPUTS <= subs <= ALLOWED,
    }
    count, want = Counter(got), Counter(expected)
    result = {
        'nominal': all(checks.values()),
        'checks': checks,
        'odometry_found': odometry_found,
        'outputs_error': outputs_error,
        'outputs': len(got),
        'expected_outputs': len(expected),
        'mat_pre_lines': lines,
        'subscriptions': sorted(subs),
        'first_mismatch_index': first_mismatch(got, expected),
        'missing_s': [s * 1e-9 for s in sorted((want - count).elements())],
        'extra_s': [s * 1e-9 for s in sorted((count - want).elements())],
        'duplicates_s': [[s * 1e-9, n] for s, n in sorted(count.items()) if n > 1],
    }
    (run / 'start_check.json').write_text(json.dumps(result, indent=1))
    verdict = 'NOMINAL' if result['nominal'] else 'STARTUP FAILURE'
    print(f"{verdict}: outputs {len(got)}/{len(expected)}, mat_pre {lines}, "
          f"missing {len(result['missing_s'])}, extra {len(result['extra_s'])}, "
          f"duplicated {len(result['duplicates_s'])}, "
          f"first mismatch {result['first_mismatch_index']}, subscriptions {sorted(subs)}"
          + (f", outputs unreadable: {outputs_error}" if outputs_error else ''))
    return 0 if result['nominal'] else 1


if __name__ == '__main__':
    if len(sys.argv) != 3:
        fail(f'usage: python3 tools/start_check_ros2.py BAG RUN_DIR\n{__doc__}')
    sys.exit(main(sys.argv[1], sys.argv[2]))
