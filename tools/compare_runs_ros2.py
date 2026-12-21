"""Regression comparison of ROS 2 replay runs against a reference run.
Run inside the Kilted container.

Usage: python3 tools/compare_runs_ros2.py REF RUN [RUN ...]
  prints one SAME/DIFF line per item and a verdict per run; exit 0 = every run identical to REF,
  1 = a difference listed, 2 = the comparison cannot be made (REF incomplete or unreadable)
Run directories are written by tools/replay_ros2.sh. Compared:
  files     byte-identical: saved files, Log files, params.yaml, node_info.txt, result.txt
  messages  /Odometry, /path, path_update: same count, deserialised fields equal in order
            (floats bitwise; the serialiser's alignment padding is not deterministic)
"""
import struct
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

FILES = ['out/optimized_pose.txt', 'out/without_optimized_pose.txt', 'out/gnss_pose.txt',
         'out/transformations.pcd', 'out/trajectory.pcd', 'out/GlobalMap.pcd',
         'out/filterGlobalMap.pcd', 'Log/mat_pre.txt', 'Log/mat_out.txt', 'Log/dbg.txt',
         'Log/pos_log.txt', 'Log/imu.txt', 'params.yaml', 'node_info.txt', 'result.txt']
MESSAGE_TOPICS = ['/Odometry', '/path', '/fast_lio_sam/path_update']


class RunError(Exception):
    """A run directory whose outputs cannot be read."""


def canonical(value):
    """Nested tuple of a message's field values; floats as their IEEE-754 bytes."""
    if hasattr(value, 'get_fields_and_field_types'):
        return tuple(canonical(getattr(value, f)) for f in value.get_fields_and_field_types())
    if isinstance(value, (list, tuple)):
        return tuple(canonical(v) for v in value)
    if isinstance(value, float):
        return struct.pack('<d', value)
    if hasattr(value, 'tobytes'):   # numpy and array.array hold primitive arrays
        return value.tobytes()
    return value


def read_messages(bag, topics):
    """(receive time [ns], topic, message) for topics, in bag order."""
    try:
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions('', ''))
        types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        listed = {t.topic_metadata.name: t.message_count
                  for t in reader.get_metadata().topics_with_message_count}
        reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
        out = []
        while reader.has_next():
            topic, data, stamp = reader.read_next()
            out.append((stamp, topic, deserialize_message(data, get_message(types[topic]))))
    except Exception as e:   # rosbag2_py raises several unrelated exception types
        raise RunError(f'{bag}: {type(e).__name__}: {e}') from e
    want = sum(listed.get(t, 0) for t in topics)
    if len(out) != want:   # a damaged file is read short without an error
        raise RunError(f'{bag}: read {len(out)} of the {want} messages listed in its metadata')
    return out


def load_run(run):
    """Everything the comparison needs from one run directory; RunError if unreadable."""
    run = Path(run)
    if not run.is_dir():
        raise RunError(f'{run} is not a directory')
    files = {f: (run / f).read_bytes() if (run / f).exists() else None for f in FILES}
    messages = {t: [] for t in MESSAGE_TOPICS}
    for _, topic, msg in read_messages(run / 'outputs', MESSAGE_TOPICS):
        messages[topic].append(canonical(msg))
    return {'files': files, 'messages': messages}


def first_mismatch(a, b):
    """Index of the first differing element; None if the sequences are equal."""
    for i, (x, y) in enumerate(zip(a, b)):
        if x != y:
            return i
    return None if len(a) == len(b) else min(len(a), len(b))


def compare(ref, run):
    """(item, same, detail) for every compared item of run against ref."""
    rows = []
    for f in FILES:
        a, b = ref['files'][f], run['files'][f]
        detail = ('missing in run' if b is None else 'missing in reference' if a is None
                  else 'bytes differ')
        rows.append((f, a == b, detail))
    for t in MESSAGE_TOPICS:
        a, b = ref['messages'][t], run['messages'][t]
        i = first_mismatch(a, b)
        rows.append((t, i is None, f'{len(b)} vs {len(a)} messages, first difference at {i}'))
    return rows


def main(ref_dir, run_dirs):
    try:
        ref = load_run(ref_dir)
    except (RunError, OSError) as e:
        print(f'compare_runs_ros2: reference unusable: {e}', file=sys.stderr)
        return 2
    differ = False
    for run_dir in run_dirs:
        name = Path(run_dir).name
        try:
            rows = compare(ref, load_run(run_dir))
        except (RunError, OSError) as e:
            rows = [('run readable', False, str(e))]
        for item, same, detail in rows:
            print(f"{'SAME' if same else 'DIFF'} {name} {item}" + ('' if same else f': {detail}'))
        bad = [item for item, same, _ in rows if not same]
        print(f"{name} vs {Path(ref_dir).name}: "
              + ('IDENTICAL' if not bad else f'DIFFERENT ({len(bad)} items)'))
        differ = differ or bool(bad)
    return 1 if differ else 0


if __name__ == '__main__':
    if len(sys.argv) < 3:
        print(__doc__, file=sys.stderr)
        sys.exit(2)
    sys.exit(main(sys.argv[1], sys.argv[2:]))
