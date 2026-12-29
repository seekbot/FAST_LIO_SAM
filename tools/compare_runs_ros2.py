"""Regression comparison of ROS 2 replay runs against a reference run.
Run inside the Kilted container.

Usage: python3 tools/compare_runs_ros2.py REF RUN [RUN ...]
  prints one SAME/DIFF line per item and a verdict per run; exit 0 = every run identical to REF,
  1 = a difference listed, 2 = the comparison cannot be made (REF incomplete or unreadable)
Run directories are written by tools/replay_ros2.sh. Compared:
  files     byte-identical. Mandatory: the 6 saved files, Log/mat_pre.txt, params.yaml,
            node_info.txt, result.txt (missing in REF: exit 2; missing in a run: DIFF).
            Optional diagnostics (gnss_pose.txt, the other Log files): absent in both is SAME
  messages  /Odometry, /path, path_update: same count, deserialised fields equal in order
            (floats bitwise; the serialiser's alignment padding is not deterministic)
  marker    the last loop marker received before the save (asynchronous stream), deserialised,
            and its loop edges as keyframe index pairs from the last path_update before the save
  log       launch.log loop lines without prefix and time. Before the save, detection lines
            (loop thread) and graph updates (estimator) each in order; their relative order
            depends on timing and is printed as INFO only. From the save on, all lines in one
            order, because the save detects and updates in one thread
"""
import re
import struct
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

MANDATORY_FILES = ['out/optimized_pose.txt', 'out/without_optimized_pose.txt',
                   'out/transformations.pcd', 'out/trajectory.pcd', 'out/GlobalMap.pcd',
                   'out/filterGlobalMap.pcd', 'Log/mat_pre.txt', 'params.yaml', 'node_info.txt',
                   'result.txt']
OPTIONAL_FILES = ['out/gnss_pose.txt', 'Log/mat_out.txt', 'Log/dbg.txt', 'Log/pos_log.txt',
                  'Log/imu.txt']                  # diagnostics, empty or absent by configuration
FILES = MANDATORY_FILES + OPTIONAL_FILES
MESSAGE_TOPICS = ['/Odometry', '/path', '/fast_lio_sam/path_update']
PATH_TOPIC = '/fast_lio_sam/path_update'          # keyframe poses after the isam update
MARKER_TOPIC = '/fast_lio_sam/mapping/loop_closure_constraints'
EDGE_NS = 'loop_edges'                            # marker namespace holding edge pairs
SAVE_STAGE = 'loops_quiet'                        # stage.txt line written just before the save
DETECTION_LINE = re.compile(r'Find loop|loopNoiseQueue')
UPDATE_LINE = re.compile(r'ISMA2 Update|ISAM2 Update')
LOG_TIME = re.compile(r'\[(\d+)\.(\d{9})\]')
LOG_PREFIX = re.compile(r'^\[[^\]]+\] (\[[A-Z]+\] \[\d+\.\d+\] \[[^\]]+\]: )?')
ANSI = re.compile(r'\x1b\[[0-9;]*m')              # terminal colour codes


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


def save_time_ns(run):
    """Wall time [ns] of the stage line written just before the save."""
    for line in (run / 'stage.txt').read_text().splitlines():
        if line.startswith(SAVE_STAGE):
            sec, frac = line.split()[-1].split('.')
            return int(sec) * 10**9 + int(frac.ljust(9, '0')[:9])
    raise RunError(f'{run}/stage.txt has no {SAVE_STAGE} line')


def loop_edges(marker, path):
    """Loop edges of the marker as (current, previous) keyframe indices; None if not unique."""
    index = {}
    for i, p in enumerate(path.poses):
        index.setdefault((p.pose.position.x, p.pose.position.y, p.pose.position.z), []).append(i)
    points = [m.points for m in marker.markers if m.ns == EDGE_NS]
    ends = [index.get((p.x, p.y, p.z), []) for p in (points[0] if points else [])]
    ends = [e[0] if len(e) == 1 else None for e in ends]
    return list(zip(ends[0::2], ends[1::2]))


def loop_log(text, save_ns):
    """Loop lines of launch.log: all as written, and split by thread and at the save."""
    log = {'written': [], 'detections': [], 'updates': [], 'save': []}
    detected_in_save = False
    for line in text.splitlines():
        detection = DETECTION_LINE.search(line) is not None
        if not detection and not UPDATE_LINE.search(line):
            continue
        time = LOG_TIME.search(line)
        if time:
            in_save = int(time[1]) * 10**9 + int(time[2]) >= save_ns
        else:   # loopNoiseQueue has no time and belongs to the detection before it
            in_save = detected_in_save
        if detection:
            detected_in_save = in_save
        entry = LOG_PREFIX.sub('', line)
        if entry == 'ISMA2 Update':   # spelling until 3.12; this message only
            entry = 'ISAM2 Update'
        log['written'].append(entry)
        log['save' if in_save else 'detections' if detection else 'updates'].append(entry)
    return log


def load_run(run):
    """Everything the comparison needs from one run directory; RunError if unreadable."""
    run = Path(run)
    if not run.is_dir():
        raise RunError(f'{run} is not a directory')
    files = {f: (run / f).read_bytes() if (run / f).exists() else None for f in FILES}
    missing = [f for f in MANDATORY_FILES if files[f] is None]
    if missing:
        raise RunError(f'{run}: missing mandatory artifacts {missing}')
    save_ns = save_time_ns(run)
    messages = {t: [] for t in MESSAGE_TOPICS}
    marker, path, markers = None, None, 0
    for stamp, topic, msg in read_messages(run / 'outputs', MESSAGE_TOPICS + [MARKER_TOPIC]):
        if topic in messages:
            messages[topic].append(canonical(msg))
        if topic == PATH_TOPIC and stamp < save_ns:
            path = msg
        if topic == MARKER_TOPIC:
            markers += 1
            if stamp < save_ns:
                marker = msg
    if marker is None or path is None:
        raise RunError(f'{run}: no loop marker or path_update received before the save')
    text = ANSI.sub('', (run / 'launch.log').read_text(errors='replace'))
    return {'files': files, 'messages': messages, 'marker': canonical(marker),
            'edges': loop_edges(marker, path), 'marker_count': markers,
            'log': loop_log(text, save_ns)}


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
    rows.append(('decisive marker', run['marker'] == ref['marker'], 'fields differ'))
    edges_ok = run['edges'] == ref['edges'] and all(None not in e for e in run['edges'])
    rows.append(('loop edges', edges_ok, f"{run['edges']} vs {ref['edges']}"))
    parts = []
    for part in ('detections', 'updates', 'save'):
        a, b = ref['log'][part], run['log'][part]
        i = first_mismatch(a, b)
        if i is not None:
            parts.append(f'{part}: {len(b)} vs {len(a)} lines, first difference at {i}')
    rows.append(('loop log lines', not parts, '; '.join(parts)))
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
            run = load_run(run_dir)
            rows = compare(ref, run)
            print(f"INFO {name} marker messages {run['marker_count']} vs {ref['marker_count']}")
            i = first_mismatch(ref['log']['written'], run['log']['written'])
            print(f'INFO {name} loop log lines as written: '
                  + ('same order' if i is None else f'first difference at {i}'))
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
