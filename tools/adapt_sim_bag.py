"""Adapts a Gazebo rosbag2 recording as input for FAST_LIO_SAM 757d122, ROS 1 and ROS 2.

uv run --no-project --with rosbags==0.11.11 --with numpy==2.2.6 \
    python3 adapt_sim_bag.py SRC_BAG OUT_DIR
Writes four bags next to each other, the source stays unchanged:
  <name>_A/, <name>_A.bag  variant A: invalid points dropped, a FLOAT32 'time' field of
                           EPSILON_US on every point (upstream takes its given-time path,
                           so it treats the scan as a snapshot at the header stamp)
  <name>_B/, <name>_B.bag  variant B: invalid points dropped, no 'time' field (upstream
                           derives point times from azimuth)
plus <name>_adapted_manifest.json with SHA-256 of the source and outputs and the counts.
The ROS 2 bags (MCAP) are written first; the ROS 1 bags are converted from them by rosbags.
/clock is dropped (players publish their own); every other topic is copied unchanged.
"""

import argparse
import hashlib
import json
import sys
from importlib.metadata import version
from pathlib import Path

import numpy as np
from rosbags.convert import convert
from rosbags.rosbag2 import Reader, StoragePlugin, Writer
from rosbags.typesys import Stores, get_typestore

CLOUD_TOPIC = '/husky/lidar/points'
DROP_TOPICS = ['/clock']
EPSILON_US = 1.0     # [us] point time in variant A; upstream divides by 1000 to get [ms]
FLOAT32 = 7          # sensor_msgs/PointField datatype
VARIANTS = 'AB'


def fail(message):
    print(f'adapt_sim_bag: {message}', file=sys.stderr)
    sys.exit(1)


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def check_layout(msg):
    """Fails unless x, y, z are little-endian FLOAT32 at offsets 0, 4, 8 with no row padding."""
    fields = {f.name: f for f in msg.fields}
    for i, name in enumerate('xyz'):
        f = fields.get(name)
        if f is None or (f.offset, f.datatype, f.count) != (4 * i, FLOAT32, 1):
            fail(f'expected {name} as one FLOAT32 at offset {4 * i}, got {f}')
    if 'time' in fields:
        fail('the cloud already has a time field')
    if msg.is_bigendian:
        fail('big-endian clouds are not supported')
    if msg.row_step != msg.width * msg.point_step or len(msg.data) != msg.height * msg.row_step:
        fail(f'row padding or size mismatch: width {msg.width}, height {msg.height}, '
             f'point_step {msg.point_step}, row_step {msg.row_step}, {len(msg.data)} bytes')


def adapt_cloud(store, msg, add_time):
    """Drops non-finite points, adds 'time' if add_time; returns the cloud and the count dropped."""
    check_layout(msg)
    points = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)
    xyz = points[:, :12].copy().view('<f4')
    kept = points[np.all(np.isfinite(xyz), axis=1)]
    if len(kept) == 0:
        stamp = msg.header.stamp
        fail(f'no finite points in the cloud at {stamp.sec}.{stamp.nanosec:09d}')
    fields, step = list(msg.fields), msg.point_step
    if add_time:
        time = np.full((len(kept), 1), EPSILON_US, '<f4').view(np.uint8)
        kept = np.hstack([kept, time])
        point_field = store.types['sensor_msgs/msg/PointField']
        fields.append(point_field(name='time', offset=step, datatype=FLOAT32, count=1))
        step += 4
    cloud = store.types['sensor_msgs/msg/PointCloud2']
    adapted = cloud(header=msg.header, height=1, width=len(kept), fields=fields, is_bigendian=False,
                    point_step=step, row_step=step * len(kept),
                    data=np.ascontiguousarray(kept).reshape(-1), is_dense=True)
    return adapted, len(points) - len(kept)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('src', type=Path, help='rosbag2 folder, read only')
    parser.add_argument('out', type=Path, help='output folder')
    args = parser.parse_args()
    store = get_typestore(Stores.ROS2_KILTED)
    paths = {v: (args.out / f'{args.src.name}_{v}', args.out / f'{args.src.name}_{v}.bag')
             for v in VARIANTS}
    manifest_path = args.out / f'{args.src.name}_adapted_manifest.json'
    for path in [*(p for pair in paths.values() for p in pair), manifest_path]:
        if path.exists():
            fail(f'refusing to overwrite {path}')
    args.out.mkdir(parents=True, exist_ok=True)

    clouds = {v: {'scans': 0, 'kept_points': 0, 'dropped_points': 0} for v in VARIANTS}
    messages = {}
    writers, connections = {}, {}
    with Reader(args.src) as reader:
        for v in VARIANTS:
            writers[v] = Writer(paths[v][0], version=9, storage_plugin=StoragePlugin.MCAP)
            writers[v].open()
            for c in reader.connections:
                if c.topic not in DROP_TOPICS:
                    connections[v, c.id] = writers[v].add_connection(
                        c.topic, c.msgtype, typestore=store,
                        offered_qos_profiles=c.ext.offered_qos_profiles)
        for c, stamp, raw in reader.messages():
            if c.topic in DROP_TOPICS:
                continue
            messages[c.topic] = messages.get(c.topic, 0) + 1
            for v in VARIANTS:
                data = raw
                if c.topic == CLOUD_TOPIC:
                    msg = store.deserialize_cdr(raw, c.msgtype)
                    adapted, dropped = adapt_cloud(store, msg, add_time=(v == 'A'))
                    data = store.serialize_cdr(adapted, c.msgtype)
                    clouds[v]['scans'] += 1
                    clouds[v]['kept_points'] += adapted.width
                    clouds[v]['dropped_points'] += dropped
                writers[v].write(connections[v, c.id], stamp, data)
    for v in VARIANTS:
        writers[v].close()
        convert([paths[v][0]], paths[v][1], None, None, None, 'file', None, None, [], [], [], [])

    manifest = {
        'source': {p.name: sha256(p) for p in sorted(args.src.glob('*.mcap'))},
        'tool_versions': {'rosbags': version('rosbags'), 'numpy': np.__version__},
        'epsilon_us_variant_a': EPSILON_US,
        'dropped_topics': DROP_TOPICS,
        'messages_per_topic': messages,
        'clouds': clouds,
        'outputs': {v: {p.name: sha256(p)
                        for p in [*sorted(paths[v][0].glob('*.mcap')), paths[v][1]]}
                    for v in VARIANTS},
    }
    manifest_path.write_text(json.dumps(manifest, indent=1) + '\n')
    print(json.dumps(manifest, indent=1))


if __name__ == '__main__':
    main()
