"""Readiness gate of a ROS 2 replay: resumes the paused player once the graph is complete.

Usage: python3 tools/replay_ready_ros2.py LOG_JSON [TIMEOUT_S]
  exit 0 = ready and resumed; 1 = not ready within TIMEOUT_S (default 60, finite, > 0),
  incompatible QoS, player not paused before the resume or still paused after it;
  2 = usage or invalid TIMEOUT_S
Ready means, in the ROS graph:
  inputs (LiDAR, IMU, /clock): one rosbag2_player publisher, one laserMapping subscription each
  OUTPUTS: one laserMapping publisher and one rosbag2_recorder subscription each
  both ends of every pair have the same type and compatible reliability and durability
  laserMapping subscribes to every input and to nothing outside start_check_ros2.ALLOWED
The graph shows discovery, not delivery; start_check_ros2.py checks delivery after the run.
Every poll is written to LOG_JSON.
"""
import json
import math
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rosbag2_interfaces.srv import IsPaused, Resume

from start_check_ros2 import ALLOWED, INPUTS

NODE, PLAYER, RECORDER = 'laserMapping', 'rosbag2_player', 'rosbag2_recorder'
OUTPUTS = ['/Odometry', '/path', '/fast_lio_sam/path_update',
           '/fast_lio_sam/mapping/loop_closure_constraints']
POLL_S = 0.25              # [s] time between graph polls
SERVICE_TIMEOUT_S = 10.0   # [s] wait for a player service and for its answer


def usage(message):
    """Bad command line: the message and the usage, exit 2."""
    print(f'replay_ready_ros2: {message}\n{__doc__}', file=sys.stderr)
    sys.exit(2)


def parse_timeout(text):
    """TIMEOUT_S as a finite number of seconds > 0; exit 2 otherwise."""
    try:
        value = float(text)
    except ValueError:
        value = math.nan
    if not math.isfinite(value) or value <= 0:
        usage(f'TIMEOUT_S must be a finite number of seconds > 0, got {text!r}')
    return value


def endpoint(info):
    """Loggable summary of one publisher or subscription."""
    q = info.qos_profile
    return {'node': info.node_name, 'type': info.topic_type, 'gid': bytes(info.endpoint_gid).hex(),
            'reliability': q.reliability.name, 'durability': q.durability.name,
            'history': q.history.name, 'depth': q.depth}


def compatible(pub, sub):
    """The publisher offers the reliability and durability the subscription requests."""
    p, s = pub.qos_profile, sub.qos_profile
    reliability_ok = not (p.reliability == ReliabilityPolicy.BEST_EFFORT
                          and s.reliability == ReliabilityPolicy.RELIABLE)
    durability_ok = not (p.durability == DurabilityPolicy.VOLATILE
                         and s.durability == DurabilityPolicy.TRANSIENT_LOCAL)
    return reliability_ok and durability_ok


def check_topic(node, topic, source, sink):
    """One topic: exactly one publisher of source and one subscription of sink, compatible."""
    pubs = node.get_publishers_info_by_topic(topic)
    subs = node.get_subscriptions_info_by_topic(topic)
    src = [p for p in pubs if p.node_name == source]
    dst = [s for s in subs if s.node_name == sink]
    matched = len(src) == 1 and len(dst) == 1 and src[0].topic_type == dst[0].topic_type
    return {'publishers': [endpoint(p) for p in pubs],
            'subscriptions': [endpoint(s) for s in subs],
            'matched': matched,
            'qos_compatible': matched and compatible(src[0], dst[0])}


def node_subscriptions(node):
    """Topics the mapping node subscribes to; None while it is not in the graph."""
    try:
        return {name for name, _ in node.get_subscriber_names_and_types_by_node(NODE, '/')}
    except RuntimeError:   # rclpy raises NodeNameNonExistentError until the node exists
        return None


def poll(node):
    """One look at the graph: ready, any matched pair with incompatible QoS, details."""
    topics = {t: check_topic(node, t, PLAYER, NODE) for t in sorted(INPUTS)}
    topics.update({t: check_topic(node, t, NODE, RECORDER) for t in OUTPUTS})
    subs = node_subscriptions(node)
    subs_ok = subs is not None and INPUTS <= subs <= ALLOWED
    ready = subs_ok and all(t['qos_compatible'] for t in topics.values())
    incompatible = any(t['matched'] and not t['qos_compatible'] for t in topics.values())
    details = {'topics': topics, 'node_subscriptions': None if subs is None else sorted(subs),
               'node_subscriptions_ok': subs_ok}
    return ready, incompatible, details


def call(node, srv_type, name):
    """Calls a player service; its response, or None if it does not answer in time."""
    client = node.create_client(srv_type, name)
    if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_S):
        return None
    future = client.call_async(srv_type.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=SERVICE_TIMEOUT_S)
    return future.result() if future.done() else None


def resume(node, log):
    """Resumes the player if it is paused; True if it is playing afterwards."""
    before = call(node, IsPaused, '/rosbag2_player/is_paused')
    log['paused_before_resume'] = before is not None and before.paused
    if not log['paused_before_resume']:
        return False
    log['resume_answered'] = call(node, Resume, '/rosbag2_player/resume') is not None
    log['resume_wall_time'] = time.time()
    after = call(node, IsPaused, '/rosbag2_player/is_paused')
    log['paused_after_resume'] = after is None or after.paused
    return log['resume_answered'] and not log['paused_after_resume']


def main(log_path, timeout_s):
    rclpy.init()
    node = rclpy.create_node('replay_ready')
    log = {'timeout_s': timeout_s, 'polls': []}
    start = time.monotonic()
    while True:
        ready, incompatible, details = poll(node)
        elapsed = time.monotonic() - start
        log['polls'].append({'t': round(elapsed, 3), 'ready': ready,
                             'matched': {t: v['matched'] for t, v in details['topics'].items()},
                             'node_subscriptions_ok': details['node_subscriptions_ok']})
        if ready or incompatible or elapsed >= timeout_s:
            break
        time.sleep(POLL_S)
    late = ready and elapsed > timeout_s   # readiness seen by a poll that ended after the deadline
    log.update(ready=ready, late=late, incompatible_qos=incompatible,
               wait_s=round(elapsed, 3), final=details)
    log['resumed'] = ready and not late and resume(node, log)
    with open(log_path, 'w') as f:
        json.dump(log, f, indent=1)
    print(f"readiness: ready {ready}, late {late}, incompatible QoS {incompatible}, "
          f"wait {log['wait_s']} s, "
          f"paused before resume {log.get('paused_before_resume')}, resumed {log['resumed']}")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if log['resumed'] else 1


if __name__ == '__main__':
    if len(sys.argv) not in (2, 3):
        usage('expected LOG_JSON [TIMEOUT_S]')
    sys.exit(main(sys.argv[1], parse_timeout(sys.argv[2]) if len(sys.argv) == 3 else 60.0))
