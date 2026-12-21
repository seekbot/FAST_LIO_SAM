"""Regression comparison of ROS 2 replay runs against a reference run.
Run inside the Kilted container.

Usage: python3 tools/compare_runs_ros2.py REF RUN [RUN ...]
  prints one SAME/DIFF line per item and a verdict per run; exit 0 = every run identical to REF,
  1 = a difference listed, 2 = the comparison cannot be made (REF incomplete or unreadable)
Run directories are written by tools/replay_ros2.sh. Compared:
  files     byte-identical: saved files, Log files, params.yaml, node_info.txt, result.txt
"""
import sys
from pathlib import Path

FILES = ['out/optimized_pose.txt', 'out/without_optimized_pose.txt', 'out/gnss_pose.txt',
         'out/transformations.pcd', 'out/trajectory.pcd', 'out/GlobalMap.pcd',
         'out/filterGlobalMap.pcd', 'Log/mat_pre.txt', 'Log/mat_out.txt', 'Log/dbg.txt',
         'Log/pos_log.txt', 'Log/imu.txt', 'params.yaml', 'node_info.txt', 'result.txt']


class RunError(Exception):
    """A run directory whose outputs cannot be read."""


def load_run(run):
    """Everything the comparison needs from one run directory; RunError if unreadable."""
    run = Path(run)
    if not run.is_dir():
        raise RunError(f'{run} is not a directory')
    files = {f: (run / f).read_bytes() if (run / f).exists() else None for f in FILES}
    return {'files': files}


def compare(ref, run):
    """(item, same, detail) for every compared item of run against ref."""
    rows = []
    for f in FILES:
        a, b = ref['files'][f], run['files'][f]
        detail = ('missing in run' if b is None else 'missing in reference' if a is None
                  else 'bytes differ')
        rows.append((f, a == b, detail))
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
