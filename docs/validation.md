# Validation

[Back to the README](../README.md)

- [What was used](#what-was-used)
- [Long closed loop](#long-closed-loop)
- [Live operation](#live-operation)
- [Other checks](#other-checks)
- [Regression test](#regression-test)
- [Reference build](#reference-build)

Everything here was measured in simulation. What this means for a real robot: [Known issues](known-issues.md#sensors-and-input-data).

## What was used

| | |
|---|---|
| Simulator | Gazebo Sim (Ionic); ground truth from the simulator, used only for the evaluation |
| Robot | Clearpath Husky, 16-ring LiDAR at 10 Hz without noise, all points measured at one moment, and an IMU at 200 Hz with the noise of an Xsens MTi-630 |
| Computer | Intel i9-13950HX laptop, Ubuntu 24.04, ROS 2 Kilted, `rmw_zenoh_cpp`. Replays on the fast cores (0 to 15) only |
| Recordings | **regression recording:** 41 s, 16 m on a circle of 2 m radius among a few objects; **long recording:** 395 s, 169 m through a warehouse, with eight turns in place, back at the start and a second time through the middle aisle |

The recordings are not part of this repository. The simulated warehouse uses models with a non-commercial licence.

## Long closed loop

Replay of the long recording. The error is the position error of the robot base at the keyframes, after rigid alignment with the ground truth. The limit was set before the only run:
the error of the ROS 1 version on the same data plus 100 mm. Two independent evaluation programs agree within 10⁻¹⁵ m.

| | Limit | ROS 1 version | ROS 2 version |
|---|---|---|---|
| **219 keyframes, RMS** | below 121.9 mm | 21.9 mm | **17.0 mm** |
| 219 keyframes, largest | - | 45.4 mm | 30.5 mm |
| all 3,949 outputs, RMS / largest | - | 21.6 / 54.0 mm | 17.9 / 35.5 mm |
| all outputs from the first pose, without alignment, largest / end | - | 105.2 / 22.3 mm | 72.9 / 23.0 mm |
| heading error from the first pose, largest | - | 0.20° | 0.16° |
| accepted loops | - | 64 | 64 |

- One run each, so the smaller number of ROS 2 does not prove an improvement.
- The limit was generous: the ROS 1 version was already accurate on this drive.
- **The benefit of loop closure is not shown.** The drift was small; the graph moved no keyframe by more than 23 mm.

## Live operation

Two runs of 77 s with the node running beside the simulation: a straight line, a full turn in place, the way back and a circle. The estimate is compared from the start pose, without alignment.

| | Limit | Run 1 | Run 2 |
|---|---|---|---|
| largest error of all outputs | 300 mm, 5° | 90 mm, 0.97° | 92 mm, 1.04° |
| full turn in place, turned angle | 3.6° | -0.08° | -0.15° |
| error at the end | 1 m, 5° | 39 mm, 0.37° | 42 mm, 0.44° |
| scans and IMU samples lost, also across two pauses of the simulation (10 s each) | 0 | 0 | 0 |
| processing of a whole scan, 95th percentile / largest | 100 ms | 9.6 / 47 ms | 9.9 / 48 ms |
| scans waiting | 5 | 1 | 1 |
| saves complete and consistent, one of them still being written at Ctrl-C | 6 | 6 | 6 |

- The node used 27 to 28 % of one core and at most 211 MB.
- An earlier version failed the same drive: 2,073 mm and 30° in the turn in place, see [Estimation](known-issues.md#estimation). The test against lines was developed with recordings of this drive, so these two runs show
  live operation, not accuracy elsewhere.

## Other checks

| Subject | Result |
|---|---|
| Unit tests | 150, all pass |
| Compiler warnings on the code of this package | 0 with `-Wall -Wextra -Wpedantic` |
| Program, `component_container` and `component_container_mt` | same results in replays, bit by bit |
| Closing: idle, during a save, during unloading, under load | 41 cases, an idle node ends within 0.1 s; 26 cases with a failing or late answer; 600 nodes closed in a stress test |
| Response from the last needed measurement to `Odometry`, in replays | median 7.3 ms, 95th percentile 9.2 ms |
| Start with unusable settings, frames or transforms | 36 cases |
| Saves with full disk, missing rights, unusable paths | 29 cases |
| ROS 2 against ROS 1 right after the port | at most 76 mm and 0.97° on the regression recording, within the tolerance agreed beforehand (100 mm, 1.31°) |

## Regression test

The tools compare a replay with an earlier one bit by bit. They need a recording for which `config/husky_sim.yaml` fits, and `rmw_zenoh_cpp`: `replay_ros2.sh` starts the Zenoh router itself.

```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
src/FAST_LIO_SAM/tools/replay_ros2.sh <bag folder> <new run folder>
python3 src/FAST_LIO_SAM/tools/compare_runs_ros2.py <reference run> <run> [<run> ...]
```

| Tool | What it does | Exit code |
|---|---|---|
| `replay_ros2.sh BAG RUN_DIR` | one complete replay, see below | 0 nominal, 1 the run failed, 2 wrong use or input |
| `compare_runs_ros2.py REF RUN [RUN ...]` | compares runs with a reference, see below | 0 identical, 1 different, 2 the reference cannot be used |
| `start_check_ros2.py BAG RUN_DIR` | checks a replay against the headers of the bag; called by `replay_ros2.sh` | 0 nominal, 1 startup failure, 2 not possible |
| `replay_ready_ros2.py LOG TIMEOUT_S` | starts a paused player only when every subscriber is connected; called by `replay_ros2.sh` | 0 started, 1 not ready in time, 2 invalid time |
| `adapt_sim_bag.py SRC_BAG OUT_DIR` | converts a Gazebo recording for the original layout, for ROS 1 and ROS 2 | 0 done, 1 refused |

**`replay_ros2.sh`** checks its preconditions (new run folder, usable bag, empty and writable `~/out`), records the checksums of the program and its two libraries, and starts router, node, recorder and a paused player. The player goes
on when all are connected. The tool then waits, with limits, for the end of the player, for exactly one line in `Log/mat_pre.txt` per expected output, and until the loop search has been quiet for 3 s. It calls both save services, stops
everything with SIGINT (a SIGKILL after 30 s counts as a failure) and collects the files. In the run folder, `binary_sha256.txt` holds the checksums, `outputs/` the recorded topics, `stage.txt` every stage with its time (`loops_quiet`: the loop search is quiet), `start_check.json` the start check and `result.txt` the verdict.

**`start_check_ros2.py`** expects one `/Odometry` per scan from the 4th on, stamped header + 1 µs, in order, none missing, extra or doubled, the same number of lines in `mat_pre.txt`, and subscriptions to LiDAR, IMU and `/clock` (optionally
`/parameter_events` and `/tf_static`) only. The 4th scan and the 1 µs hold for LiDARs at 10 Hz whose points have one common time, and an IMU at 200 Hz.

**`replay_ready_ros2.py`** looks only at connections: the node alone (besides the recorder) subscribes to the topics of the player, the recorder to the four output topics of the node, with compatible quality of service. It writes every check
to `LOG` and never starts the player after the time has run out.

**`compare_runs_ros2.py`** compares:

- *files, byte by byte.* Required: the 6 saved files, `Log/mat_pre.txt`, `params.yaml`, `node_info.txt` and `result.txt`. Optional: `gnss_pose.txt` and four former log files; missing in both runs counts as the same;
- *messages* of `/Odometry`, `/path` and `fast_lio_sam/path_update`, field by field, floating-point numbers bit by bit. Raw bytes are not compared, because the padding of the serialiser differs between identical runs;
- *loops:* the last loop marker before the save, with its loops as pairs of keyframes, and the loop lines of `launch.log` (`Find loop`, `loopNoiseQueue`, `ISAM2 Update`). Before the save, detections and graph updates are each compared in order, because the order between the two threads depends on
  timing; after it, all lines in one order. The old spelling `ISMA2 Update` counts as `ISAM2 Update`.

It prints one line `SAME` or `DIFF` per item and a verdict per run.

**`adapt_sim_bag.py`** leaves the source unchanged, drops points that are not finite and writes two variants: `A` with a `time` field of 1 µs for every point, `B` without. It needs `rosbags` 0.11.11 and `numpy` 2.2.6, for example with `uv run`; the
command is in its header. With `lidar_type: 5`, the ROS 2 version does not need adapted bags.

## Reference build

The tag `ros2-reference` marks the version of the results above. To rebuild exactly this version, the folder of the sources matters: the path is compiled into the library (`ROOT_DIR`), so the checksums below only appear when the repository lies in
`/home/dev/ws/src/fast_lio_sam`. The estimate does not depend on the path.

```bash
mkdir -p /home/dev/ws/src && cd /home/dev/ws/src
git clone https://github.com/seekbot/FAST_LIO_SAM.git fast_lio_sam
git -C fast_lio_sam checkout ros2-reference
cd /home/dev/ws && colcon build --packages-select fast_lio_sam
colcon test --packages-select fast_lio_sam
colcon test-result --test-result-base build/fast_lio_sam
cd install/fast_lio_sam/lib
sha256sum fast_lio_sam/fastlio_sam_mapping lib{fast_lio_sam_ros,ikd_Tree}.so
```

| | Expected |
|---|---|
| Warnings | 0 |
| Tests | 168: 150 unit tests and the 18 programs that hold them |

**Checksums of the files.** They also contain the name of the compiler package, so they only match with g++ `13.3.0-6ubuntu2~24.04.1`:

| File | SHA-256 |
|---|---|
| `fastlio_sam_mapping` | `43e744f85bcf1762df2054231a710e51fba62eb4d4aaa4cdb604fba17808981a` |
| `libfast_lio_sam_ros.so` | `78c4c5385e5c375951d1290a14903fc54438931de8d47d513251cd19cb2a0c00` |
| `libikd_Tree.so` | `377baafa49a5cd20f148279c7341c8fd56702ae78c50a97be4706c8bb3846621` |

**Checksums of the machine code.** With a newer compiler package, the files differ, but the code should not. Checked in a container of the public image `ros:kilted` at the end of 2026 (g++ `13.3.0-6ubuntu2~24.04.2`):
without the name of the compiler and the build ID, all three files were identical to the reference. In the folder of the block above:

```bash
for f in fast_lio_sam/fastlio_sam_mapping lib{fast_lio_sam_ros,ikd_Tree}.so; do
    objcopy -O binary --only-section=.text $f /tmp/code && sha256sum < /tmp/code
done
```

| File | SHA-256 of the section `.text` |
|---|---|
| `fastlio_sam_mapping` | `94e28048ace1a9b65df40528314c260cbc631e7a611190b4c5ce756263167a42` |
| `libfast_lio_sam_ros.so` | `6cb2414ec7b0c06612f5266ebdd37b6c1f4bfac4a9a02df1780b772c8e8cdb44` |
| `libikd_Tree.so` | `ad55fb2544d199fc08821c3f5e923cd6c5a993e82783803706973696c5373a6c` |

Other versions of the libraries can change the code and the last digits of the results. Used here: CMake 3.28.3, `ros-kilted-gtsam` 4.3.1-4, Eigen 3.4.0, PCL 1.14.0, Boost 1.83.
