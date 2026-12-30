# FAST_LIO_SAM

> **Translated.** In this fork the README, `CHANGELOG.md` and all code comments were translated from Chinese to English; the code itself is unchanged by the translation. The original text is in upstream [kahowang/FAST_LIO_SAM](https://github.com/kahowang/FAST_LIO_SAM) at commit `757d122`.

## This fork

A ROS 1 reference of upstream `757d122` and its ROS 2 Kilted version. On `ros1-ref` the estimator code is
upstream's. On `ros2` it has been moved into a ROS-free library with unit tests and a thin node; the method is
upstream's, every intended difference has a D number below. To build and check exactly the accepted state, see
"Rebuild and check the reference".

| Ref | What |
|---|---|
| tag `ros1-upstream-reference` | upstream code plus the additions below, before any cleanup |
| branch `ros1-ref` | the same code after cleanup and translation; the binary is unchanged (identical SHA-256) |
| tag `ros2-reference` | the accepted ROS 2 version; use this one to reproduce results |
| branch `ros2` | development of the ROS 2 version (see "ROS 2 version") |

**Added:**

| Path | What |
|---|---|
| `docker/melodic.Dockerfile` | ROS 1 Melodic image: GTSAM 4.0.3 (borglab PPA), PCL 1.8.1, Eigen 3.3.4, gcc 7.5, Livox SDK and driver (only its `CustomMsg` type is used) |
| `docker/reference_env.cmake` | two CMake fixes for building upstream unmodified on Melodic (GeographicLib module path, `Boost::timer`), loaded with `-DCMAKE_PROJECT_fast_lio_sam_INCLUDE` |
| `FAST_LIO_SAM/config/husky_sim.yaml`, `launch/mapping_husky_sim.launch` | simulated Husky with a Velodyne VLP-16 in Gazebo, derived from `velodyne16`; sim time on |
| `tools/adapt_sim_bag.py` | converts a Gazebo rosbag2 recording into ROS 1 and ROS 2 bags upstream can read (drops invalid points; variant A adds a per-point `time` field, variant B leaves it out); the source bag stays unchanged |
| `COLCON_IGNORE` | keeps this ROS 1 package out of a ROS 2 colcon workspace (removed on `ros2`) |

**Removed** (still in upstream at `757d122`): the committed `build/` tree, `Log/` data files, `doc/`
with FAST-LIO's README, and the launch, config and RViz files for other sensors. `Log/` and `PCD/`
stay as empty directories because the node writes into them.

**Build and replay** (from the repository root):

```shell
docker build -f docker/melodic.Dockerfile -t fast_lio_sam_ref:melodic .
docker run --rm -it -v $PWD/FAST_LIO_SAM:/home/dev/ws/src/fast_lio_sam fast_lio_sam_ref:melodic
# inside the container, in ~/ws
catkin_make -DCMAKE_PROJECT_fast_lio_sam_INCLUDE=/opt/fast_lio_sam_ref/reference_env.cmake
source devel/setup.bash
roslaunch fast_lio_sam mapping_husky_sim.launch
rosbag play --clock -k -d 2 <adapted bag>    # second shell
```

Start the player only after the node runs. The 2 s delay (`-d 2`) lets the subscriber connect before
the first scan; with the default 0.2 s, the first scan can be lost and the run starts one scan later.

**Upstream behaviour kept as is** (tracked, not fixed in this reference):

| | Behaviour |
|---|---|
| U1 | `/save_pose` always returns `success: False`; the files are written anyway (fixed on `ros2`: D54) |
| U2 | the loop thread and the main loop sleep in sim time, so they stall when the clock stops |
| U3 | the map is not saved at exit (the call is commented out); use `/save_map` |
| U4 | the node can need SIGTERM at shutdown |
| U5 | a loop accepted after the last keyframe is never inserted into the graph (changed on `ros2`: D17) |
| U6 | shared loop queues, keyframe poses and clouds are accessed without a common lock |
| U7 | messages published before the subscriber connects are lost (startup scan loss) |
| U9 | the save services never create their directory (`$HOME` + `savePCDDirectory` or + `destination`): if it is missing, `/save_pose` prints `open csv file error`, writes nothing and still answers; `/save_map` throws an uncaught `pcl::IOException` (`[pcl::PCDWriter::writeBinary] Error during open!`), the ROS 2 node aborts (exit −6) and the call is never answered. Replays avoid it (the runner creates the directory, checks it is writable and bounds every service call); the code fix belongs to the later saving refactoring. On `ros2` the node reports errors and goes on (D34) and creates the directory (D54) |

## Architecture

The number in the tree is the step that added the file. Two namespaces: `fast_lio_sam::core` (ROS-free, one library
`fast_lio_sam_core`) and `fast_lio_sam::ros` (`fast_lio_sam_ros` library from 3.2.4).

```text
include/fast_lio_sam/core/        (.cpp mirrored in src/core/ where needed)
  common/
    point_types.hpp               3.2.3b  ScanPoint, ScanCloud; PosePoint in 3.2.4
    measurement.hpp               3.3     ImuSample, MeasureGroup
  preprocessing/
    raw_points.hpp                3.2.3b  Velodyne, RoboSense, Ouster message layouts
    lidar_preprocessor.hpp        3.2.3b  snapshot LiDAR since 3.13
  estimation/
    process_model.hpp             3.2.3a  IMU process model of the filter
    filter_state.hpp              3.3     from use-ikfom.hpp
    so3_math.hpp                  3.3     from so3_math.h
    imu_processor.hpp             3.3     filter prediction and deskewing
    point_to_plane.hpp            3.4     plane fit, distance, gate, Jacobian row
    lio_frontend.hpp              3.4     iterated filter update, plane residuals
  mapping/
    local_map.hpp                 3.4     ikd-Tree and its map box
    keyframe_store.hpp            3.5     keyframes, cloud transform, submap
    loop_closer.hpp               3.6     keyframe search, ICP, own worker
  optimization/
    pose_graph.hpp                3.5     iSAM2; odometry, loop and position factors
    loop_constraint.hpp           3.6     plain data, no PoseGraph or iSAM2 include
  io/
    map_saver.hpp                 3.7     MapSnapshot (immutable copy), SavePoses, SaveMap
  runtime/
    estimator.hpp                 3.8     single-writer facade
    measurement_buffer.hpp        3.9     scans, IMU samples and GNSS positions until a scan is complete
    estimator_worker.hpp          3.9     owns the estimator and its thread; save requests; scans wait for the extrinsic (3.14)
    callback_gate.hpp             3.11    lets callbacks in until it closes, then waits for the running ones
include/fast_lio_sam/ros/         (mirrored in src/ros/)
  extrinsic_lookup.hpp            3.14    LiDAR pose in the IMU frame from TF, frame names
  lidar_conversion.hpp            3.2.4
  message_conversion.hpp          3.3     IMU messages, time stamps
  laser_mapping_node.hpp          3.10    TF, callbacks, publishers; component since 3.11
  parameters.hpp                  3.10    ROS declaration of the core parameter structs
  visualization.hpp               3.10    paths, loop markers and clouds as messages
test/                             one test_<name>.cpp per tested file
third_party/                      IKFoM_toolkit, ikd-Tree (unmodified)
```

**Compile-time dependencies** (who includes whose headers; no cycles):

```mermaid
flowchart TD
  ros["ros/"] --> runtime
  ros --> preprocessing
  ros --> io
  ros -. parameter structs only .-> estimation
  ros -. parameter structs only .-> mapping
  ros -. parameter structs only .-> optimization
  runtime --> estimation
  runtime --> optimization
  runtime --> mapping
  runtime --> io
  estimation --> mapping
  mapping -- LoopConstraint --> optimization
  preprocessing --> common
  mapping --> common
  optimization --> common
  io --> mapping
  io -- so3_math --> estimation
```

`estimation`, `runtime` and `ros` also use `common`, which holds only data types needed by
at least two subsystems. In `mapping/`, only `loop_closer` includes `optimization/`, and only its
`loop_constraint.hpp`; `optimization/` never includes `mapping/`. Each algorithm's parameter struct sits
in its own header; `ros/parameters.hpp` declares the ROS parameters and fills the structs.

**Runtime data flow** (who passes data to whom; not the same as the includes):

```mermaid
flowchart LR
  L[LiDAR message] --> C["LiDAR callback, ros/<br/>converts the message, then calls<br/>core LidarPreprocessor"]
  C -->|filtered ScanCloud + stamp| B[(MeasurementBuffer)]
  I[IMU message] --> D["IMU callback, ros/<br/>converts to ImuSample"] --> B
  B -->|MeasureGroup: one scan and its IMU samples| E["estimator thread: Estimator<br/>ImuProcessor, LioFrontend, PoseGraph"]
  E -->|keyframes| K[LoopCloser worker]
  K -->|LoopConstraint| E
  R[save request] --> E
  E -->|MapSnapshot| S["save callback: SavePoses, SaveMap"] --> F[(files)]
```

- **Preprocessing runs in the LiDAR callback**, before buffering. The estimator receives filtered scans
  and never includes `preprocessing/`.
- **IMU processing is part of the filter** (`estimation/`): it runs the prediction step, and deskewing uses
  the predicted poses.
- **Corrections go through the `Estimator`:** the pose graph returns corrected poses; the estimator hands
  them to the keyframes, the filter and the local map. Only the estimator thread writes this state.
- **Saving:** pending loops are flushed and the snapshot is taken on the estimator thread, in order with the
  scans; files are written from the immutable snapshot outside every estimator lock.

**Who uses what** (from 3.9):

| State | Thread |
|---|---|
| filter, local map, pose graph, keyframes, waiting GNSS factors | estimator thread; the `EstimatorWorker` owns the `Estimator`, the node sees it only as `const` inside the hooks |
| last state, paths, `mat_pre.txt` | estimator thread (hooks of `LaserMappingNode`) |
| message checks, frame names, extrinsic lookup, GNSS origin and conversion | callback group of the sensors: LiDAR, IMU, GNSS, `/tf_static`, extrinsic timer; one at a time |
| save directory, file writing, answer of the service | callback group of the saves: `/save_pose`, `/save_map`; one at a time |
| waiting measurements, save requests, stop flag | all, under the one mutex of the `EstimatorWorker`; never held while estimating, publishing or writing |
| candidate search and ICP | loop worker, on copies |

- **During a save** sensor messages are received and mapping goes on (D56). This needs an executor with at least two
  threads, like the one of `fastlio_sam_mapping`; with one thread, new messages wait until the files are written.
  Measured with a save held for 5 s: messages arrive at most 15 ms late (one thread: 4.9 s), 50 of 50 scans are processed meanwhile.
- **Several save requests** are handled one after the other, writing included, each with its own snapshot. The 20 s
  limit (D38) starts when a request is taken up. At most 10 wait per service, then the middleware drops the oldest.
- **When the node closes** (Ctrl-C, `SIGTERM`, or destroyed; D57):

```mermaid
flowchart LR
  A["waiting saves<br/>are refused"] --> B["gate closes: no new callback,<br/>running ones finish, a save with<br/>its files and its answer"] --> C["estimator thread:<br/>scan in progress finished,<br/>buffered data dropped"] --> D["middleware closes,<br/>node destroyed"]
```

  A save that has begun gets its answer, and one that waits for the estimator is answered with `success: False`.
  **Exception: a request that still waits behind another save when the node closes is not begun: no files and no
  answer.** The same holds for a request that arrives later. Clients therefore need their own time limit.

  No callback may call `rclcpp::shutdown()` or destroy its own node: closing waits for the callback.

## ROS 2 version

First the ROS layer was moved to ROS 2 Kilted without a change of behaviour (steps 1 to 10), then the code was
restructured into the library and the component (11 to 26). Every intended difference to `ros1-ref` is listed below.

**Environment:** the ROS 2 Kilted image of the parent workspace, unchanged: GTSAM 4.3.0 (Debian
package `ros-kilted-gtsam` 4.3.1-4, TBB on), Eigen 3.4.0, PCL 1.14.0, Boost 1.83, gcc 13.3.0,
CMake 3.28.3. Results therefore differ from the ROS 1 reference by the port and these library
versions together.

**Status:**

| Step | Content | State |
|---|---|---|
| 1 | ament `package.xml` and `CMakeLists.txt`, message and service generation, `ikd_Tree` | done |
| 2 | preprocessing (`preprocess`): ROS 2 cloud type, Livox handler removed | done |
| 3 | IMU and common code (`IMU_Processing.hpp`, `common_lib.h`): ROS 2 types, stamp conversion with ROS 1's arithmetic | done |
| 4–6 | `laserMapping`: parameters, topics, services, TF, executor and main loop, shutdown; extrinsic checks; GNSS as a build option; CMake executable and install | done |
| 7 | launch file `mapping_husky_sim.launch.xml` and ROS 2 parameter file `husky_sim.yaml`, installed to `share/` | done |
| 8 | lock the data shared by the main and loop threads (U6, D7) | done |
| 9 | replay tools: startup check `tools/start_check_ros2.py`, readiness gate `tools/replay_ready_ros2.py`, runner `tools/replay_ros2.sh` | done (2.4.8: 3/3 confirmation runs main) |
| 10 | insert pending loop factors before saving (U5, D17): helpers `optimizeGraph`, `correctKeyPosesFromEstimate`, then `flushPendingLoops` | done (P0.5 2.7) |
| 11 | phase 3 regression comparator `tools/compare_runs_ros2.py` against the frozen baseline (`0221db1`, runs `N_1`–`N_5`) | done (P0.5 3.0, accepted 2026-12-21: 33 + 47 validation checks) |
| 12 | build structure: headers safe in several translation units, ikd-Tree and IKFoM in `third_party/` (SYSTEM includes), ROS-free static library `fast_lio_sam_core` with the IKFoM process model (`include/fast_lio_sam/core/`, `src/core/`) | done (P0.5 3.1: 5 of 5 replays IDENTICAL to `N_1`) |
| 13 | LiDAR preprocessing in the ROS-free core (P0.5 3.2) | done: feature extraction removed (D18), empty-scan guard (D19), core `LidarPreprocessor` and ROS conversion with unit tests, `preprocess.cpp/.h` removed (D20, D21); 3 of 3 replays IDENTICAL to `N_1` |
| 14 | IMU processing in the ROS-free core (P0.5 3.3) | done: filter state and SO(3) functions moved to `core/estimation/` (from `use-ikfom.hpp`, `so3_math.h`; unused `StatesGroup`, `RotMtoEuler`, `skew_sym_mat` dropped); core `ImuProcessor` with known-motion unit tests, used by the node (`IMU_Processing.hpp` removed, D22); scans without new IMU samples skipped (D23); 3 of 3 replays IDENTICAL to `N_1` |
| 15 | local map and LiDAR-inertial front end in the ROS-free core (P0.5 3.4) | done: timing log removed (D24); core `LocalMap`, point-to-plane functions and `LioFrontend` with unit tests, used by the node (D25–D28); unused map topics removed, map fallback values changed (D29); 3 of 3 replays: all estimator outputs IDENTICAL to `N_1` |
| 16 | keyframes and pose graph in the ROS-free core (P0.5 3.5) | done: core `KeyframeStore` (consistent snapshots, immutable clouds) with cloud transform and submap building, core `PoseGraph` (iSAM2, same factors, weights and updates as before), both with unit tests and used by the node; invalid GNSS input and invalid loops refused (D30, D31); GNSS stays optional. 3 of 3 replays: all estimator outputs IDENTICAL to `N_1`. GNSS build: one synthetic drive with the code before and after gives the same factors and outputs |
| 17 | loop closure in the ROS-free core (P0.5 3.6) | done: one `LoopConstraint` type (keyframe numbers, relative pose, variance) with one validity rule, used for the loop queue and by `PoseGraph`; pose-to-matrix conversions written out in `float` (PCL's use a `float` or `double` `sin`, depending on include order); core `LoopCloser` (candidate search, ICP, loop queue, own worker) with unit tests, used by the node, which only logs and publishes; unusable parameters refused (D32). 4 of 4 replays: all estimator outputs IDENTICAL to `N_1`. ThreadSanitizer, two replays, the second with a save that inserts a loop: 0 races between the estimator and the loop worker |
| 18 | saving in the ROS-free core (P0.5 3.7) | done: a save flushes pending loops, copies what it needs (`MapSnapshot`) and writes the files from the copy (core `SavePoses`, `SaveMap`, with unit tests). Still on the estimator thread until 3.9. Unusable requests refused, failed writes reported (D33, D34). 4 of 4 replays: all estimator outputs and saved files IDENTICAL to `N_1` |
| 19 | estimator in the ROS-free core (P0.5 3.8) | done: core `Estimator` owns filter, local map, keyframes, pose graph and loop closer, with unit tests; called from the main thread until 3.9, once to process a scan and once to add it to the map. 4 of 4 replays: all estimator outputs and saved files IDENTICAL to `N_1`; one GNSS drive equal to the one of 3.5 |
| 20 | estimator thread (P0.5 3.9) | done: core `MeasurementBuffer` (scans, IMU samples and GNSS positions until a scan is complete) and `EstimatorWorker` (owns the estimator and its thread; a waiting save can be cancelled, a begun one is always finished), both with unit tests and used by the node (D36–D40). 4 of 4 replays: all estimator outputs and saved files IDENTICAL to `N_1`, also with a save in the middle of the drive, whose map holds exactly the keyframes of that moment. The six loop insertions (keyframes, relative pose, weights) equal those of P0.5 2.7 bit by bit; one GNSS drive equal to the one of 3.5. ThreadSanitizer, one replay with two saves: 0 races between executor, estimator and loop worker. 10 startup, 13 save and 8 shutdown cases pass (exit within 0.1 s) |
| 21 | node class and parameters (P0.5 3.10) | done: `LaserMappingNode` holds topics, services, TF and logging; `ros/parameters` declares the 44 remaining parameters with upstream's names and defaults, `ros/visualization` builds paths, markers and clouds as messages, both with unit tests; `laserMapping.cpp` is only `main` (D41–D43). 4 of 4 replays: all estimator outputs and saved files IDENTICAL to `N_1`; all other published topics equal to those of the 3.9 node under the same subscriptions; one GNSS drive equal to the one of 3.5; 16 startup, 13 save and 8 shutdown cases pass |
| 22 | behaviour fixes and snapshot LiDAR (P0.5 3.13) | done: D44–D48, one commit each, every one compared with the state before it; 129 unit tests; new reference runs `M_1`–`M_3` instead of `N_1`; one criterion of the map rebuild failed and was accepted by exception (D47); 19 startup and 13 save cases pass |
| 23 | LiDAR–IMU extrinsic from TF (P0.5 3.14) | done: lookup, frame rules and deadline with unit tests, waiting scans in the worker, 42 parameters left (D49, D50). 138 unit tests; control run with the old numbers IDENTICAL; 17 startup and frame cases, 19 startup and 13 save cases pass |
| 24 | plane test for map points on a line (P0.5 3.17) | done: `FitPlane` refuses five map points that could lie on a line (D51). 143 unit tests; five replays IDENTICAL to the validated scratch version. New reference runs `P_1`–`P_3` beside `T_1`–`T_3` |
| 25 | correct saving (P0.5 3.12) | done: attitudes, front-end poses, answer of `/save_pose`, save directory, poses and map of one state (D52–D55). 146 unit tests, 29 save cases. New reference runs `W_2`–`W_4` beside `P_1`–`P_3`: only the declared differences in two pose files. Three `/save_map` calls while driving: every set consistent and complete for its own moment |
| 26 | executor, callback groups, component (P0.5 3.11) | done: `CallbackGate`; two callback groups and two executor threads, orderly closing, answers sent by the node itself (D56–D60); component (D61); `main` waits for the signal thread (D62). 150 unit tests. 17 replays, program and both containers, IDENTICAL to `W_2`. 41 closing cases, 26 with a failing or late answer, 600 nodes closed under load. Response compared with before: median 7.3 instead of 7.5 ms, p95 9.2 instead of 9.6 ms; CPU time 9 % and peak memory 17 % lower. ThreadSanitizer: see "Known issues" |
| 27 | live acceptance in Gazebo (P0.5 3.15) | done: two runs with the simulation, all criteria met in both. Largest error 92 mm and 1.04°, nothing lost across two pauses of 10 s, whole scan p95 9.9 ms, 12 of 12 saves complete. See "Live operation in Gazebo" |
| 28 | accuracy on a long closed loop (P0.5 gate) | done: 169 m through a warehouse, one attempt, 17.0 mm against a limit of 121.9 mm. See "Accuracy on a long closed loop" |

**Differences from `ros1-ref` so far:**

| | Difference | Why |
|---|---|---|
| D1 | C++17 instead of C++14 | rclcpp needs it |
| D2 | Livox input removed (`avia_handler`, its `process` overload, `livox_pcl_cbk`); `lidar_type` 1 is refused when the node starts (exit 1) | no Livox message package in the Kilted image |
| D3 | GNSS input behind the CMake option `FAST_LIO_SAM_GNSS` (default `OFF`); with it on, GeographicLib is needed (Ubuntu's find module in `/usr/share/cmake/geographiclib`); the GNSS parameters are declared either way | GeographicLib is not in the image |
| D4 | service types `SaveMap` and `SavePose` (were `save_map`, `save_pose`); service names and fields unchanged | ROS 2 interface names must be CamelCase |
| D5 | no Python link, no `matplotlibcpp.h` search, no `#include <Python.h>` | nothing uses them |
| D6 | one `SingleThreadedExecutor` with `spin_some()` in the main loop; both loops sleep on wall-clock rates (`rclcpp::WallRate`) | ROS 2 API; loops and services no longer stall when the bag clock stops (U2). The executor was replaced by D56 |
| D7 | data shared by the main and loop threads under `mtx`: a new keyframe's poses, cloud and LiDAR–IMU extrinsic, and after a loop the correction of all keyframe poses, are published in one locked block in `saveKeyFramesAndFactor` (`correctPoses` only rebuilds the path); `addLoopFactor` swaps the loop queues out under the lock; the scan end time is published under the lock; the loop thread copies poses, clouds, scan time and extrinsic in one locked snapshot and runs ICP outside the lock; `transformPointCloud` takes the extrinsic as parameters; `startFlag` is `std::atomic<bool>`. With `extrinsic_est_en: true` the loop thread uses the extrinsic of the latest keyframe (upstream read the current state without a lock). Since P0.5 3.5 the keyframes are in `KeyframeStore` with its own lock: one `Publish` call per keyframe, and the loop thread takes its snapshot together with the scan time under `mtx` (lock order: `loopPassMtx`, `mtx`, store); `TransformCloud` replaces `transformPointCloud`. Since P0.5 3.6 both locks are private members of `LoopCloser` (`pass_mutex_` for `loopPassMtx`, `mutex_` for `mtx`, same order), the queue and the scan time are behind `TakeLoops` and `SetScanTime`, and `Stop` replaces `startFlag`. Since P0.5 3.8 `Estimator` owns `KeyframeStore` and `LoopCloser`; its destructor ends the worker | upstream data races (U6): ThreadSanitizer finds 40 main/loop races before and 0 after; snapshot checks clean on 20 instrumented replays and on one with `extrinsic_est_en: true` |
| D8 | stamps converted by `StampToSec` / `SecToStamp` in `ros/message_conversion.hpp`, which copy ROS 1's `toSec()` / `fromSec()` arithmetic (identical on 565,567 test values); `ROS_ASSERT` becomes `assert` (active, as upstream builds without `NDEBUG`) | rclcpp's own `seconds()` differs from ROS 1 in the last bit for 24.6 % of random stamps |
| D9 | publishers and subscribers keep upstream's topics and depths (reliable, volatile) | match the recorded bag's QoS |
| D10 | parameter names with `.` instead of `/` (`common.lid_topic`), read once at start by `declare_parameter` | ROS 2 parameter naming |
| D10 | parameter names with `.` instead of `/` stay as in the YAML sections; `husky_sim.yaml` gains the `/**: ros__parameters:` wrapper and decimal points on values read as `double` or `float` (`blind`, `fov_degree`, `extrinsic_R`, `z_tollerance`, `rotation_tollerance`, `globalMapVisualizationPoseDensity`) | rclcpp refuses an integer for a floating-point parameter |
| D12 | XML launch: parameters inside `<node>`; `use_sim_time` a node parameter set from a launch argument (default `true`); no RViz until an RViz 2 config exists; the `velodyne16` launch and config stay in ROS 1 format (not ported, not usable here; to be removed with the next change) | ROS 2 launch |
| D11 | TF through `tf2_ros::TransformBroadcaster` created on the node | `tf` does not exist in ROS 2 |
| D13 | `ikd_Tree` and `preprocess` installed as shared libraries next to the executable | ROS 2 runs from the install space |
| D14 | ROS handles released and `rclcpp::shutdown()` called on every exit path | otherwise the process aborts in Zenoh after `main` returns |
| D15 | GNSS extrinsics read only with GNSS on, after the checks below | upstream read past empty vectors when not configured |
| D16 | LiDAR–IMU extrinsics (`mapping.extrinsic_T`, `mapping.extrinsic_R`) checked: 3 and 9 finite values, max\|RᵀR − I\| ≤ 10⁻³ and \|det R − 1\| ≤ 10⁻³ (`kRotationTolerance`); missing or invalid values stop the node with an error, never replaced by identity or zero. *Since D49 only for the GNSS extrinsic; the LiDAR's comes from TF* | same out-of-bounds read as D15 when the parameter is missing |
| D17 | **behaviour change (U5):** `/save_pose` and `/save_map` first call `flushPendingLoops()`. It waits for a running loop pass (`loopPassMtx`, held by the loop thread around each pass), evaluates the last keyframe once, inserts any queued loop factor, runs the same iSAM2 updates as at a loop keyframe, corrects all keyframe poses, moves the filter pose rigidly with the last keyframe (T_c' = T_ln·T_lo⁻¹·T_c; velocity, biases, gravity and P kept), and rebuilds the path and the ikd-Tree. With nothing pending it changes nothing. Lock order: `loopPassMtx`, then `mtx`. Since P0.5 3.6 the flush holds the lock from `LoopCloser::Pause` until the map is rebuilt. Since P0.5 3.8 `Estimator::TakeSnapshot` does the flush and the copy | an accepted loop was otherwise lost from the saved result. On `smoke_loop_A`: loop (37,4) inserted once, before the files are written; everything before the save byte-identical to `9de4452`; no-pending case byte-identical |
| D18 | **capability removed:** LOAM-style feature extraction (`give_feature` and its helpers). `feature_extract_enable` stays declared (default `false`) and `true` stops the node at startup (exit 1) | never used here: FAST-LIO2 registers raw points directly; the code read a threshold (`disB`) that was never set |
| D19 | **bug fix:** `UndistortPcl` returns after IMU propagation when no point is left after filtering; the scan is skipped (no `/Odometry` for it) and the next one continues from the predicted state. | upstream wrote before the start of the empty cloud: heap corruption and abort |
| D20 | **new preprocessor, same output for valid scans:** `core::LidarPreprocessor` with the ROS conversion `ros::PreprocessScan` replaces upstream's `Preprocess`. Non-finite points are ignored before any use of their coordinates; rings ≥ `scan_line` are dropped when times come from the azimuth; a message with no points, or with every point filtered out, gives one warning with the scan time and that scan is skipped; the cloud's `width × height` equals its number of points | upstream read past the end of an empty cloud (crash) and indexed its ring arrays unchecked. Valid scans: bit-identical points on 2,800 synthetic clouds, replays IDENTICAL to `N_1` |
| D21 | **refused at startup (exit 1):** `lidar_type` other than 2, 3, 4 and, since D48, 5; `point_filter_num`, `scan_line` or `scan_rate` below 1; `blind` negative or not finite | upstream printed an error per scan or computed with the invalid value |
| D22 | **interface removed:** `msg/Pose6D.msg`. The core `ImuProcessor` replaces `ImuProcess` and keeps its predicted poses in a private struct; same output. IMU messages are converted to `ImuSample` in the callback. The upstream default process noise (`process_noise_cov`) is gone: the configured noise overwrote it before every prediction | the message was only an internal container; no package in the workspace uses it |
| D23 | **bug fix:** a scan without IMU samples newer than the last prediction (none, or all at or before its end) is skipped with `LiDAR scan <time>: no new IMU samples, scan skipped`. No earlier cloud is matched again; the filter, the last prediction time and the last IMU sample stay unchanged; the next scan continues from them, and its deskewing uses the real start time of the gap | upstream matched the previous scan again (no samples), or predicted without IMU input, i.e. in free fall (only old samples, after a clock reset for example) |
| D24 | **capability removed:** the timing log (`Log/fast_lio_time_log.csv`, the `[ mapping ]` console line, the contents of `mat_out.txt` and `pos_log.txt`). `runtime_pos_log_enable` stays declared (default `false`) and `true` stops the node at startup (exit 1). The three files that were empty without it (`mat_out.txt`, `dbg.txt`, `pos_log.txt`) are still created | measurements belong in tools, not in the estimator. Its arrays took 69 MB, and one of them was written on every scan even when the log was off, past its end after 720,000 scans |
| D25 | **invalid input:** the plane fit refuses points without a finite plane (for example five equal points at the origin). Valid input gives bit-identical planes | upstream returned NaN coefficients, which only the later distance gate rejected |
| D26 | **behaviour change:** `/save_map` no longer changes the mapping of later scans. The scan voxel filter belongs to `LioFrontend`; saving has its own | upstream shared one filter: a save left it at `mappingSurfLeafSize` (0.4 m) or the requested resolution instead of `filter_size_surf` (0.5 m). Measured with one save during `smoke_loop_A`: keyframes moved by up to 32 mm per axis (88 mm after optimisation) and one loop joined (37,5) instead of (37,4); with the change all outputs are IDENTICAL to `N_1` |
| D27 | **bug fix:** after a loop closure the map is replaced by a new ikd-Tree (`LocalMap::Rebuild`) instead of `KD_TREE::reconstruct()`; same map | `reconstruct()` deletes the tree while its own thread may still be rebalancing it (use after free, reproduced in a unit test; not observed in the node) |
| D28 | **bug fix:** the match buffers grow with the scan. Console only: `No Effective Points!` appears at most once per scan, `featsFromMapNum` prints one number | upstream wrote past fixed arrays above 100,000 points per scan, and past the end of cleared clouds |
| D29 | **interface removed:** topics `/Laser_map` and `/cloud_effected`, parameter `visulize_IkdtreeMap`. **Defaults changed:** `cube_side_length` 1000 m and `mapping.det_range` 100 m (were 200 and 300), used only when no launch file or YAML sets them | no node in the workspace subscribes to them, and `/cloud_effected` was never published. With 200 / 300 the map box moves on every scan and deletes map points, even at rest; it is stable only for `cube_side_length` > 3.5 × `mapping.det_range` |
| D30 | **invalid input (GNSS build only):** a `NavSatFix` without a fix (status below 0, also the message default -2 "unknown"), with a non-finite latitude or longitude, a latitude beyond ±90°, or without an altitude while `useGpsElevation` is on is skipped before it can set the origin, the buffer or `/gnss_path`. When a measurement is used, its variances must be finite and at least 0, checked before the floor of 1 m². A refused measurement does not count for the 5 m rule and causes no extra optimisation; the next buffered one is tried | upstream checks nothing: NaN passes every threshold, an invalid first message makes the origin invalid for the whole run, and the floor turns a negative variance into a valid one |
| D31 | **invalid input:** a loop whose ICP fitness is 0 or not finite, or whose relative pose is not finite, is refused with a warning before it is queued, logged, drawn or marked as closed | the fitness is the variance of the loop on all six axes: 0 would be a hard constraint that overrides all other factors. Not observed (smallest recorded value 0.0125 m²). A fitness just above 0 is still accepted with its full weight, as upstream |
| D32 | **invalid input:** with loop closure enabled, the node stops at startup with exit 1 unless `loopClosureFrequency` and `mappingSurfLeafSize` are finite and above 0, the clock can represent the resulting period, and `historyKeyframeSearchNum` is not negative | such values gave an unusable worker period, voxel grid or an always empty submap. 10 of 10 startup cases. Valid configurations are unchanged |
| D33 | **invalid input:** `/save_map` is refused (error in the log, `success: False`) if the voxel size it would use is not finite or below 0.01 m, the supported minimum. This covers the requested `resolution` and, for 0, `mappingSurfLeafSize`. Both services are refused if `HOME` is not set. Checked before pending loops are flushed or a file is opened | undefined behaviour in PCL's voxel filter and in the path before |
| D34 | **failed saves:** a file that cannot be opened, written or closed gives one error in the log and `success: False`; the node goes on. Files written before stay. The line counting clouds during a map save is gone | `/save_map` ended the node with an uncaught exception, `/save_pose` did not notice failed writes |
| D36 | *(replaced by D57)* the signal handler only stores the signal in lock-free atomics; the main loop logs `catch sig` | the signal can interrupt any thread, also one that is logging or allocating |
| D37 | `map_global_optimized` is stamped with the last processed scan | before: the last scan looked at, which could still wait for IMU data |
| D38 | a save that the estimator has not begun within 20 s, or before shutdown, is refused: error in the log, `success: False`, nothing flushed or written. A begun save is always finished | the services now wait for another thread |
| D39 | **bug fix:** when the LiDAR time goes back, waiting scans are dropped together with their times, and the mean scan duration starts again | before, every later scan got the time of an older one. Not full support of a clock reset: filter and graph keep their state |
| D40 | **bug fix:** `SIGTERM` ends the node like `SIGINT` | it aborted the node (exit 134): the rate of the main loop throws once rclcpp has shut down |
| D41 | **parameters removed**, without effect before: `map_file_path`, `common.time_sync_en`, `filter_size_corner`, `mapping.fov_degree`, `odometrySurfLeafSize`, `mappingCornerLeafSize`, `z_tollerance`, `rotation_tollerance`, `mappingProcessInterval`, `surroundingKeyframeDensity`, `surroundingKeyframeSearchRadius`, `surroundingKeyframeSize`, `useImuHeadingInitialization`, `savePCD`, `feature_extract_enable`, `runtime_pos_log_enable` | ROS 2 ignores such keys in old configuration files without a message. The last two still stop the node if a configuration enables them |
| D42 | **feature removed:** `pcd_save.*` and `PCD/scans.pcd`. An enabled `pcd_save.pcd_save_en` gives a warning | it kept every scan in memory until the end (about 85 MB for the 40 s bag). Keyframe clouds and trajectories are still kept and grow with the drive. `/save_map` gives the map |
| D43 | the always empty files `mat_out.txt`, `dbg.txt`, `pos_log.txt` and `imu.txt` in `Log/` are no longer created; shorter log messages when saving | `mat_pre.txt` stays, the replay tools need it |
| D44 | **bug fix:** deskewing moves the earliest point of a scan once | `break` ended only the inner loop, so that point was moved again for every earlier IMU interval (3.3 m error in the unit test; 406 of 407 scans of `smoke_loop_A` affected). **From here on the outputs differ from `N_1`**; all estimator outputs equal the run of P0.5 3.3 with the same fix bit by bit, with the same six loops, 405 outputs and 38 keyframes as `N_1`. New reference runs: `D_1`–`D_3` |
| D45 | **bug fix:** deskewing uses the real time between the last scan end and the scan start in every scan, not only after a skipped one; if scans overlap, the first IMU interval also takes the points before it | the pose at the last scan end counted as time 0 of the new scan. A pause or overlap of 1 ms gives 7 to 8 mm error for the points before the first IMU sample (unit test, 0.88 rad/s, 9.4 m). `smoke_loop_A` is unchanged: its snapshot scans never use this pose |
| D46 | **bug fix:** `/Odometry`: orientation from the state after the graph correction, like the position; covariance of the same scan, in ROS's order (position, then rotation) and about the fixed axes of `camera_init`, cross terms included. `/path` and `/tf` carry the same pose | after a loop, position and orientation came from different states (up to 0.0076° on `smoke_loop_A`); each message had the covariance of the scan before, with rotation first. The filter's rotation error is about the body axes, so the matrix is transformed with `J = diag(I, R)`. Saved files unchanged |
| D47 | **behaviour change:** with `recontructKdTree`, the local map is rebuilt after every graph correction, the first one included; its voxels have the size of the local map (`filter_size_map`) instead of the one for display; each cell of `globalMapVisualizationPoseDensity` uses its own keyframe nearest to the mean position of its keyframes; the current scan enters the new map completely. The node refuses a `globalMapVisualizationPoseDensity` that is not finite and above 0 | the first correction left the map at the old poses; the 1 m map had less than half the points (about 915 instead of 1,970 to 2,000), and the first scan after a rebuild lost matches (79 to 92 % of its points matched, now 94 to 96 %); the keyframe with the mean number could lie in another cell. `smoke_loop_A`: same six loops, error against ground truth 18.3 mm RMS (before: 21.4 mm), one drive, so no general claim. Criteria set beforehand, for the mean number of matched points in the 5 scans after a correction: at least 90 % of the 5 scans before it: met at all five (100.1 to 101.5 %); **more than with the old rebuild: FAILED, accepted by exception**: +24.0, −1.6, −0.6 and +5.2 points of about 830 at the second to fifth correction. New reference runs: `M_1`–`M_3` |
| D48 | **new:** `preprocess.lidar_type: 5` for LiDARs that measure all points at the message stamp, like Gazebo's `gpu_lidar`. Only x, y, z and intensity are read, every point gets 1 µs, and points that are not finite are left out before the decimation. `husky_sim.yaml` uses it | simulated scans can be used without an adapted bag. The raw recording and the adapted `smoke_loop_A` give the same results, IDENTICAL to `M_1` (type 2 on `smoke_loop_A`) |
| D49 | **behaviour change:** the LiDAR–IMU extrinsic comes from `/tf_static` (`lookupTransform(imu_frame, lidar_frame)`, p_imu = R p_lidar + t). The frame names are those of the first message of each sensor. `mapping.extrinsic_T` and `mapping.extrinsic_R` are removed; a configuration that still sets them is refused at startup. A message whose `frame_id` changes later is refused with an error, mapping goes on | the URDF is the only place for the mounting; a moving joint in between is not accepted. With the old numbers sent through TF, all outputs are IDENTICAL to `M_1`. The URDF's values differ from them by 1.3 µm and 0.0005°; the results then differ by at most 64.9 mm and 0.97° (this drive amplifies tiny differences), same keyframes and loops. New reference runs: `T_1`–`T_3` |
| D50 | **new:** scans, IMU samples and GNSS positions wait in the worker until the extrinsic is known. From 10 s after the first LiDAR message on (`kExtrinsicTimeout`, computer time), no extrinsic is accepted: one error, exit 1. Empty or equal `frame_id`s of IMU and LiDAR end the node at once. Sensors that really share a frame need two names and an identity transform on `/tf_static` | TF may arrive after the first scans. Checked with TF 3 s late: outputs and consumed measurements the same as without delay. tf2 returns the identity for equal names without knowing the frame |
| D51 | **behaviour change:** a plane is fitted only if the five map points cannot be explained as a line: the sum of their squared offsets from the main line must reach 0.02246 m² (`kMinSpreadOffLine`, 22.46 × `kPointVariance`; chi-square with 6 degrees of freedom at 99.9 %). Not a parameter | far away, one LiDAR ring has no neighbours, and a plane through points on a line can turn freely around it. Such planes held the heading back at the start of a turn in place: 28 to 41° lost. With the test, on the same two recordings: largest heading error in the turn below 1.1°. On `smoke_loop_A`, error against ground truth: rotation 0.47 instead of 0.88° RMS, position 41 instead of 47 mm RMS. **Three criteria of the comparison with `T_1` FAILED, accepted by exception:** 133.1 mm (limit 100), 2.519° (limit 1.305), 32 of 38 keyframes matched; the six loops are the same. Cost: 0.6 to 0.8 ms per scan on one core. One simulated world and LiDAR, so no general claim |
| D52 | **bug fix:** `optimized_pose.txt` holds the attitude of the keyframes. Roll, pitch and yaw now mean the same in every stored pose, `R = Rz(yaw) Ry(pitch) Rx(roll)`, as in `transformations.pcd` | upstream wrote these Euler angles as if they were a rotation vector; both agree only if a single angle is not zero. On `smoke_loop_A`: wrong by 0.11° on average and 0.24° at most, now equal to `transformations.pcd` within the 6 decimals of the file. Positions unchanged. In `without_optimized_pose.txt`, 2 of 480 numbers change by one in the last digit |
| D53 | **bug fix:** `without_optimized_pose.txt` is filled whatever `publish.path_en` is | upstream kept these poses only while publishing paths; the file was empty otherwise |
| D54 | **bug fix, U1 and U9:** `/save_pose` answers `success: True` if all files were written. Both services save into `$HOME/<destination>`, or `$HOME/<savePCDDirectory>` for an empty destination, and create the directory. `maps` and `/maps` mean the same. **A `..` in the path is refused**, before anything is created or loops are inserted | upstream answered `False` always, needed an existing directory and joined `$HOME` and the text without a `/`. With automatic creation, `..` could write outside `$HOME`; `/../x` worked before if the directory existed. Only the text of the path is checked: symbolic links are followed as before, so a link inside `$HOME` can lead outside |
| D55 | **new:** `/save_map` also writes the three pose files, from the same copy of the state as the map. It overwrites pose files in the same directory | poses and map from two calls could describe two different states while driving |
| D56 | **behaviour change:** two callback groups, sensors and saves, in a `MultiThreadedExecutor` with two threads (one per group, not a parameter). Within a group nothing overlaps | before, one thread ran every callback, so no sensor message was received while a save wrote its files |
| D57 | **behaviour change:** SIGINT and SIGTERM are handled by `rclcpp` (`signal_handler(SIGINT/SIGTERM)` in the log instead of `catch sig`). Before the middleware closes, the node cancels waiting saves, closes a gate (`CallbackGate`) that keeps late callbacks out and waits for the running ones, and stops the estimator thread; the destructor does the same, once in all | an executor can start a callback, or still be in one, while the node goes away. A save that has begun is finished, and its client gets the answer |
| D58 | **behaviour change:** a failed start (no extrinsic in time, unusable frame names: D49, D50) no longer throws out of a callback. One `FATAL`; the node ignores sensor data and refuses saves. `fastlio_sam_mapping` still ends with exit 1 | an exception would end every node of a shared process |
| D59 | `/tf_static` is read by an own subscription of the sensor group, with the same QoS as `tf2_ros::TransformListener`; it ends when the extrinsic is known | the callback of the listener belongs to the listener, not to the node: it could still be started after the listener was destroyed. Not observed |
| D60 | **bug fix:** the node sends the answer of a save itself, and only once. If sending fails, there is one error with the service, the outcome of the save and the reason; files and mapping are not affected | `rclcpp` throws if sending fails for any reason but a timeout, and ended the node. A second attempt cannot help: `rmw_zenoh_cpp` 0.6.10 has then forgotten the request, sends nothing and reports success |
| D61 | **new:** the node is a component, `fast_lio_sam::ros::LaserMappingNode`, in the shared library `libfast_lio_sam_ros.so`. `fastlio_sam_mapping` uses the same library and keeps its own `main` | it can run in a container with other nodes. The estimator code is now in the library: a checksum of the program alone no longer tells which estimator ran |
| D62 | **bug fix:** after a signal, `fastlio_sam_mapping` waits for the signal thread of `rclcpp` (`shutdown` of the context) before it destroys the node; `rclcpp::shutdown()`, which also removes the signal handlers, comes last | `rclcpp::ok()` turns false before that thread is finished, and it still changed a table of the node. With the thread held for 100 ms, `main` used the table at the same time in 10 of 10 closings, now in 0 of 10. No crash was observed |

Build settings are otherwise upstream's: its `CMAKE_BUILD_TYPE "Realese"` matches no build type, so
the code is compiled with `-O3` and without `NDEBUG` whatever colcon passes, as in ROS 1.

**Build** (inside the workspace container, in `~/ws`):

```shell
colcon build --packages-select fast_lio_sam
source install/setup.bash
ros2 interface show fast_lio_sam/srv/SaveMap
ros2 launch fast_lio_sam mapping_husky_sim.launch.xml
ros2 bag play --clock 100 -d 2 <adapted ROS 2 bag>    # second shell: manual example only (see below)
# GNSS input (needs libgeographiclib-dev, not in the image):
# colcon build --packages-select fast_lio_sam --cmake-args -DFAST_LIO_SAM_GNSS=ON
```

The fixed 2 s delay above is a manual example for a quick look: it does not check that the node is
subscribed before playback, nor that the run started on the right scan. The validated regression
procedure (P0.5 2.4) is `tools/replay_ros2.sh BAG RUN_DIR`: it starts playback only once the graph is
ready, bounds every step and checks the outputs against the bag; use it for every result that is
compared or reported.

**As a component** (from 3.11). Same node, same library, same results; tested launch file:

```xml
<launch>
  <node_container pkg="rclcpp_components" exec="component_container_mt" name="box" namespace="">
    <param name="thread_num" value="2"/>
    <composable_node pkg="fast_lio_sam" plugin="fast_lio_sam::ros::LaserMappingNode" name="laserMapping">
      <param name="use_sim_time" value="true"/>
      <param from="$(find-pkg-share fast_lio_sam)/config/husky_sim.yaml"/>
      <param name="point_filter_num" value="4"/>
      <param name="max_iteration" value="3"/>
      <param name="filter_size_surf" value="0.5"/>
      <param name="filter_size_map" value="0.5"/>
      <param name="cube_side_length" value="1000.0"/>
    </composable_node>
  </node_container>
</launch>
```

| | `fastlio_sam_mapping` | `component_container` | `component_container_mt` |
|---|---|---|---|
| executor threads | 2 | 1 | `thread_num`: at least 2 (default: one per core) |
| sensor data during a save | received | waits until the files are written | received |
| unloading during a save | - | is handled after the save | waits until the save is written and answered |
| failed start (D58) | exit 1 | container goes on; the node does nothing until it is unloaded | the same |
| unusable parameters | exit 1 | the node is not loaded | the same |

Load it once per process: `Log/mat_pre.txt` is one fixed file. There is no launch file for it in the package.

**Live operation in Gazebo** (P0.5 3.15; the simulation is a package of the parent workspace):

```shell
ros2 launch uwb_cslam_sim sim.launch.xml            # simulation, starts the Zenoh router too; gui:=false without window
ros2 launch fast_lio_sam mapping_husky_sim.launch.xml       # second shell, while the robot stands still
```

Let the robot stand still for some seconds after the start of the node: the IMU initialisation needs it. Two runs of 77 s with the final
build, each with a straight line, a full turn in place, the way back and a circle; estimate from the start pose, no alignment:

| | Limit | Run 1 | Run 2 |
|---|---|---|---|
| largest error of all outputs | 300 mm, 5° | 90 mm, 0.97° | 92 mm, 1.04° |
| full turn in place, turned angle | 3.6° | -0.08° | -0.15° |
| error at the end | 1 m, 5° | 39 mm, 0.37° | 42 mm, 0.44° |
| scans and IMU samples lost, also across two pauses of the simulation (10 s each) | 0 | 0 | 0 |
| processing of a whole scan, p95 / largest | 100 ms | 9.6 / 47 ms | 9.9 / 48 ms |
| scans waiting | 5 | 1 | 1 |
| saves complete and consistent, one of them still being written at Ctrl-C | 6 | 6 | 6 |

- **What this does not show:** live operation in other worlds, on other terrain, with other LiDARs or for longer than 77 s, the component in a
  container, GNSS. The plane test (D51) was chosen with recordings of the same drive and world. A longer drive in another world: next paragraph, as a replay.
- **A time reset of the simulation is not supported.** After a reset in Gazebo, restart the node. Pausing is fine.
- A save that inserts a loop moves the current pose by the correction (15 and 16 mm in these runs), and the next scan by some more millimetres (10 and 6 mm).

**Accuracy on a long closed loop** (P0.5 gate, 2026-12-30). Replay of a recording from Gazebo: 169.0 m in 395 s at 0.5 m/s through a
warehouse, eight turns in place, back at the start and a second time through the middle aisle. Error = RMS position error of `base_link` at the
keyframes after rigid alignment. The limit was written down before the only run: ROS 1 + 100 mm.

| | Limit | ROS 1 (`ros1-ref`) | ROS 2 |
|---|---|---|---|
| **219 keyframes, RMS** | below 121.9 mm | 21.9 mm | **17.0 mm** |
| 219 keyframes, largest | - | 45.4 mm | 30.5 mm |
| all 3,949 outputs, RMS / largest | - | 21.6 / 54.0 mm | 17.9 / 35.5 mm |
| all outputs from the first pose, no alignment, largest / end | - | 105.2 / 22.3 mm | 72.9 / 23.0 mm |
| heading error from the first pose, largest | - | 0.20° | 0.16° |
| loops accepted | - | 64 | 64 |

- One run each, so the smaller number of ROS 2 is no proof of an improvement.
- **It does not show what loop closure is worth:** the drift was already small, the graph moved no keyframe by more than 23 mm.
- Simulation, one LiDAR, flat ground, indoor. Forest, uneven ground and real data are open.

**Rebuild and check the reference.** The checksums only appear with exactly these folders, because the source path is compiled into the
library (`ROOT_DIR`); the estimate does not depend on it.

```shell
# host
mkdir -p ~/ref_ws/src ~/ref_runs && cd ~/ref_ws/src
git clone <this repository> fast_lio_sam && git -C fast_lio_sam checkout ros2-reference
docker run --rm -it --cpuset-cpus=0-15 -v ~/ref_ws:/home/dev/ws -v ~/ref_runs:/r -v <results folder>:/results:ro ros_docker:kilted-zenoh
# container
source /opt/ros/kilted/setup.bash && cd ~/ws && colcon build --packages-select fast_lio_sam
colcon test --packages-select fast_lio_sam && colcon test-result --test-result-base build/fast_lio_sam
sha256sum install/fast_lio_sam/lib/fast_lio_sam/fastlio_sam_mapping install/fast_lio_sam/lib/lib{fast_lio_sam_ros,ikd_Tree}.so
source install/setup.bash && src/fast_lio_sam/tools/replay_ros2.sh /results/bags/p0.5/smoke_loop_A /r/check_1
python3 src/fast_lio_sam/tools/compare_runs_ros2.py /results/fast_lio_sam/p0.5/phase3/3.12/runs/W_2 /r/check_1
```

Expected: 0 warnings; 168 tests (150 unit tests and the 18 programs that hold them); `43e744f8…`, `78c4c538…`, `377baafa…`; `nominal`; IDENTICAL.
Image `sha256:ea23fb5e713f…`. A newly built image can contain newer packages and then gives other checksums.

**GNSS input (optional, off by default).** The node was last run with GNSS messages in P0.5 3.10, on one
synthetic drive, with the same result as before 3.5; since then compiled and unit-tested only. Accuracy with a real
receiver is not measured. What to know before using it (upstream behaviour unless a D number is given):
- **It starts late.** A factor is added only if the position variance of the last keyframe reaches `poseCovThreshold`. With the
  default of 25 m² that takes about 420 keyframes, 1 m apart on a straight line without loops (estimate from the
  odometry variances). Upstream's GNSS example uses 0.
- **Distances:** no factor until the last keyframe is 5 m from the first, then at most one every 5 m. Runs within 5 m never use GNSS.
- The first valid message only sets the origin.
- **The driver must fill in `status.status`.** The message default means "unknown" and is refused (D30).
- **Missing altitude** (NaN) with `useGpsElevation: false`: the altitude of the origin is used, 0 m if the origin had none. The horizontal
  error is about 0.016 m per km for each 100 m of height error; z in `/gnss_path` and `gnss_pose.txt` is then not meaningful.
- **`useGpsElevation: false` assumes that z of the map is vertical:** it replaces z of the measurement by z of the pose. The map frame is the first
  IMU frame; in `config/husky_sim.yaml` its x axis is vertical, so GNSS is not usable with that configuration as it is.
- `mapping.extrinT_Gnss2Lidar` and `mapping.extrinR_Gnss2Lidar` align the GNSS frame (north, east, down) with the map frame. They are not the
  lever arm of the antenna. Covariances are not rotated.
- `useImuHeadingInitialization` is declared but not used.
- **Threads:** the callback checks and converts a position and hands it to the `EstimatorWorker`. Estimator, `/gnss_path` and
  `gnss_pose.txt` get the positions in the same order. A position counts for a scan if it arrives before that scan is taken.

**Namespaces:** the topics that the node publishes and its services follow the namespace of the node (from 3.10); without one the
names are as before. The sensor topics are absolute by default and in `husky_sim.yaml`; the frames `camera_init` and `body` and the
file `Log/mat_pre.txt` are fixed. Several robots at once are therefore not supported yet (P0.6 of the parent project).

**Replay tools** (inside the container, workspace sourced):

| Tool | What |
|---|---|
| `python3 tools/start_check_ros2.py BAG RUN_DIR` | checks a replay against the bag's LiDAR headers only: one `/Odometry` per scan from the 4th on, stamped header + 1 µs, in order, none missing, extra or duplicated; one `mat_pre.txt` line per output; the node subscribes to the LiDAR, IMU and `/clock` topics (optionally `/parameter_events` and `/tf_static`) and nothing else. `RUN_DIR` holds `outputs/` (recorded bag), `Log/mat_pre.txt` and `node_info.txt`. Writes `RUN_DIR/start_check.json`; exit 0 nominal, 1 startup failure, 2 check not possible (unreadable bag, unusable LiDAR input). The first-output scan (3) and the 1 µs offset are validated only for variant-A bags from `adapt_sim_bag.py` with `husky_sim.yaml` |
| `python3 tools/replay_ready_ros2.py LOG TIMEOUT_S` | readiness gate for a player started with `--start-paused`: polls the graph until `/laserMapping` alone (besides the recorder) subscribes to the LiDAR, IMU and `/clock` topics of `/rosbag2_player`, the recorder subscribes to the four output topics of `/laserMapping`, and every pair has compatible QoS; then resumes the player once and checks it is no longer paused. Readiness seen after the deadline never resumes. Discovery only: delivery is shown afterwards by the start check. Writes `LOG` (JSON, every poll); exit 0 resumed, 1 not ready in time, 2 invalid `TIMEOUT_S` (finite, > 0) |
| `tools/replay_ros2.sh BAG RUN_DIR` | one replay end to end: preconditions (new `RUN_DIR`, usable bag, empty and writable `~/out`, U9), checksums of the program and its two libraries in `RUN_DIR/binary_sha256.txt` (one missing: exit 2), router, node, recorder, paused player, readiness gate; then bounded waits for the player's own exit (status 0), exactly one `mat_pre.txt` line per expected output, and loop work quiet for 3 s; the two save calls (bounded, all four files present); recorder, node and router stopped by SIGINT (a SIGKILL after 30 s counts as a failure); node's files copied into `RUN_DIR` and checked; start check. `RUN_DIR/stage.txt` lists every stage, `result.txt` the verdict; exit 0 nominal, 1 run failure (first reason kept, shutdown always done), 2 tool or input error. CPU affinity is set outside (`docker run --cpuset-cpus=0-15`) |
| `python3 tools/compare_runs_ros2.py REF RUN [RUN ...]` | regression comparison of replay runs (directories from `replay_ros2.sh`) against a reference run: files byte for byte, in two classes. Mandatory: the 6 saved files, `Log/mat_pre.txt`, `params.yaml`, `node_info.txt` and `result.txt`; missing in the reference or in both gives exit 2, missing in a run one DIFF. Optional diagnostics: `out/gnss_pose.txt` and the other 4 `Log` files; absent in both counts as the same, present in only one is a DIFF. Empty files are compared like any other; `/Odometry`, `/path` and `fast_lio_sam/path_update` from the recorded `outputs/` as deserialised fields in order, floats compared bit for bit (raw bytes are not compared: the serialiser's alignment padding differs between identical runs); the decisive loop marker, i.e. the last `loop_closure_constraints` message received before the save (`loops_quiet` in `stage.txt`), deserialised, and its loop edges as keyframe index pairs, matched exactly against the last `path_update` before the save (the marker stream itself is asynchronous; its message count is printed as INFO only); the loop lines of `launch.log` (`Find loop`, `loopNoiseQueue` at detection, `ISAM2 Update` after an insertion) without process prefix, level and timestamp. The whole message `ISMA2 Update` (spelling until P0.5 3.12) counts as `ISAM2 Update`; no other text is changed. Before the save, the detection lines (loop thread) and the updates (estimator) are each compared in order, because the order between the two threads depends on timing; it is printed as INFO only. From the save on, all lines are compared in one order. Prints one `SAME`/`DIFF` line per item and a verdict per run; exit 0 every run identical, 1 a difference listed, 2 the reference cannot be used (not a directory, a mandatory file missing, unreadable bag, no `loops_quiet` line, no marker or `path_update` before the save); a run that cannot be read is one DIFF |

**Input validation limit:** the finite-value check on LiDAR points covers XYZ only. Point times and
intensities are not checked; validating them against real drivers is a future consideration.

**Known issues (measured on `smoke_loop_A`):**
- `replay_ros2.sh` signals processes by recorded PID. The player's PID is cleared once its exit status is
  collected, but the node (a child of `ros2 launch`), the launch, recorder and router can be reaped before the exit
  cleanup runs, so a reused PID could in principle be signalled. Accepted as a limitation (Ji, 2026-12-21):
  the window is seconds inside a container; not observed.
- Against the ROS 1 reference the poses differ by up to 76 mm and 0.97°.
  - **First divergence:** with identical inputs (all 408 scan groups), the scan voxel filter
    (`pcl::VoxelGrid`, leaf `filter_size_surf` 0.5 m) at the map-initialisation scan returns the same
    voxels, but some centres differ by 1–3 float32 rounding steps.
  - **Cause:** the toolchain, shown by replaying that filter in both images: gcc 7.5 / PCL 1.8.1 vs
    gcc 13.3 / PCL 1.14.0 (not separated). The filter's discrete decisions, the keyframe threshold and
    the loop rebuilds amplify it.
  - **Status:** within the engineering tolerances agreed for this migration (100 mm, 1.31°). Accuracy
    against ground truth, keyframes, loops and loop insertions are preserved.
  - **Keyframe timing:** keyframes come 0–3 scans earlier than in ROS 1, so compare sessions across
    versions by keyframe time, not by stamp equality.
- Run to run, replays give one of two results, each bit-identical across its runs: a main one and a
  second one that differs from 49.5 s by 15 mm, 0.43° and one more keyframe. U6 (D7) does not remove
  it. Mechanism (reproduced by replaying the scan-317 filter update): Eigen detects the CPU cache sizes
  once per process, on the core that runs the first filter update, and blocks the `HᵀH` product by the
  L1 size. On the hybrid i9-13950HX a P-core (48 KiB) gives the main result and an E-core (32 KiB) the
  second; pinned to P-cores, 10 of 10 replays give the main one, pinned to E-cores 10 of 10 the
  second. Eigen and the defaults are unchanged; regression runs on this machine use P-core affinity
  (`--cpuset-cpus=0-15`), unrestricted runs are a robustness check.
- Saving changes the estimator (D17): a save request can run one extra loop evaluation and correct the graph,
  keyframe poses, filter pose, path and ikd-Tree. Two saves give identical files only if no relevant state
  changes between them. For poses and map of one state, use `/save_map` alone (D55): during live mapping a scan
  can be processed between two calls. A save that fails while writing has already inserted the pending loops.
  Nothing is saved at exit (U3); a
  future save on exit must go through `Estimator::TakeSnapshot`, which inserts pending loops first.
- ThreadSanitizer (P0.5 3.9, one replay with a save during and after the drive): 0 races between executor, estimator and
  loop worker. As in 3.8, it reports many between the estimator thread and TBB workers inside GTSAM's iSAM2 update. Both patterns were reproduced without the
  ROS node and the loop worker. Incomplete visibility of TBB's synchronisation (the library is not instrumented)
  is a plausible explanation; the individual reports remain unresolved.
- ThreadSanitizer (P0.5 3.11): in one replay with saves before, during and after the loops, and in one container run with unloading
  during a save, 0 reports with our code on both sides. **In a stress test that closes 600 nodes, the production code gives 6 such
  reports, 11 in an earlier run.** They show two patterns: two callbacks of one group on two threads, and the last release of the gate
  against its last use. Two minimal nodes without our code show the same patterns, and an instrumented copy that makes the order inside
  `rclcpp` visible gives 0. This is a well-founded explanation, not a proof for each report; the copy adds order and could
  hide a real race. Two more reports of the stress test have a lost stack, so 6 counts the recognised ones.
  The reports with our code on one side at most were compared with the earlier runs by pattern, not one by one. New among them:
  known pairs in a new place, memory of the libraries, one read of the ikd-Tree root without protection (`LocalMap::empty()`,
  the same in upstream), and one real race when the program closes, corrected by D62. `rclcpp`, Zenoh, GTSAM and TBB are not instrumented.
- **A second Ctrl-C in the last milliseconds of the program** can end it with status -2 (`ros2 launch`: "process has died"): 4 of 120
  closings of an idle node with a second SIGINT 0 to 38 ms after the first. Saves are complete and answered by then. `ros2 launch`
  without a terminal sends such a second signal itself when its whole process group is signalled: 0 of 60 closings affected.
- **The stock containers** (`component_container`, `component_container_mt`) destroy their nodes in their own `main` without waiting for
  the signal thread. With that thread held for 100 ms the race of D62 appears in 5 of 5 closings each. It cannot be corrected here;
  no crash was observed.
- `without_optimized_pose.txt` is not a FAST-LIO2-only trajectory, despite its name: it holds every 10th filter
  pose after the graph correction, and the filter continues from each corrected pose. An independent baseline
  needs a separate run without graph feedback.
- `filterGlobalMap.pcd` is written unfiltered, with only a PCL warning, if the bounding box of the map has more
  than 2^31 voxels, empty ones included (at 0.4 m about 1 km x 1 km x 140 m). A few far points are enough. Not observed.
- After a save that inserts a loop, the filter keeps its velocity (world frame, so its direction is off by the
  correction rotation), gravity and covariance; this matches upstream's own correction at a loop keyframe.
  Continued mapping after such a save was checked in one replay (`smoke_loop_A`, 79 scans afterwards, finite,
  no step outside the reference's spread) and in two live runs with six saves each (P0.5 3.15).
- The flush for a save runs on the estimator thread between two scans, whichever thread the services use (from 3.9).
- **An answer that could not be sent is lost** (D60). The client gets no message about it, so it needs its own time limit;
  the log of the node says whether the save succeeded.
- **Only one process may save into a directory at a time.** Within a node, saves never overlap. PCL writes `.pcd` files through a
  memory map: if another process starts to write the same file, the first one can end with `SIGBUS`. Seen once, with a deliberate
  error that let two saves of one node overlap.
- **A failing `publish()` is not handled** (found in the source of `rclcpp`, not tested): it throws. In the estimator thread this
  would end the node, in `/save_map` it would turn a finished save into `success: False`. The same before 3.11.
- **Planes through the world origin** cannot be represented by the plane fit (upstream's `n·x + d = 0` divided by `d`). They
  are usually refused, but a plane with a wrong normal can pass the 0.1 m check: five floor points at z = 0 in a
  10 cm wide strip at x = 10 m are accepted as a wall. Kept as in upstream; frequency not measured.
- **Deskewing is not validated on a real spinning LiDAR.** Checked with synthetic scans only, because the simulated
  LiDAR is a snapshot; pending until a suitable dataset is available.
- **Heading at the start of a turn in place** (found in the first live run, 2026-12-28; the live run stays recorded as failed). Before D51, the estimate
  stayed behind for about 2 s and lost 28 to 41° in the `smoke_test` world, without a message. First wrong scan traced: 140 of 783 matches,
  ground points 31 m away whose map points lie on a line, made the whole wrong correction, together with a height pattern of the simulated
  LiDAR that turns with the robot. D51 prevents this in replays, in two live runs (P0.5 3.15) and in the eight turns of the long loop. The root cause is formally "not established"
  (two of four conditions set beforehand were not fully met).
- **Limits of the plane test (D51):**
  - More heading drift *before* the turn, at standstill and on the first straight drive: 0.5 to 1.0° instead of 0.1 to 0.2° in the
    `smoke_test` world. Cause not examined. Not seen in the warehouse (0.01°).
  - It refuses lines but does not confirm planes: points that are equally thick around the line pass, although their normal is arbitrary.
  - **The local map must not be too dense.** The limit is fixed, the spread grows with the square of the point distance. On a regular grid,
    good planes start to be refused at 0.15 m, and below 0.106 m all are. Keep `filter_size_map` at 0.2 m or more (default 0.5 m; the node does not check it).
  - At the first standstill, half to three quarters of the matches remain (54 to 71 %); in turns 99 %.
  - A map that is already turned is not repaired, and with wrong point times the first loss is not prevented (2.6°, recovered later).
  - The alternative of weighting each match by the uncertainty of its plane also prevented the loss in replays; not implemented.
- **A snapshot LiDAR read as type 2 does not work.** Without a `time` field, the point times are guessed from the azimuth. On
  `smoke_loop` without times, the estimate stays within 0.3 m of the start while the robot turns by more than 90° and
  drives up to 4 m; there is no error message. Use `lidar_type: 5`. Same behaviour since the ROS 2 port. ROS 1 also gets stuck when the drive starts, but
  leaves this state after some seconds and ends with 33 to 46° heading error (5 runs); why ROS 2 does not is unresolved.
- **Missing IMU samples cannot be recovered** (D23). The prediction across the gap uses the average of the samples
  before and after it, which is exact only if the angular rate and acceleration change linearly. Measured: a
  130 ms gap on `smoke_loop_A` ends 13.8 mm from the nominal run; a synthetic 130 ms gap with strong motion gives
  25 mm. After a clock reset, scans are skipped until the time passes the last prediction; the estimator does
  not restart itself.
- The other log text is kept from upstream, including its spelling (`Find loop clousre frame`).

## Front_end : fastlio2      Back_end : lio_sam

<p align='center'>
    <img src="./FAST_LIO_SAM/pic/cover2.png " alt="drawing" width="200" height ="200"/>
    <img src="./FAST_LIO_SAM/pic/cover4.png" alt="drawing" width="200" height =200/>
    <img src="./FAST_LIO_SAM/pic/cover3.png" alt="drawing" width="200" height =200/>
    <img src="./FAST_LIO_SAM/pic/cover1.png" alt="drawing" width="200" height =200/>
</p>

## Videos : FAST-LIO-SAM [Bilibili_link](https://www.bilibili.com/video/BV12Y4y1g7xN/?vd_source=ed6bf57ee5a8e930b7a857e261dac86d)

## Related worked 

1.[FAST-LIO2](https://github.com/hku-mars/FAST_LIO) is a tightly coupled LIO SLAM system. It has no back end and therefore no global consistency; following the back end of lio_sam, GTSAM is added for back-end optimisation.

2.[FAST_LIO_SLAM](https://github.com/gisbi-kim/FAST_LIO_SLAM): its author Kim added the SC-PGO module to FAST-LIO2, using the ScanContext global descriptor for loop correction. SC-PGO is decoupled from FAST-LIO2, which is very convenient; excellent work.

3.[FAST_LIO_LC](https://github.com/yanliang-wang/FAST_LIO_LC): its author yanliang-wang added to FAST_LIO_SLAM: 1. loop detection search by Radius Search based on Euclidean distance, which makes the loop search more robust; 2. the loop optimisation result is written into FAST-LIO2's current frame pose and the ikdtree is rebuilt, which updates the submap.

## Contributions  

Main contributions of [FAST_LIO_SAM](https://github.com/kahowang/FAST_LIO_SAM):

1.Whereas [FAST_LIO_SLAM](https://github.com/gisbi-kim/FAST_LIO_SLAM/tree/bf975560741c425f71811c864af5d35aa880c797) and [FAST_LIO_LC](https://github.com/yanliang-wang/FAST_LIO_LC) use an external PGO loop detection module for back-end optimisation, FAST_LIO_SAM ports LIO-SAM's GTSAM back-end optimisation into the FAST-LIO2 code, which makes the data flow clearer.

2.Keyframes are saved; the map and trajectory can be saved with rosservice commands.

3.The back-end optimisation in FAST_LIO_SLAM only uses the GPS elevation as a constraint, and GPS elevation is usually noisy, so the 3D GPS XYZ position is added as a GPS prior factor.

## Prerequisites

- Ubuntu 18.04 and ROS Melodic
- PCL >= 1.8 (default for Ubuntu 18.04)
- Eigen >= 3.3.4 (default for Ubuntu 18.04)
- GTSAM >= 4.0.0(tested on 4.0.0-alpha2)

## Build

```shell
cd YOUR_WORKSPACE/src
git clone https://github.com/kahowang/FAST_LIO_SAM.git
cd ..
catkin_make
```

## Quick test

### Loop clousre:

#### 1 .For indoor dataset 

Videos : [FAST-LIO-SAM's videos](https://www.bilibili.com/video/BV12Y4y1g7xN?spm_id_from=444.41.list.card_archive.click&vd_source=ed6bf57ee5a8e930b7a857e261dac86d)

dataset is from `yanliang-wang`'s [FAST_LIO_LC](https://github.com/yanliang-wang/FAST_LIO_LC)  ,[dataset](https://drive.google.com/file/d/1NGTN3aULoTMp3raF75LwMu-OUtzUx-zX/view?usp=sharing) which includes `/velodyne_points`(10Hz) and `/imu/data`(400Hz).

```shell
roslaunch fast_lio_sam mapping_velodyne16.launch
rosbag play  T3F2-2021-08-02-15-00-12.bag  
```

<p align ="center">
<img src = "./FAST_LIO_SAM/pic/indoor.gif "  alt ="car" width = 60%  height =60%; "/>
</p>


#### 2 .For outdoor dataset

dataset is from [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) **Walking dataset:** [[Google Drive](https://drive.google.com/drive/folders/1gJHwfdHCRdjP7vuT556pv8atqrCJPbUq?usp=sharing)]

Videos : [FAST-LIO-SAM's videos](https://www.bilibili.com/video/BV12Y4y1g7xN?spm_id_from=444.41.list.card_archive.click&vd_source=ed6bf57ee5a8e930b7a857e261dac86d)

```shell
roslaunch fast_lio_sam mapping_velodyne16_lio_sam_dataset.launch
rosbag  play  walking_dataset.bag
```

> This launch file is not kept in this fork; it is in upstream at `757d122`: [mapping_velodyne16_lio_sam_dataset.launch](https://github.com/kahowang/FAST_LIO_SAM/blob/757d1223cd8c97e70ab6d92c2e7299209a833fa2/FAST_LIO_SAM/launch/mapping_velodyne16_lio_sam_dataset.launch).

<div align="left">
<img src = "./FAST_LIO_SAM/pic/outdoor_1.gif "  alt ="outdoor"  width=49.6%  height =60%; "/>
<img src = "./FAST_LIO_SAM/pic/outdoor_2.gif "  alt ="outdoor"  width=49.6%  height =60%; "/>
</div>

#### 3.save_map

Enter the following command in a terminal; the map files are saved in the corresponding folder.

```shell
rosservice call /save_map "resolution: 0.0
destination: ''" 
success: True
```

#### 4.save_poes

Enter the following command in a terminal; the pose files are saved in the corresponding folder.

```shell
rosservice call /save_pose "resolution: 0.0
destination: ''" 
success: False
```

Plot the trajectories with evo

```shell
evo_traj kitti optimized_pose.txt without_optimized_pose.txt -p
```

| ![evo1](https://kaho-pic-1307106074.cos.ap-guangzhou.myqcloud.com/CSDN_Pictures/%E6%B7%B1%E8%93%9D%E5%A4%9A%E4%BC%A0%E6%84%9F%E5%99%A8%E8%9E%8D%E5%90%88%E5%AE%9A%E4%BD%8D/%E7%AC%AC%E4%BA%8C%E7%AB%A0%E6%BF%80%E5%85%89%E9%87%8C%E7%A8%8B%E8%AE%A11evo1.png) | ![evo2](https://kaho-pic-1307106074.cos.ap-guangzhou.myqcloud.com/CSDN_Pictures/%E6%B7%B1%E8%93%9D%E5%A4%9A%E4%BC%A0%E6%84%9F%E5%99%A8%E8%9E%8D%E5%90%88%E5%AE%9A%E4%BD%8D/%E7%AC%AC%E4%BA%8C%E7%AB%A0%E6%BF%80%E5%85%89%E9%87%8C%E7%A8%8B%E8%AE%A11evo2.png) |
| ------------------------------------------------------------ | ------------------------------------------------------------ |

#### 5.some config 

```shell
# Loop closure
loopClosureEnableFlag: true		      # use loopclousre or not 
loopClosureFrequency: 4.0                     # Hz, regulate loop closure constraint add frequency
surroundingKeyframeSize: 50                   # submap size (when loop closure enabled)
historyKeyframeSearchRadius: 1.5             # meters, key frame that is within n meters from current pose will be considerd for loop closure
historyKeyframeSearchTimeDiff: 30.0           # seconds, key frame that is n seconds older will be considered for loop closure
historyKeyframeSearchNum: 20                  # number of hostory key frames will be fused into a submap for loop closure
historyKeyframeFitnessScore: 0.3              # icp threshold, the smaller the better alignment

# visual iktree_map  
recontructKdTree: true

savePCDDirectory: "/fast_lio_sam_ws/src/FAST_LIO_SAM/PCD/"        # in your home folder, starts and ends with "/". Warning: the code deletes "LOAM" folder then recreates it. See "mapOptimization" for implementation
```



### Use GPS:

#### 1.dataset

dataset is from [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) **Park dataset:** [[Google Drive](https://drive.google.com/drive/folders/1gJHwfdHCRdjP7vuT556pv8atqrCJPbUq?usp=sharing)]

Videos : [FAST-LIO-SAM's videos](https://www.bilibili.com/video/BV12Y4y1g7xN?spm_id_from=444.41.list.card_archive.click&vd_source=ed6bf57ee5a8e930b7a857e261dac86d)

```shell
roslaunch fast_lio_sam mapping_velodyne16_lio_sam_parking_dataset.launch
rosbag  play  parking_dataset.bag
```

> This launch file is not kept in this fork; it is in upstream at `757d122`: [mapping_velodyne16_lio_sam_parking_dataset.launch](https://github.com/kahowang/FAST_LIO_SAM/blob/757d1223cd8c97e70ab6d92c2e7299209a833fa2/FAST_LIO_SAM/launch/mapping_velodyne16_lio_sam_parking_dataset.launch).

Line Color define:  path_no_optimized(blue), path_updated(red), path_gnss(green)

<div align="left">
<img src = "./FAST_LIO_SAM/pic/gps_optimized_path.gif "  alt ="outdoor"  width=49.6%  height =60%; "/>
<img src = "./FAST_LIO_SAM/pic/gps_optimized_with_map.gif "  alt ="outdoor"  width=49.6%  height =60%; "/>
</div>

#### 2.save_map

Enter the following command in a terminal; the map files are saved in the corresponding folder.

```shell
rosservice call /save_map "resolution: 0.0
destination: ''" 
success: True
```

FAST-LIO  Map (no gnss prior factor)  Red   ;    FAST-LIO-SAM  (with gnss prior factor) Blue

<p align ="center">
<img src = "./FAST_LIO_SAM/pic/gps_map.gif "  alt ="car" width = 60%  height =60%; "/>
</p>

#### 3.save_poes

Enter the following command in a terminal; the pose files are saved in the corresponding folder.

```
rosservice call /save_pose "resolution: 0.0
destination: ''" 
success: False
```

Plot the trajectories with evo

```
evo_traj kitti gnss_pose.txt optimized_pose.txt  -p
```

| FAST-LIO  (no gnss prior factor)                             | FAST-LIO-SAM  (with gnss prior factor)                       |
| ------------------------------------------------------------ | ------------------------------------------------------------ |
| ![evo_no_optimized](https://kaho-pic-1307106074.cos.ap-guangzhou.myqcloud.com/CSDN_Pictures/%E6%B7%B1%E8%93%9D%E5%A4%9A%E4%BC%A0%E6%84%9F%E5%99%A8%E8%9E%8D%E5%90%88%E5%AE%9A%E4%BD%8D/%E7%AC%AC%E4%BA%8C%E7%AB%A0%E6%BF%80%E5%85%89%E9%87%8C%E7%A8%8B%E8%AE%A11evo_no_optimized.png) | ![evo_optimized](https://kaho-pic-1307106074.cos.ap-guangzhou.myqcloud.com/CSDN_Pictures/%E6%B7%B1%E8%93%9D%E5%A4%9A%E4%BC%A0%E6%84%9F%E5%99%A8%E8%9E%8D%E5%90%88%E5%AE%9A%E4%BD%8D/%E7%AC%AC%E4%BA%8C%E7%AB%A0%E6%BF%80%E5%85%89%E9%87%8C%E7%A8%8B%E8%AE%A11evo_optimized.png) |



#### 4.some config 

```shell
# GPS Settings
useImuHeadingInitialization: false           # if using GPS data, set to "true"
useGpsElevation: false                      # if GPS elevation is bad, set to "false"
gpsCovThreshold: 2.0                        # m^2, threshold for using GPS data
poseCovThreshold: 0 #25.0                      # m^2, threshold for using GPS data; pose covariance threshold from isam2
```

#### 5.some fun

when you want to see the path in the Map [satellite map](http://dict.youdao.com/w/satellite map/#keyfrom=E2Ctranslation), you can also use [Mapviz](http://wiki.ros.org/mapviz)p  plugin . You can refer to  my [blog](https://blog.csdn.net/weixin_41281151/article/details/120630786?ops_request_misc=%257B%2522request%255Fid%2522%253A%2522165569598716782246421813%2522%252C%2522scm%2522%253A%252220140713.130102334..%2522%257D&request_id=165569598716782246421813&biz_id=0&utm_medium=distribute.pc_search_result.none-task-blog-2~all~sobaiduend~default-2-120630786-null-null.142^v17^pc_search_result_control_group,157^v15^new_3&utm_term=MAPVIZ&spm=1018.2226.3001.4187) on CSDN.

<div align="left">
<img src = "./FAST_LIO_SAM/pic/mapviz_1.gif "  alt ="outdoor"  width=49.6%  height =60%; "/>
<img src = "./FAST_LIO_SAM/pic/mapviz_2.gif "  alt ="outdoor"  width=49.6%  height =60%; "/>
</div>



## Attention:

1.FAST-LIO2 represents attitude in so3, while gtsam takes the relative_pose attitude as Euler RPY, so it is converted with Rodrigues' formula.

2.The iktree reconstruct follows yanliang-wang's [FAST-LIO-LC](https://github.com/yanliang-wang/FAST_LIO_LC)

3.In the walking dataset, part of the data was recorded while rotating the handheld lidar in one place. The rotation reached the keyframe threshold, so many similar keyframes were saved in a short time, which made ISAM2 degenerate and the odometry diverge. Adjust the keyframe selection thresholds to the dataset.

4.Adds the GPS prior factor code, following lio_sam's prior factor. Kim's FAST-LIO-SLAM only uses the GPS elevation constraint and not the xy directions, while the GPS error in elevation (Z axis) is large and easily brings error into the optimisation.

5.In the GPS prior factor, **"useGpsElevation"** selects whether the GPS elevation constraint is used; it is off by default because GPS elevation is noisy.

6.LIO-SAM converts GPS WGS84 coordinates into the world frame with the ROS package **ekf_localization_node**; FAST-LIO-SAM calls **GeographicLib** for the conversion to stay decoupled from external ROS packages.



## some problems:

1.The GNSS latitude/longitude/altitude noise covariance is not converted into the world frame; for now the latitude and longitude cov noise is used as the x and y cov noise

2.The ENU frame should be used, but the result of the **GeographicLib** conversion is in the NED frame; the reason is not yet clear, to be resolved. (X: E   Y: N  Z: -D)



## UpdateLogs:

Following users' runs and hints, some bugs in the code were fixed and changed; the update log is below. Issues are welcome, thanks everyone~

[CHANGELOG.md](CHANGELOG.md) (translated; upstream original: https://github.com/kahowang/FAST_LIO_SAM/blob/master/%E6%9B%B4%E6%96%B0%E6%97%A5%E5%BF%97.md)



## Cite the Work 
If you use this repository in your academic research, a BibTeX citation is appreciated: 
```
@misc{wang2022fast_lio_sam,
  title={FAST-LIO-SAM: FAST-LIO with Smoothing and Mapping.},
  author={Wang, Jiahao},
  howpublished={\url{https://github.com/kahowang/FAST_LIO_SAM}},
  year={2022}
}
```
or, you can add a footnote link of this repository: 
`https://github.com/kahowang/FAST_LIO_SAM` 



## Acknowledgements 

In this project, the LIO module refers to [FAST-LIO](https://github.com/hku-mars/FAST_LIO) and the pose graph optimization refers to [FAST_LIO_SLAM](https://github.com/gisbi-kim/FAST_LIO_SLAM) and [LIO_SAM](https://github.com/TixiaoShan/LIO-SAM).The mainly idea is for [FAST_LIO_LC](https://github.com/yanliang-wang/FAST_LIO_LC).Thanks there great work .

Also thanks yanliang-wang, minzhao-zhu, peili-ma  's  great help .

edited by kaho 2022.6.20
