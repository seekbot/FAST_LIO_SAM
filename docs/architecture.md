# Architecture

[Back to the README](../README.md)

- [Processing of one scan](#processing-of-one-scan)
- [Modules](#modules)
- [Threads](#threads)
- [Saving while mapping](#saving-while-mapping)
- [Closing](#closing)
- [Running as a component](#running-as-a-component)

The code has two parts: a ROS-free library with the estimator (`fast_lio_sam_core`, namespace
`fast_lio_sam::core`) and a thin ROS 2 node around it (`fast_lio_sam_ros`, namespace `fast_lio_sam::ros`).

## Processing of one scan

1. **Preprocessing** runs in the LiDAR callback, before buffering: points that are not finite or closer than
   `preprocess.blind` are dropped, every n-th point is kept, and each point gets its time.
2. A scan waits in the buffer until the IMU samples of its whole duration are there.
3. **IMU processing** predicts the filter state and removes the motion distortion of the scan with the predicted poses.
4. **Scan matching:** an iterated error-state Kalman filter fits the downsampled scan to planes of the local map
   (ikd-Tree). Each point uses its five nearest map points; a plane is only used if these points cannot lie on a line.
5. **Keyframes:** if the robot has moved or turned far enough, the scan becomes a keyframe. It is added to the pose
   graph (iSAM2) with an odometry factor, waiting loop factors and, optionally, a GNSS factor.
6. **Loop closure** runs beside all this: it looks for an old keyframe near the newest one, aligns both with ICP and
   hands the result over as a loop factor.
7. After a loop, the corrected poses go back to the keyframes, the filter and the local map.

Two results follow from this:

| Output | What it is |
|---|---|
| `Odometry`, TF, `path` | filter pose at every scan, available immediately. After a loop closure it contains the correction, so it can jump |
| `fast_lio_sam/path_update`, saved poses and map | poses of the keyframes after optimisation; older ones still change with later loops |

## Modules

```mermaid
flowchart TD
  R["ros<br/>node, parameters, messages"] --> T["runtime<br/>estimator, worker, buffer"]
  R --> P["preprocessing<br/>LiDAR formats"]
  T --> E["estimation<br/>filter, IMU, planes"]
  T --> S["io<br/>saving"]
  E --> M["mapping<br/>local map, keyframes, loops"]
  S --> M
  M --> O["optimization<br/>pose graph"]
```

The arrows show who includes whose headers; there are no cycles. Left out for clarity: `runtime` also includes `mapping`
and `optimization` directly, `ros` includes `io` and the parameter structs of `estimation`, `mapping` and `optimization`,
`io` uses `so3_math.hpp` of `estimation`, and every module uses `common`.

```text
include/fast_lio_sam/core/        sources in src/core/
  common/
    point_types.hpp               ScanPoint, ScanCloud, PosePoint
    measurement.hpp               ImuSample, MeasureGroup
  preprocessing/
    raw_points.hpp                message layouts of Velodyne, Ouster and RoboSense
    lidar_preprocessor.hpp        one raw scan to the cloud the filter uses
  estimation/
    process_model.hpp             IMU process model of the filter
    filter_state.hpp              state and manifold types (IKFoM)
    so3_math.hpp                  rotations
    imu_processor.hpp             prediction and deskewing
    point_to_plane.hpp            plane fit, distance, gate, Jacobian row
    lio_frontend.hpp              iterated filter update
  mapping/
    local_map.hpp                 ikd-Tree and its map box
    keyframe_store.hpp            keyframes, cloud transform, submap
    loop_closer.hpp               keyframe search, ICP, own worker thread
  optimization/
    pose_graph.hpp                iSAM2; odometry, loop and position factors
    loop_constraint.hpp           plain data of a loop
  io/
    map_saver.hpp                 MapSnapshot (immutable copy), SavePoses, SaveMap
  runtime/
    estimator.hpp                 owns filter, map, keyframes, graph and loop closer
    measurement_buffer.hpp        measurements until a scan is complete
    estimator_worker.hpp          the estimator thread and its save requests
    callback_gate.hpp             lets callbacks in until closing, then waits
include/fast_lio_sam/ros/         sources in src/ros/
  laser_mapping_node.hpp          topics, services, TF, logging
  parameters.hpp                  ROS parameters into the core structs
  extrinsic_lookup.hpp            LiDAR pose in the IMU frame from TF
  lidar_conversion.hpp            PointCloud2 to raw points
  message_conversion.hpp          IMU messages, time stamps, covariance
  visualization.hpp               paths, loop markers and clouds as messages
src/laserMapping.cpp              main() of the program fastlio_sam_mapping
test/                             one test_<name>.cpp per tested file
third_party/                      IKFoM_toolkit, ikd-Tree (unmodified)
```

- `common` holds only data types that at least two modules need.
- In `mapping`, only `loop_closer` includes `optimization`, and only its `loop_constraint.hpp`; `optimization` never includes
  `mapping`.
- The parameter struct of each algorithm is in the header of the algorithm.

## Threads

```mermaid
flowchart TD
  A["Sensor callbacks<br/>LiDAR, IMU, TF, GNSS"] --> Q[(Buffer)]
  B["Save callback<br/>request"] --> Q
  Q --> E["Estimator thread<br/>filter, map, graph"]
  E -->|keyframes| L["Loop worker<br/>search, ICP"]
  L -->|loops| E
  E --> T["Topics and TF"]
  E -->|snapshot| W["Save callback<br/>files, answer"]
```

| State | Thread |
|---|---|
| filter, local map, pose graph, keyframes, waiting GNSS factors | estimator thread, the only writer. `EstimatorWorker` owns the `Estimator`; the node sees it only as `const` in its hooks |
| last state, paths, `Log/mat_pre.txt` | estimator thread |
| message checks, frame names, extrinsic lookup, GNSS origin and conversion | callback group of the sensors: LiDAR, IMU, GNSS, `/tf_static`, extrinsic timer; one at a time |
| save directory, file writing, answer of the service | callback group of the saves: `save_pose`, `save_map`; one at a time |
| waiting measurements, save requests, stop flag | all, under the one mutex of `EstimatorWorker`; never held while estimating, publishing or writing |
| candidate search and ICP | loop worker, on copies |

- The program uses two executor threads, one per callback group. Within a group nothing overlaps.
- In addition, the ikd-Tree has its own rebalancing thread, scan matching uses up to 3 OpenMP threads (chosen at build time),
  and GTSAM uses TBB.
- The locks of the loop worker are always taken in the same order: pass, queue, keyframe store.

## Saving while mapping

A save has three parts:

1. The request goes to the estimator thread, which handles it between two scans.
2. There, a running loop search is awaited, the newest keyframe is checked once more, loops that are still waiting are inserted,
   and an immutable copy of poses and clouds is made.
3. The callback writes the files from this copy and sends the answer. The estimator does not wait for the files.

What follows from this:

- **A save can change the estimate:** if it inserts a loop, the graph, the keyframes, the filter pose, the path and the local map
  are corrected. Two saves give identical files only if nothing relevant happens in between.
- **Mapping goes on during a save** if the executor has at least two threads. Measured with a save held for 5 s: messages arrive at
  most 15 ms late, and 50 of 50 scans are processed meanwhile. With one thread, new messages wait until the files are written (4.9 s).
- **Several requests** are handled one after the other, writing included, each with its own copy. At most 10 wait per service, then
  the middleware drops the oldest.
- **Time limit:** a save that the estimator has not begun within 20 s is refused (`success: False`). The time starts when the request
  is taken up. A save that has begun is always finished.
- A save that fails while writing has already inserted the waiting loops, and files written before stay.

## Closing

On Ctrl-C, `SIGTERM`, or when the node is destroyed:

```mermaid
flowchart TD
  A[Refuse waiting saves] --> B["Finish running callbacks<br/>and a save in progress"]
  B --> C["Finish the current scan,<br/>drop buffered data"]
  C --> D[Close the middleware]
  D --> E[Destroy the node]
```

- A save that has begun gets its answer. One that waits for the estimator is answered with `success: False`.
- **Exception:** a request that still waits behind another save when the node closes is not begun: no files and no answer. The same holds
  for a request that arrives later. Clients therefore need their own time limit.
- No callback may call `rclcpp::shutdown()` or destroy its own node: closing waits for the callback.
- `fastlio_sam_mapping` waits for the signal thread of `rclcpp` before it destroys the node. The stock containers do not, see
  [Known issues](known-issues.md#closing).

## Running as a component

The node is also a component, `fast_lio_sam::ros::LaserMappingNode`, in `libfast_lio_sam_ros.so`. The program `fastlio_sam_mapping` uses the
same library. The package has no launch file for a container; this one was tested:

```xml
<launch>
  <node_container pkg="rclcpp_components" exec="component_container_mt" name="mapping_container" namespace="">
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
| unloading during a save | - | handled after the save | waits until the save is written and answered |
| failed start (no extrinsic in time, unusable frame names) | exit 1 | container goes on; the node does nothing until it is unloaded | the same |
| unusable parameters | exit 1 | the node is not loaded | the same |

Load it only once per process: `Log/mat_pre.txt` is one fixed file.
