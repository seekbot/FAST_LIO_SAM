# History of the ROS 2 version

[Back to the README](../../README.md) · [Changes to the original](changes.md)

The ROS 2 version was made in December 2026 from commit `757d122` of the original project, in small steps. The numbers `D…` and `U…` refer to [Changes](changes.md).

**Method**

- First a **behaviour-preserving port:** the estimation and the structure of the code stayed as they were, and the result was compared with the ROS 1 version on the same data.
- Then a **restructuring** into a library and a thin node. After every step, one or more replays of the same recording had to give the same result as before, bit by bit.
- **Intended changes** were made one at a time. Each was written down with its expected effect before it was measured.
- Every new class came with unit tests; deliberate errors showed that the tests notice mistakes.

## ROS 1 reference

- The original was built without changes in a ROS Melodic container and replayed repeatedly. Runs that start with the same scan agree within 0.42 µm (18 runs). In 4 of 14 runs with the usual start of the player, the first scan was lost, which moves the
  trajectory by up to 8 cm. Therefore the start of every replay is checked.
- Comments and documents were translated. The compiled program did not change.

## Port to ROS 2

| Step | Content | Result |
|---|---|---|
| 1 | `package.xml` and `CMakeLists.txt` for ament, services, ikd-Tree as a library | builds |
| 2 | preprocessing with ROS 2 types, Livox removed (D2) | |
| 3 | IMU and common code; time stamps with the arithmetic of ROS 1 (D8) | |
| 4 to 6 | node: parameters, topics, services, TF, executor, closing; checks of the mounting; GNSS as a build option (D3 to D16) | |
| 7 | launch and parameter file | |
| 8 | locks for the data shared by main and loop thread (D7) | data races between the two threads: 40 before, 0 after |
| 9 | replay tools | confirmed by 3 of 3 runs |
| 10 | loops that wait are inserted before saving (D17) | |

**Comparison with ROS 1** on the regression recording: all 408 scans are grouped with the same IMU samples; the poses differ by at most 76 mm and 0.97°, within the tolerance agreed beforehand (100 mm, 1.31°). The first difference is a rounding in
`pcl::VoxelGrid`, see [Known issues](../known-issues.md#reproducibility). Accuracy, keyframes and loops are preserved.

## Restructuring

| Step | Content | Result |
|---|---|---|
| 11 | tool for the comparison of replays, `compare_runs_ros2.py` | 33 and 47 checks of the tool itself |
| 12 | library without ROS, third-party code separated | 5 of 5 replays identical |
| 13 | LiDAR preprocessing (D18 to D21) | 3 of 3 identical; bad scans no longer end the node |
| 14 | IMU processing (D22, D23) | 3 of 3 identical |
| 15 | local map and filter update (D24 to D29) | 3 of 3 identical |
| 16 | keyframes and pose graph; checks of GNSS messages and loops (D30, D31) | 3 of 3 identical; a synthetic GNSS drive gives the same factors as before |
| 17 | loop closure with its own worker (D32) | 4 of 4 identical. While moving code, a PCL function changed its last bit, because its `sin` was once the `float` and once the `double` version, depending on the include order; the conversion is now written out in `float` |
| 18 | saving from an immutable copy (D33, D34) | 4 of 4 identical, saved files included |
| 19 | one class owns the whole estimate | 4 of 4 identical |
| 20 | own thread for the estimator, save requests (D36 to D40) | 4 of 4 identical, also with a save in the middle of the drive, whose map holds exactly the keyframes of that moment. All loops are inserted at the same keyframes with the same weights |
| 21 | node class, parameters, visualisation; dead parameters removed (D41 to D43) | 4 of 4 identical, all other topics too |

**Where the old files went**

| Original | ROS 2 version |
|---|---|
| `laserMapping.cpp` | `core/runtime`, `core/mapping`, `core/optimization`, `core/io` and `ros/laser_mapping_node`; `laserMapping.cpp` is only `main()` |
| `preprocess.cpp`, `preprocess.h` | `core/preprocessing` and `ros/lidar_conversion` |
| `IMU_Processing.hpp` | `core/estimation/imu_processor` |
| `use-ikfom.hpp`, `so3_math.h` | `core/estimation/filter_state.hpp`, `process_model`, `so3_math.hpp`; the unused `StatesGroup`, `RotMtoEuler` and `skew_sym_mat` were dropped |
| the functions `optimizeGraph`, `correctKeyPosesFromEstimate` and `flushPendingLoops` of the port | `PoseGraph`, `KeyframeStore` and `Estimator` |

## Intended changes

| Step | Content | Result |
|---|---|---|
| 22 | corrections of deskewing, `Odometry` and the map rebuild; LiDARs that measure all points at one moment (D44 to D48) | every change compared with the version before it. One criterion of the map rebuild was not met and accepted as an exception (D47) |
| 23 | mounting of the LiDAR from TF (D49, D50) | with the old numbers identical; 17 cases for start and frames |
| 24 | first live run with the simulator | **failed:** 29° of heading lost in a turn in place |
| 25 | test against lines in the plane fit (D51) | the loss does not occur any more in replays. Three criteria of the comparison with the version before were not met and accepted as an exception |
| 26 | correct saved poses, true answers, one state for map and poses (D52 to D55) | 29 save cases; three saves while driving are each complete and consistent |
| 27 | two executor threads, orderly closing, component (D56 to D62) | 17 replays identical, program and both containers. Response: median 7.3 instead of 7.5 ms, 95th percentile 9.2 instead of 9.6 ms; processor time 9 % and memory 17 % lower. One criterion of the concurrency analysis was accepted as an exception: new reports were traced only afterwards, see [Known issues](../known-issues.md#concurrency-analysis) |
| 28 | two live runs with the final version | all criteria met, see [Validation](../validation.md#live-operation) |
| 29 | long closed loop | 17.0 mm, limit 121.9 mm, one attempt, see [Validation](../validation.md#long-closed-loop) |

The number of unit tests grew from 0 to 150, and `laserMapping.cpp` shrank from 2,698 lines to the `main()` function.

## Open points

- `package.xml` names BSD as the licence, `LICENSE` contains the GNU GPL version 2. Both come from the original project. See the end of the README.
- `config/velodyne16.yaml` and `launch/mapping_velodyne16.launch` are in ROS 1 format and cannot be used with this version.
- There is no RViz 2 configuration.
- Not carried out: comparison of ROS 1 and ROS 2 right after the port on a longer drive. The two versions differ on purpose since step 22.
