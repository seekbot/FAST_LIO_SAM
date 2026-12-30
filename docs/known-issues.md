# Known issues and limits

[Back to the README](../README.md)

- [Sensors and input data](#sensors-and-input-data)
- [Estimation](#estimation)
- [Saving](#saving)
- [Closing](#closing)
- [Several robots](#several-robots)
- [Reproducibility](#reproducibility)
- [Concurrency analysis](#concurrency-analysis)
- [Tools](#tools)

"Not observed" means that it follows from the code but never happened in a test. The numbers come from the recordings described in [Validation](validation.md).

## Sensors and input data

- **No real sensor has been validated with this version.** All complete drives used a simulated 16-ring LiDAR and a simulated IMU.
- **Deskewing is not validated on a real spinning LiDAR.** It was checked with synthetic scans only, because the simulated LiDAR measures all points at one moment.
- **Livox is not supported.** The original project could read Livox messages; the ROS 2 version cannot, and `lidar_type: 1` is refused.
- **Ouster and RoboSense** layouts were only tested with synthetic clouds in unit tests.
- **A simulated LiDAR must be read as type 5.** Read as type 2 without a `time` field, the point times are guessed from the azimuth. On a test recording, the estimate then stayed within 0.3 m of the
  start while the robot turned by more than 90° and drove up to 4 m, without any error message. The ROS 1 version also gets stuck when the drive starts, but leaves this state after some seconds and ends
  with 33 to 46° heading error (5 runs). Why the two differ is unresolved.
- **Only coordinates are checked for finite values,** not point times and intensities.
- **Best-effort publishers are not received,** see [Subscribed topics](interfaces.md#subscribed-topics).
- **Missing IMU samples cannot be recovered.** The prediction across a gap uses the average of the samples before and after it, which is exact only if the motion changes linearly. Measured: a gap of 130 ms
  gives 13.8 mm at the end of a 16 m drive; a synthetic gap of 130 ms with strong motion gives 25 mm.
- **A clock that jumps back is not supported,** for example after a reset of the simulation: scans are skipped until the time passes the last prediction, and the estimator does not restart itself. Restart the
  node. Pausing the simulation is fine.

## Estimation

- **Heading at the start of a turn in place.** An earlier version lost 28 to 41° of heading in a small test world with few objects, without a message, also in the first live run. In the first wrong scan, 140 of 783
  matches caused the whole wrong correction: ground points 31 m away whose map points lie on a line, together with a height pattern of the simulated LiDAR that turns with the robot. The
  test against lines prevents this in replays, in two live runs and in eight turns of a long drive. The root cause is formally not established: two of four conditions set beforehand were not fully met.
- **Limits of this test against lines:**
  - More heading drift *before* the turn, at standstill and on the first straight drive: 0.5 to 1.0° instead of 0.1 to 0.2° in the small test world. Cause not examined. Not seen in a warehouse (0.01°).
  - It refuses lines but does not confirm planes: points that are equally thick around the line pass, although their normal is arbitrary.
  - At the first standstill, half to three quarters of the matches remain (54 to 71 %); in turns 99 %.
  - A map that is already turned is not repaired, and with wrong point times the first loss is not prevented (2.6°, recovered later).
  - The local map must not be too dense, see [Tuning notes](configuration.md#tuning-notes).
  - An alternative, weighting each match by the uncertainty of its plane, also prevented the loss in replays. It is not implemented.
- **Planes through the origin of the map** cannot be represented by the plane fit (`n·x + d = 0` divided by `d`, from the original project). They are usually refused, but a plane with a wrong normal can
  pass the 0.1 m check: five floor points at z = 0 in a 10 cm wide strip at x = 10 m are accepted as a wall. How often this happens has not been measured.
- **Loops are weak,** see [Tuning notes](configuration.md#tuning-notes). The benefit of loop closure for the accuracy has not been shown, because the drift on the test drives was small.
- **A loop fitness just above 0** is accepted with its full weight and acts almost like a hard constraint. Not observed; the smallest recorded value is 0.0084 m².
- After a loop closure, the filter keeps its velocity (in the map frame, so its direction is off by the rotation of the correction), gravity and covariance.
- `without_optimized_pose.txt` is not a pure LiDAR-inertial odometry, despite its name: it contains the filter poses after the graph corrections, and the filter continues from each corrected pose. A baseline without
  loop closure needs a separate run with `loopClosureEnableFlag: false`.

## Saving

- **Nothing is saved when the node ends.** Call `save_map` before.
- **A save can change the estimate,** see [Saving while mapping](architecture.md#saving-while-mapping). Continued mapping after such a save was checked in one replay (79 scans afterwards) and in two live runs with six saves each. The
  current pose moves by the correction (15 and 16 mm in the live runs).
- **Only one process may save into a directory at a time.** Within a node, saves never overlap. PCL writes `.pcd` files through a memory map: if another process starts to write the same file, the first one can
  end with `SIGBUS`. Seen once, with a deliberate error.
- **An answer that could not be sent is lost.** The client gets no message about it and needs its own time limit; the log of the node says whether the save succeeded.
- **A failing `publish()` is not handled** (found in the source of `rclcpp`, not tested): it would end the node, or turn a finished save into `success: False`.
- **`filterGlobalMap.pcd` is written unfiltered,** with only a warning of PCL, if the bounding box of the map has more than 2³¹ voxels, empty ones included (with 0.4 m about 1 km x 1 km x 140 m). A few far points
  are enough. Not observed.
- Only the text of the save path is checked for `..`. A symbolic link inside the home directory can lead outside.

## Closing

- **A second Ctrl-C in the last milliseconds** can end the program with status -2 (`ros2 launch`: "process has died"): 4 of 120 closings of an idle node with a second signal 0 to 38 ms after the first. Saves are
  complete and answered by then. `ros2 launch` without a terminal sends such a second signal itself when its whole process group is signalled: 0 of 60 closings affected.
- **The stock containers** (`component_container`, `component_container_mt`) destroy their nodes without waiting for the signal thread of `rclcpp`. With that thread held for 100 ms, both use the same table at the
  same time in 5 of 5 closings each. This cannot be corrected in this package. No crash was observed.

## Several robots

Not supported yet. Published topics and services follow the namespace of the node, but the frames `camera_init` and `body` and the file `Log/mat_pre.txt` are fixed, and only one process may save into a directory.

## Reproducibility

- **The result depends on the kind of processor core.** Eigen detects the cache sizes once per process, on the core that runs the first filter update, and chooses its block sizes from them. On a hybrid Intel i9-13950HX, an
  earlier version gave two results, each bit-identical across its runs: one on the fast cores (48 KiB L1), one on the efficient cores (32 KiB), which differ by 15 mm, 0.43° and one keyframe. 10 of 10 replays on each kind
  of core confirm it. For comparisons, tie the node to one kind of core, for example with `taskset` or `docker run --cpuset-cpus`.
- **ROS 1 and ROS 2 do not give identical results.** Right after the port, with identical input, the poses differed by up to 76 mm and 0.97° on a 16 m drive. The first difference is a rounding of 1 to 3 float steps in
  `pcl::VoxelGrid` (gcc 7.5 and PCL 1.8.1 against gcc 13.3 and PCL 1.14.0, not separated); keyframe and loop decisions amplify it. Keyframes come 0 to 3 scans earlier than in ROS 1, so compare by time, not by equal
  stamps. Since then, ROS 2 also differs on purpose, see [Changes](development/changes.md).

## Concurrency analysis

Checked with ThreadSanitizer. `rclcpp`, the middleware, GTSAM and TBB were not instrumented.

- **Mapping with saves, and unloading from a container during a save:** 0 reports with code of this package on both sides.
- **Stress test that closes 600 nodes: 6 such reports,** 11 in an earlier run, and 2 more with a lost stack. They show two patterns: two callbacks of one group on two threads, and the last release of the callback gate against its
  last use. Two minimal nodes without this code show the same patterns, and an instrumented copy that makes the order inside `rclcpp` visible gives 0. This is a well-founded explanation, not a proof for each report; the copy adds
  order and could hide a real race.
- **Many reports between the estimator thread and TBB** inside GTSAM's iSAM2 update. Both patterns were reproduced without the node and the loop worker. That the synchronisation of TBB is not visible to the tool is a plausible
  explanation; the individual reports are unresolved.
- Reports with code of this package on one side only were compared by pattern, not one by one. Among them is one read of the ikd-Tree root without protection (`LocalMap::empty()`), the same as in the original project.

## Tools

- `tools/replay_ros2.sh` signals processes by their recorded number. If a process has already ended, a reused number could in principle be signalled. The window is a few seconds inside a container; not observed.
- The other log text is kept from the original project, including its spelling (`Find loop clousre frame`).
