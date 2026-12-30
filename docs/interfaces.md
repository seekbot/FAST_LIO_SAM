# ROS 2 interfaces

[Back to the README](../README.md)

- [Subscribed topics](#subscribed-topics)
- [Published topics](#published-topics)
- [Transforms and frames](#transforms-and-frames)
- [Services](#services)
- [Saved files](#saved-files)
- [Conventions](#conventions)

Names without a leading slash follow the namespace of the node. The node is called `laserMapping`.

## Subscribed topics

| Topic | Type | Content |
|---|---|---|
| `common.lid_topic`, default `/livox/lidar` | `sensor_msgs/PointCloud2` | LiDAR scans, layout by `preprocess.lidar_type` |
| `common.imu_topic`, default `/livox/imu` | `sensor_msgs/Imu` | angular rate in rad/s; acceleration in m/s² or g, because it is scaled so that standstill reads 9.81 m/s². The orientation in the message is not used |
| `/tf_static` | `tf2_msgs/TFMessage` | LiDAR pose in the IMU frame; only until it is known |
| `common.gnss_topic`, default `/gps/fix` | `sensor_msgs/NavSatFix` | only in a build with GNSS, see [Configuration](configuration.md#gnss-input) |

- **Quality of service:** all sensor subscriptions are *reliable*. A driver that publishes *best effort*, as many do for sensor data, is not
  received. Set the driver to reliable or relay the topic.
- The default topic names come from the original project. Livox messages are not supported, see [Known issues](known-issues.md#sensors-and-input-data).
- The names are absolute by default. A relative name in the configuration follows the namespace.

### LiDAR layouts

| `lidar_type` | Fields that are read | Time of a point |
|---|---|---|
| 2 Velodyne | `x y z intensity time ring` | `time`: `float32` in **microseconds** since the stamp of the scan |
| 3 Ouster | `x y z intensity t reflectivity ring ambient range` | `t`: `uint32` in nanoseconds since the stamp |
| 4 RoboSense | `x y z curvature normal_x ring` | `normal_x`: `float32` in microseconds; `curvature` holds the intensity |
| 5 snapshot | `x y z intensity` | all points at the stamp of the scan, as simulated LiDARs such as Gazebo's `gpu_lidar` measure |

- **Check the unit of your driver.** With times in seconds, a scan would be treated as if it had no duration, so the motion distortion is not
  removed. There is no message about it.
- Types 2 and 4: if the last point has no time above 0, the times are guessed from the azimuth. This assumes a clockwise spin and uses
  `scan_line` and `scan_rate`. Do not use this for a simulated LiDAR; use type 5.
- Points that are not finite are ignored. Times and intensities are not checked.

## Published topics

| Topic | Type | Content |
|---|---|---|
| `Odometry` | `nav_msgs/Odometry` | pose of the IMU at every scan |
| `path` | `nav_msgs/Path` | the same poses, every 10th scan |
| `fast_lio_sam/path_update` | `nav_msgs/Path` | all keyframes after optimisation, each with its own time; every 10th scan (*) |
| `cloud_registered` | `sensor_msgs/PointCloud2` | current scan in the map frame |
| `cloud_registered_body` | `sensor_msgs/PointCloud2` | current scan in the IMU frame |
| `gnss_path` | `nav_msgs/Path` | GNSS positions; empty without the GNSS build |

Below `fast_lio_sam/mapping/`:

| Topic | Type | Content |
|---|---|---|
| `keyframe_submap` | `sensor_msgs/PointCloud2` | map of the keyframes around the robot, every 100th scan (*) |
| `map_global_optimized` | `sensor_msgs/PointCloud2` | filtered map, published by `save_map` (*) |
| `loop_closure_constraints` | `visualization_msgs/MarkerArray` | accepted loops |
| `icp_loop_closure_history_cloud` | `sensor_msgs/PointCloud2` | target of the last loop alignment (*) |
| `icp_loop_closure_corrected_cloud` | `sensor_msgs/PointCloud2` | aligned scan of the last accepted alignment (*) |

(*) only while the topic has a subscriber.

`publish.path_en: false` turns off the paths and the submap, `publish.scan_publish_en: false` both scans, `publish.scan_bodyframe_pub_en: false` only the one in the IMU frame.

## Transforms and frames

| Transform | Published by | Meaning |
|---|---|---|
| `camera_init` → `body` | this node, `/tf`, every scan | pose of the IMU in the map |
| IMU frame → LiDAR frame | **you**, on `/tf_static` | mounting of the LiDAR; any static chain between the two frames works |

```mermaid
flowchart TD
  M["camera_init<br/>map"] -->|this node| B["body<br/>IMU"]
  I["frame_id of the IMU"] -->|/tf_static| L["frame_id of the LiDAR"]
```

- **The map frame is the first IMU pose.** Its z axis points up only if the IMU is mounted upright.
- The names `camera_init` and `body` are fixed. `body` is the same place as the frame of the IMU messages, but the node does not connect the
  two trees.
- The IMU and LiDAR frame names come from the first message of each sensor. They must not be empty or equal. If both sensors really share a
  frame, use two names and an identity transform. A message whose `frame_id` changes later is refused with an error.
- The transform must arrive within 10 s after the first LiDAR message (computer time); until then the measurements wait. Afterwards the
  node ends with one error and exit code 1.
- A joint that moves between IMU and LiDAR is not supported.

## Services

| Service | Type | Effect |
|---|---|---|
| `save_map` | `fast_lio_sam/srv/SaveMap` | writes map and poses of one moment |
| `save_pose` | `fast_lio_sam/srv/SavePose` | writes only the three pose files |

Both have the same fields:

| Field | Meaning |
|---|---|
| `float32 resolution` | voxel size of the filtered map in m, at least 0.01. `0.0`: `mappingSurfLeafSize`. Not used by `save_pose` |
| `string destination` | directory below `$HOME`. Empty: `savePCDDirectory` |
| `bool success` (answer) | true only if every file was written |

- `maps` and `/maps` mean the same directory, `$HOME/maps`. It is created if it is missing. A path with `..` is refused. Symbolic links are followed.
- Files with the same name are overwritten.
- Use `save_map` alone if map and poses must belong together: between two calls, another scan can be processed.
- What a save does to the running estimate: [Saving while mapping](architecture.md#saving-while-mapping).

## Saved files

| File | Written by | Content |
|---|---|---|
| `GlobalMap.pcd` | `save_map` | all keyframe clouds at the optimised poses, full resolution |
| `filterGlobalMap.pcd` | `save_map` | the same, downsampled |
| `SurfMap.pcd` | `save_map` with a `resolution` above 0 | copy of the filtered map |
| `trajectory.pcd` | `save_map` | positions of the keyframes |
| `transformations.pcd` | `save_map` | keyframes with position, roll, pitch, yaw and time |
| `optimized_pose.txt` | both | keyframe poses after optimisation, KITTI format |
| `without_optimized_pose.txt` | both | every 10th filter pose, KITTI format. **Not a pure odometry:** it contains the loop corrections |
| `gnss_pose.txt` | both | GNSS positions; empty without GNSS |

KITTI format: one line per pose with the first three rows of the 4 x 4 matrix, 6 decimals. In every file, roll, pitch and yaw mean
`R = Rz(yaw) Ry(pitch) Rx(roll)`. The poses are those of the IMU in the map frame.

While it runs, the node also writes `Log/mat_pre.txt` in the **source** folder of the package: one line per processed scan with the predicted state. The
replay tools use it.

## Conventions

- **Stamp of the outputs:** end of the scan, i.e. header stamp plus the time of the last point (1 µs for snapshot LiDARs).
- **Covariance in `Odometry`:** order x, y, z, then rotation about the fixed axes of `camera_init`, as ROS defines it. It comes from the filter, not
  from the pose graph.
- The twist in `Odometry` is not filled in.
- `path_update` and the saved poses change after a loop closure; `path` keeps the poses as they were published.
