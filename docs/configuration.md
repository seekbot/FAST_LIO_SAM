# Configuration

[Back to the README](../README.md)

- [Setting up your own robot](#setting-up-your-own-robot)
- [Parameters](#parameters)
- [Tuning notes](#tuning-notes)
- [GNSS input](#gnss-input)
- [Refused and ignored settings](#refused-and-ignored-settings)

All parameters are read once at the start. `config/husky_sim.yaml` is a complete example: a simulated Clearpath Husky with a
16-ring LiDAR and an IMU at 200 Hz in Gazebo. Its launch file `mapping_husky_sim.launch.xml` sets five more values.

## Setting up your own robot

1. **Copy the example** and change at least these values:

   | Parameter | Set it to |
   |---|---|
   | `common.lid_topic`, `common.imu_topic` | your topics |
   | `preprocess.lidar_type` | the layout of your driver, see [LiDAR layouts](interfaces.md#lidar-layouts) |
   | `preprocess.blind` | a bit more than the distance from the LiDAR to the farthest part of the robot, in m |
   | `savePCDDirectory` | directory for maps, below your home directory |

2. **Provide the mounting** of the LiDAR on `/tf_static`: a chain of static transforms between the `frame_id` of the IMU messages and the one of
   the LiDAR messages. A robot description with `robot_state_publisher` does this, or by hand:

   ```bash
   ros2 run tf2_ros static_transform_publisher \
       --x 0.1 --y 0.0 --z 0.2 --roll 0 --pitch 0 --yaw 0 \
       --frame-id imu_link --child-frame-id lidar_link
   ```

3. **Start the node** with your file. The robot must stand still for the first seconds, because the IMU initialisation measures gravity:

   ```bash
   ros2 run fast_lio_sam fastlio_sam_mapping \
       --ros-args --params-file my_robot.yaml -p use_sim_time:=false
   ```

The file needs the header `/**:` and `ros__parameters:`. Values that are declared as floating-point numbers need a decimal point: ROS 2 refuses `blind: 1`.

## Parameters

Names and most defaults are those of the original project, including their spelling. "Example" is the value in `husky_sim.yaml` or its launch file; "=" means the
default. `use_sim_time` is the usual ROS 2 parameter; the example launch file sets it to true.

**Topics and output**

| Name | Default | Example | Unit | Meaning |
|---|---|---|---|---|
| `common.lid_topic` | `/livox/lidar` | `/husky/lidar/points` | - | LiDAR input |
| `common.imu_topic` | `/livox/imu` | `/husky/imu/data` | - | IMU input |
| `common.gnss_topic` | `/gps/fix` | = | - | GNSS input, only in a build with GNSS |
| `publish.path_en` | true | = | - | publish paths and the keyframe submap |
| `publish.scan_publish_en` | true | = | - | publish scans |
| `publish.dense_publish_en` | true | = | - | all points in the map frame instead of the downsampled ones |
| `publish.scan_bodyframe_pub_en` | true | = | - | publish the scan in the IMU frame too |
| `savePCDDirectory` | `/Downloads/LOAM/` | `/out/` | path | save directory below the home directory |

**LiDAR preprocessing**

| Name | Default | Example | Unit | Meaning |
|---|---|---|---|---|
| `preprocess.lidar_type` | 1 (refused) | 5 | - | 2 Velodyne, 3 Ouster, 4 RoboSense, 5 snapshot. Must be set |
| `preprocess.blind` | 0.01 | 1.0 | m | drop points closer than this |
| `preprocess.scan_line` | 16 | = | - | number of rings; used only if the cloud has no point times |
| `preprocess.scan_rate` | 10 | = | Hz | scan rate; used only if the cloud has no point times |
| `point_filter_num` | 2 | 4 | - | keep every n-th raw point |

**Filter and local map**

| Name | Default | Example | Unit | Meaning |
|---|---|---|---|---|
| `max_iteration` | 4 | 3 | - | iterations of the filter update per scan |
| `filter_size_surf` | 0.5 | = | m | voxel size of a scan before matching |
| `filter_size_map` | 0.5 | = | m | voxel size of the local map. Keep it at 0.2 or more, see [Tuning notes](#tuning-notes) |
| `cube_side_length` | 1000 | = | m | side of the local map kept around the LiDAR |
| `mapping.det_range` | 100 | = | m | LiDAR range; decides when the local map moves |
| `mapping.gyr_cov` | 0.1 | = | (rad/s)² | gyroscope noise |
| `mapping.acc_cov` | 0.1 | = | (m/s²)² | accelerometer noise |
| `mapping.b_gyr_cov` | 0.0001 | = | (rad/s²)² | random walk of the gyroscope bias |
| `mapping.b_acc_cov` | 0.0001 | = | (m/s³)² | random walk of the accelerometer bias |
| `mapping.extrinsic_est_en` | true | false | - | refine the LiDAR mounting online, starting from the one in TF. Turn it off if the mounting is known |
| `numberOfCores` | 2 | 4 | - | threads for cloud transforms and the preparation of ICP |

**Keyframes and loop closure**

| Name | Default | Example | Unit | Meaning |
|---|---|---|---|---|
| `surroundingkeyframeAddingDistThreshold` | 20 | 1.0 | m | distance to the last keyframe for a new one |
| `surroundingkeyframeAddingAngleThreshold` | 0.2 | = | rad | the same for roll, pitch or yaw |
| `loopClosureEnableFlag` | false | true | - | turn loop closure on |
| `loopClosureFrequency` | 1.0 | 4.0 | Hz | searches per second |
| `historyKeyframeSearchRadius` | 10 | 1.5 | m | search radius for an old keyframe |
| `historyKeyframeSearchTimeDiff` | 30 | = | s | smallest age of the old keyframe |
| `historyKeyframeSearchNum` | 25 | 20 | - | neighbours on each side of the old keyframe in the ICP target |
| `historyKeyframeFitnessScore` | 0.3 | = | m² | largest ICP fitness of an accepted loop |
| `mappingSurfLeafSize` | 0.2 | 0.4 | m | voxel size before ICP and of the filtered saved map |
| `recontructKdTree` | false | true | - | rebuild the local map from the keyframes after a loop |
| `globalMapVisualizationSearchRadius` | 1000 | = | m | radius of the keyframe submap, also used for the rebuild |
| `globalMapVisualizationPoseDensity` | 10 | = | m | one keyframe per cell of this size in the submap and in the rebuilt map; above 0 |
| `globalMapVisualizationLeafSize` | 1.0 | = | m | voxel size of the submap |

**GNSS** (without effect in a build without GNSS)

| Name | Default | Example | Unit | Meaning |
|---|---|---|---|---|
| `useGpsElevation` | false | = | - | use the height of the GNSS positions |
| `gpsCovThreshold` | 2.0 | = | m² | largest variance of a position that is used |
| `poseCovThreshold` | 25 | = | m² | GNSS is used only while the pose is less certain than this |
| `mapping.extrinT_Gnss2Lidar` | empty | = | m | translation of the GNSS frame into the map frame, 3 values |
| `mapping.extrinR_Gnss2Lidar` | empty | = | - | rotation of the GNSS frame into the map frame, 9 values, row by row |

## Tuning notes

- **Local map not too dense:** a plane is only used if its five map points spread enough to exclude a line (0.02246 m², a constant). The spread grows with the
  square of the point distance. On a regular grid, good planes start to be refused at 0.15 m, and below 0.106 m all are. Keep `filter_size_map` at 0.2 m or more;
  the node does not check it.
- **Local map box:** `cube_side_length` must be more than 3.5 times `mapping.det_range`. Otherwise the box moves with every scan and deletes map points, even at rest.
- **Loop closure:** the search radius must be larger than the expected drift. A loop is weighted by its ICP fitness on all six axes, which is much weaker than an
  odometry step: 400 to 800 times in translation and 40,000 to 80,000 times in rotation for a fitness of 0.04 to 0.08.
- **Many keyframes in one place:** if a sensor is turned on the spot, the angle threshold can create many similar keyframes in a short time. The original project
  reports that this made the optimisation diverge with a handheld LiDAR. Adapt the thresholds.
- **Memory** grows with the drive, because all keyframe clouds are kept.

## GNSS input

Optional and off by default. It needs [GeographicLib](https://geographiclib.sourceforge.io) and its own build option:

```bash
sudo apt install libgeographiclib-dev
colcon build --packages-select fast_lio_sam --cmake-args -DFAST_LIO_SAM_GNSS=ON
```

**State of validation:** last run with GNSS messages on one synthetic drive, with an earlier version; since then compiled and unit-tested only. Accuracy with a real receiver has
never been measured.

- **It starts late.** A factor is added only when the position variance of the last keyframe reaches `poseCovThreshold`. With the default of 25 m² that takes about 420 keyframes,
  1 m apart on a straight line without loops (estimated from the odometry variances). The GNSS example of the original project uses 0.
- **Distances:** no factor until the last keyframe is 5 m from the first, then at most one every 5 m. Drives within 5 m never use GNSS.
- The first valid message only sets the origin.
- **The driver must fill in `status.status`.** The default of the message means "unknown" and is refused, like messages without a finite position or, with `useGpsElevation`,
  without an altitude. Variances must be finite and not negative; they are raised to at least 1 m².
- **Missing altitude** with `useGpsElevation: false`: the altitude of the origin is used, 0 m if the origin had none. The horizontal error is about 0.016 m per km for each 100 m of
  height error; z in `gnss_path` and `gnss_pose.txt` is then not meaningful.
- **`useGpsElevation: false` assumes that z of the map is vertical:** it replaces z of the measurement by z of the pose. The map frame is the first IMU pose; in `husky_sim.yaml` its
  x axis is vertical, so GNSS cannot be used with that example as it is.
- `mapping.extrinT_Gnss2Lidar` and `mapping.extrinR_Gnss2Lidar` align the GNSS frame (north, east, down) with the map frame. They are not the lever arm of the antenna, and they are
  required with GNSS: 3 and 9 finite values, a valid rotation within 10⁻³. Covariances are not rotated.
- A position counts for a scan if it arrives before that scan is taken.

## Refused and ignored settings

The node ends at the start with exit code 1 if

- `preprocess.lidar_type` is not 2, 3, 4 or 5;
- `point_filter_num`, `preprocess.scan_line` or `preprocess.scan_rate` is below 1, or `preprocess.blind` is negative or not finite;
- loop closure is on and `loopClosureFrequency` or `mappingSurfLeafSize` is not finite and above 0, or `historyKeyframeSearchNum` is negative;
- `globalMapVisualizationPoseDensity` is not finite and above 0;
- `mapping.extrinsic_T` or `mapping.extrinsic_R` is set: the mounting comes from TF;
- `feature_extract_enable` or `runtime_pos_log_enable` is true: these features were removed.

`pcd_save.pcd_save_en: true` only gives a warning; use the service `save_map`. Other unknown keys, for example from a configuration of the original project, are ignored by ROS 2
without a message.
