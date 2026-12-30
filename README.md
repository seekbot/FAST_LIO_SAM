# FAST-LIO-SAM for ROS 2

LiDAR-inertial SLAM: the fast odometry of [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) with keyframes, loop closure and a pose graph in the style of
[LIO-SAM](https://github.com/TixiaoShan/LIO-SAM). This is the ROS 2 version of [kahowang/FAST_LIO_SAM](https://github.com/kahowang/FAST_LIO_SAM), which was
written for ROS 1. The method is that of the original; the code has been restructured into a tested library and a ROS 2 component, and defects were corrected.

[Features](#features) · [Architecture](#system-architecture-and-workflow) · [Requirements](#supported-sensors-and-requirements) · [Installation](#installation-and-building) ·
[Quick start](#quick-start) · [Configuration](#configuration) · [Interfaces](#ros-2-interfaces) · [Running](#running-online-slam-and-bag-replay) ·
[Saving](#saving-maps-and-trajectories) · [Results and limits](#validation-results-and-limitations) · [Documentation](#documentation) · [References](#references-and-acknowledgements)

## Features

- Tightly coupled LiDAR-inertial odometry at every scan, matched directly against an incremental map (ikd-Tree)
- Keyframe pose graph (iSAM2) with loop closure by ICP; corrections go back into the running odometry
- Map and trajectory of one moment saved by a service, while mapping goes on
- ROS 2 component: standalone program or in a container; the estimator itself is a library without ROS
- LiDAR mounting read from `/tf_static`; LiDARs that measure all points at one moment, as in simulators, are supported
- 150 unit tests and tools for reproducible replays

## System architecture and workflow

```mermaid
flowchart TD
  L[LiDAR scan] --> P[Preprocessing]
  I[IMU samples] --> F
  P --> F["LiDAR-inertial filter<br/>deskewing, scan matching"]
  F <--> M["Local map<br/>ikd-Tree"]
  F ==> O1(["Odometry and TF<br/>at every scan"])
  F --> K[Keyframes]
  K --> C["Loop closure<br/>search, ICP"]
  K --> G["Pose graph<br/>iSAM2"]
  C --> G
  G -. corrected poses .-> F
  G ==> O2(["Optimized trajectory<br/>and map"])
```

There are two results. The **odometry** is available at every scan and can jump when a loop is closed. The **optimized trajectory and map** consist of the keyframes; older poses still improve with
later loops. Modules, threads and the closing sequence: [Architecture](docs/architecture.md).

## Supported sensors and requirements

| Capability | State | Validated with |
|---|---|---|
| Odometry, keyframes, loop closure, saving | supported | complete drives **in simulation** |
| LiDAR that measures all points at one moment (`lidar_type: 5`, for example Gazebo `gpu_lidar`) | supported | complete drives in simulation |
| Velodyne layout (`2`) | supported | simulated data and unit tests; **no real sensor** |
| Ouster (`3`) and RoboSense (`4`) layouts | experimental | unit tests with synthetic clouds only |
| Standalone program, component containers | supported | replays; live operation only as a program |
| GNSS factors | experimental, optional build | unit tests; one synthetic drive with an earlier version |
| Livox | **not supported** | - |
| Several robots at once | **not supported** | - |

**You need** a 3D LiDAR and an IMU (validated with 10 Hz and 200 Hz), correct time stamps from one clock, and the fixed transform between both sensors.

| Dependency | Version used | Where it comes from |
|---|---|---|
| Ubuntu, ROS 2 | 24.04, Kilted | [ROS 2 installation](https://docs.ros.org/en/kilted/Installation.html). Other distributions are not tested |
| GTSAM | 4.3.1 | installed by `rosdep` (`ros-kilted-gtsam`) |
| PCL, Eigen, Boost | 1.14.0, 3.4.0, 1.83 | installed by `rosdep` |
| ikd-Tree, IKFoM | - | included in `FAST_LIO_SAM/third_party/`, unmodified |
| GeographicLib | 2.3 | optional, only for GNSS |

## Installation and building

In a terminal on Ubuntu 24.04 with ROS 2 Kilted and `colcon` (package `ros-dev-tools`). In a container of the public image `ros:kilted`, leave out `sudo`.

```bash
source /opt/ros/kilted/setup.bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone --depth 1 -b ros2 https://github.com/seekbot/FAST_LIO_SAM.git
cd ~/ros2_ws
sudo apt update
rosdep update --include-eol-distros
rosdep install --from-paths src --ignore-src --rosdistro kilted -y
colcon build --packages-select fast_lio_sam
source install/setup.bash
```

- If `rosdep update` says that no sources are initialised, run `sudo rosdep init` once. `--include-eol-distros` is needed because Kilted is marked as end-of-life in the ROS index.
- Every new terminal needs `source ~/ros2_ws/install/setup.bash`.
- The download is about 130 MB, mostly animations of the original project.
- Tests: `colcon test --packages-select fast_lio_sam`, then `colcon test-result --test-result-base build/fast_lio_sam`.

## Quick start

**1. Check the installation.** This needs no data. The node starts with the example configuration and waits for sensor messages:

```bash
ros2 launch fast_lio_sam mapping_husky_sim.launch.xml
```

In a second terminal, `ros2 node info /laserMapping` lists its topics and services. Stop the node with Ctrl-C.

**2. Prepare your data:** a rosbag2 recording or a running robot with

- a `sensor_msgs/PointCloud2` topic in one of the layouts above and a `sensor_msgs/Imu` topic, both published *reliable*, with different `frame_id`s;
- the transform between these two frames on `/tf_static`;
- some seconds at rest at the beginning.

**3. Adapt a copy of the example** and start:

```bash
cp ~/ros2_ws/src/FAST_LIO_SAM/FAST_LIO_SAM/config/husky_sim.yaml ~/my_robot.yaml
# change topics, lidar_type and blind in ~/my_robot.yaml, then:
ros2 run fast_lio_sam fastlio_sam_mapping \
    --ros-args --params-file ~/my_robot.yaml -p use_sim_time:=false
```

`Extrinsic from TF` and `IMU Initial Done` in the log show that the node works. For RViz 2, use the fixed frame `camera_init` and the topics `cloud_registered` and `path`; there is no ready-made configuration.
No recording is included. The public datasets of the original project are ROS 1 bags and have not been tried with this version; they are listed [here](docs/upstream-readme.md#quick-test).

## Configuration

The most important of the 42 parameters:

| Parameter | Meaning |
|---|---|
| `common.lid_topic`, `common.imu_topic` | input topics |
| `preprocess.lidar_type` | `2` Velodyne, `3` Ouster, `4` RoboSense, `5` all points at one moment. Must be set |
| `preprocess.blind` | drops points closer than this [m] |
| `filter_size_surf`, `filter_size_map` | voxel sizes of scan and local map [m]; `filter_size_map` at least 0.2 |
| `surroundingkeyframeAddingDistThreshold` | distance between keyframes [m] |
| `loopClosureEnableFlag`, `historyKeyframeSearchRadius` | loop closure on (default: off); search radius [m] |
| `savePCDDirectory` | directory for saved files, below the home directory |

All parameters, setting up a robot, tuning notes and GNSS: [Configuration](docs/configuration.md).

## ROS 2 interfaces

| | Name | Type |
|---|---|---|
| In | LiDAR and IMU topics from the configuration | `sensor_msgs/PointCloud2`, `sensor_msgs/Imu` |
| In | `/tf_static` | LiDAR frame in the IMU frame |
| Out | `Odometry` | `nav_msgs/Odometry`, pose of the IMU at every scan |
| Out | `path`, `fast_lio_sam/path_update` | `nav_msgs/Path`, odometry and optimized keyframes |
| Out | `cloud_registered`, `cloud_registered_body` | `sensor_msgs/PointCloud2`, scan in the map and IMU frame |
| Out | `fast_lio_sam/mapping/loop_closure_constraints` | `visualization_msgs/MarkerArray` |
| TF | `camera_init` → `body` | map to IMU |
| Service | `save_map`, `save_pose` | `fast_lio_sam/srv/SaveMap`, `fast_lio_sam/srv/SavePose` |

The map frame `camera_init` is the first pose of the IMU, so its z axis points up only if the IMU is mounted upright. Point layouts, time units, quality of service, all topics and files:
[Interfaces](docs/interfaces.md).

## Running online SLAM and bag replay

**Online,** on a robot with the system clock, start the node as in the quick start while the robot stands still. With a simulator, use `-p use_sim_time:=true`.

**From a recording,** start the node first and let the player publish the clock:

```bash
ros2 run fast_lio_sam fastlio_sam_mapping \
    --ros-args --params-file ~/my_robot.yaml -p use_sim_time:=true
# second terminal; -d 2 gives the node time to connect
ros2 bag play <bag> --clock 100 -d 2
```

All validation was done with the middleware `rmw_zenoh_cpp`. The commands on this page also work with the default middleware, but nothing was measured with it. To use Zenoh:

```bash
sudo apt install ros-kilted-rmw-zenoh-cpp
export RMW_IMPLEMENTATION=rmw_zenoh_cpp       # in every terminal
ros2 daemon stop                              # once after changing the middleware
ros2 run rmw_zenoh_cpp rmw_zenohd             # the router, in its own terminal
```

The node as a component in a container: [Architecture](docs/architecture.md#running-as-a-component). Replays that are compared bit by bit: [Validation](docs/validation.md#regression-test).

## Saving maps and trajectories

Nothing is saved when the node ends. Call this while it runs, also during the drive:

```bash
ros2 service call /save_map fast_lio_sam/srv/SaveMap \
    "{resolution: 0.0, destination: 'maps/run1'}"
```

This writes `GlobalMap.pcd` (full map), `filterGlobalMap.pcd` (downsampled), the keyframes and three trajectory files into `~/maps/run1`. `optimized_pose.txt` is in KITTI format, for example for
[evo](https://github.com/MichaelGrupp/evo): `evo_traj kitti ~/maps/run1/optimized_pose.txt -p`. `save_pose` writes only the trajectories. A save can insert a waiting loop and so
correct the running estimate.

## Validation results and limitations

All results come from **simulation** with a 16-ring LiDAR and an IMU at 200 Hz, on flat ground.

| Test | Result | Limit set beforehand |
|---|---|---|
| 169 m closed loop through a warehouse, one attempt, 219 keyframes | **17.0 mm RMS**, 30.5 mm largest (ROS 1 version: 21.9 mm RMS) | below 121.9 mm RMS |
| Two live runs of 77 s with a full turn in place, all outputs without alignment | at most 92 mm and 1.04° | 300 mm, 5° |
| The same runs: time for a whole scan, 95th percentile | 9.6 and 9.9 ms | 100 ms |
| The same runs: scans and IMU samples lost, saves incomplete | 0, 0 | 0, 0 |

**Not validated:** real sensors, deskewing on a spinning LiDAR, uneven ground, forest, long live operation, the benefit of loop closure (the drift was too small to show it).

**Know this before you use it:**

- Point times must have the unit that the layout expects. With seconds instead of microseconds (Velodyne layout), distortion by motion is not removed, without a message.
- Drivers that publish *best effort* are not received.
- A clock that jumps back, for example after a simulation reset, needs a restart of the node.
- An earlier version lost about 30° of heading in a turn in place in an almost empty scene. This is corrected in all tests since, but its root cause is formally not established.
- The analysis of the threads has open reports that are explained but not proven harmless.

Details: [Validation](docs/validation.md) and [Known issues](docs/known-issues.md).

## Documentation

| Page | Content |
|---|---|
| [Architecture](docs/architecture.md) | modules, threads, saving, closing, component |
| [Interfaces](docs/interfaces.md) | topics, services, frames, layouts, files |
| [Configuration](docs/configuration.md) | all parameters, own robot, GNSS |
| [Validation](docs/validation.md) | results, regression test, reference build |
| [Known issues](docs/known-issues.md) | limits with measured numbers |
| [ROS 1 version](docs/ros1.md), [original README](docs/upstream-readme.md) | the original program and its documentation |
| [Changes](docs/development/changes.md), [history](docs/development/history.md) | every difference to the original and how it was made |

Branches and tags of this repository:

| Branch or tag | Content |
|---|---|
| `ros2` | this version |
| tag `ros2-reference` | the version of the results above, for exact reproduction |
| `ros1-ref`, tag `ros1-upstream-reference` | ROS 1 version, reproducible |
| `master` | the original project, unchanged |

## References and acknowledgements

This work builds on [FAST_LIO_SAM](https://github.com/kahowang/FAST_LIO_SAM) by Jiahao Wang (kahowang), who joined FAST-LIO2 with the back end of LIO-SAM. Please cite it:

```bibtex
@misc{wang2022fast_lio_sam,
  title={FAST-LIO-SAM: FAST-LIO with Smoothing and Mapping.},
  author={Wang, Jiahao},
  howpublished={\url{https://github.com/kahowang/FAST_LIO_SAM}},
  year={2022}
}
```

- W. Xu, Y. Cai, D. He, J. Lin, F. Zhang: *FAST-LIO2: Fast Direct LiDAR-inertial Odometry*, [arXiv:2107.06829](https://arxiv.org/abs/2107.06829)
- T. Shan, B. Englot, D. Meyers, W. Wang, C. Ratti, D. Rus: *LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping*, [arXiv:2007.00258](https://arxiv.org/abs/2007.00258)
- Y. Cai, W. Xu, F. Zhang: *ikd-Tree: An Incremental K-D Tree for Robotic Applications*, [arXiv:2102.10808](https://arxiv.org/abs/2102.10808)

The original project thanks [FAST-LIO](https://github.com/hku-mars/FAST_LIO), [FAST_LIO_SLAM](https://github.com/gisbi-kim/FAST_LIO_SLAM), [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) and
[FAST_LIO_LC](https://github.com/yanliang-wang/FAST_LIO_LC), and yanliang-wang, minzhao-zhu and peili-ma for their help.

**Licence.** The licence information taken over from the original project is not consistent and has not been reconciled yet: `FAST_LIO_SAM/LICENSE` contains the GNU General Public License, version 2, while
`package.xml` names BSD. Single files carry their own notices: `src/laserMapping.cpp` (Carnegie Mellon University and others, BSD style) and IKFoM in `third_party/` (University of Hong Kong, University of Bremen, BSD style). ikd-Tree has no
notice here; its own repository uses GPL-2.0. Check this before you redistribute the software.
