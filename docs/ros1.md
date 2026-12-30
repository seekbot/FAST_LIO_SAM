# ROS 1 version

[Back to the README](../README.md)

This repository also keeps the original ROS 1 program in a form that can be built and replayed reproducibly. It was the reference for the ROS 2 version and is not developed further.

| Ref | What |
|---|---|
| branch `master` | the original project at commit `757d122`, unchanged |
| tag `ros1-upstream-reference` | the original package code plus the additions below |
| branch `ros1-ref` | the same after a clean-up and the translation of comments and documents into English. The compiled program is unchanged (same SHA-256) |

`ros2` contains the history of both. The commands on this page belong to `ros1-ref`. On `ros2`, only `docker/`, `config/velodyne16.yaml` and `launch/mapping_velodyne16.launch` are left of the ROS 1 version; the ROS 2 node does not use them.

## Build and replay

```bash
git clone -b ros1-ref https://github.com/seekbot/FAST_LIO_SAM.git fast_lio_sam_ros1
cd fast_lio_sam_ros1
docker build -f docker/melodic.Dockerfile -t fast_lio_sam_ref:melodic .
docker run --rm -it -v $PWD/FAST_LIO_SAM:/home/dev/ws/src/fast_lio_sam fast_lio_sam_ref:melodic
# inside the container, in ~/ws
catkin_make -DCMAKE_PROJECT_fast_lio_sam_INCLUDE=/opt/fast_lio_sam_ref/reference_env.cmake
source devel/setup.bash
roslaunch fast_lio_sam mapping_husky_sim.launch
rosbag play --clock -k -d 2 <ROS 1 bag>    # second shell
```

Start the player only after the node runs. The 2 s delay (`-d 2`) lets the subscriber connect before the first scan; with the default of 0.2 s, the first scan can be lost and the run starts one scan later. `-k` keeps the clock running after the
end of the bag, otherwise the services do not answer.

## Added files

| Path | What |
|---|---|
| `docker/melodic.Dockerfile` | ROS 1 Melodic image: GTSAM 4.0.3 (borglab PPA), PCL 1.8.1, Eigen 3.3.4, gcc 7.5, Livox SDK and driver (only its `CustomMsg` type is used) |
| `docker/reference_env.cmake` | two CMake fixes for building the original code on Melodic (GeographicLib module path, `Boost::timer`), loaded with `-DCMAKE_PROJECT_fast_lio_sam_INCLUDE` |
| `config/husky_sim.yaml`, `launch/mapping_husky_sim.launch` | simulated Husky with a Velodyne VLP-16 in Gazebo, derived from `velodyne16`; simulation time on |
| `tools/adapt_sim_bag.py` | converts a Gazebo recording for ROS 1 and ROS 2, see [Validation](validation.md#regression-test) |
| `COLCON_IGNORE` | keeps the ROS 1 package out of a ROS 2 workspace; removed on `ros2` |

**Removed,** but still on `master`: the committed `build/` tree, data files in `Log/`, `doc/` with the README of FAST-LIO, the Chinese README, and the launch, configuration and RViz files for other sensors. `Log/` and `PCD/` stay as empty directories, because
the program writes into them.

## Known behaviour

The ROS 1 version keeps the behaviour of the original, including its defects. They are listed with their state in the ROS 2 version in [Changes](development/changes.md#defects-of-the-original).
