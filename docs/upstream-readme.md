# README of the original project

[Back to the README](../README.md)

**This page describes the original ROS 1 program,** not the ROS 2 version of this branch. It is the README of [kahowang/FAST_LIO_SAM](https://github.com/kahowang/FAST_LIO_SAM) at commit `757d122`, translated from Chinese to English, with its datasets, videos,
notes, citation and acknowledgements. The commands use ROS Melodic. The code of the original is on the branch `master`.

Changes to the text: the animations are linked instead of embedded (together 134 MB), and notes in block quotes were added. The linked blog on csdn.net did not answer when this page was made (December 2026).

## Front_end : fastlio2      Back_end : lio_sam

<p align='center'>
    <img src="../FAST_LIO_SAM/pic/cover2.png " alt="drawing" width="200" height ="200"/>
    <img src="../FAST_LIO_SAM/pic/cover4.png" alt="drawing" width="200" height =200/>
    <img src="../FAST_LIO_SAM/pic/cover3.png" alt="drawing" width="200" height =200/>
    <img src="../FAST_LIO_SAM/pic/cover1.png" alt="drawing" width="200" height =200/>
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

[Animation: Indoor dataset](../FAST_LIO_SAM/pic/indoor.gif) (8 MB)



#### 2 .For outdoor dataset

dataset is from [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) **Walking dataset:** [[Google Drive](https://drive.google.com/drive/folders/1gJHwfdHCRdjP7vuT556pv8atqrCJPbUq?usp=sharing)]

Videos : [FAST-LIO-SAM's videos](https://www.bilibili.com/video/BV12Y4y1g7xN?spm_id_from=444.41.list.card_archive.click&vd_source=ed6bf57ee5a8e930b7a857e261dac86d)

```shell
roslaunch fast_lio_sam mapping_velodyne16_lio_sam_dataset.launch
rosbag  play  walking_dataset.bag
```

> This launch file is not kept in this fork; it is in upstream at `757d122`: [mapping_velodyne16_lio_sam_dataset.launch](https://github.com/kahowang/FAST_LIO_SAM/blob/757d1223cd8c97e70ab6d92c2e7299209a833fa2/FAST_LIO_SAM/launch/mapping_velodyne16_lio_sam_dataset.launch).

[Animation: Outdoor dataset, part 1](../FAST_LIO_SAM/pic/outdoor_1.gif) (16 MB)

[Animation: Outdoor dataset, part 2](../FAST_LIO_SAM/pic/outdoor_2.gif) (18 MB)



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

[Animation: Paths with GPS](../FAST_LIO_SAM/pic/gps_optimized_path.gif) (3 MB)

[Animation: Map with GPS](../FAST_LIO_SAM/pic/gps_optimized_with_map.gif) (13 MB)



#### 2.save_map

Enter the following command in a terminal; the map files are saved in the corresponding folder.

```shell
rosservice call /save_map "resolution: 0.0
destination: ''" 
success: True
```

FAST-LIO  Map (no gnss prior factor)  Red   ;    FAST-LIO-SAM  (with gnss prior factor) Blue

[Animation: Maps with and without GPS](../FAST_LIO_SAM/pic/gps_map.gif) (13 MB)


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

[Animation: Path in Mapviz, part 1](../FAST_LIO_SAM/pic/mapviz_1.gif) (22 MB)

[Animation: Path in Mapviz, part 2](../FAST_LIO_SAM/pic/mapviz_2.gif) (43 MB)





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

[CHANGELOG.md](../CHANGELOG.md) (translated; upstream original: https://github.com/kahowang/FAST_LIO_SAM/blob/master/%E6%9B%B4%E6%96%B0%E6%97%A5%E5%BF%97.md)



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
