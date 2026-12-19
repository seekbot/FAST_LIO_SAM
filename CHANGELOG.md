# FASTLIO-SAM changelog

Many thanks for all the stars and attention. I was busy with the autumn job search for a while and could not answer your questions. Recently I updated the code for the problems you reported in the issues, and recorded the changes here.

## 2022.12.9 update

commit 2d0a041ef776a52b2c4a4f6e66bf576804c4de45

1.The slow mapping when playing a dataset, which many of you mentioned, was caused by the optimised-compilation option being commented out in CMakeLists. Optimised compilation precompiles redundant parts of the code at build time to speed up running. It was commented out earlier for easier debugging. For faster mapping, enable the optimisation option in CMakeLists.

![image-20221221133801195](https://kaho-pic-1307106074.cos.ap-guangzhou.myqcloud.com/CSDN_Pictures/%E6%B7%B1%E8%93%9D%E5%A4%9A%E4%BC%A0%E6%84%9F%E5%99%A8%E8%9E%8D%E5%90%88%E5%AE%9A%E4%BD%8D/%E7%AC%AC%E4%BA%8C%E7%AB%A0%E6%BF%80%E5%85%89%E9%87%8C%E7%A8%8B%E8%AE%A11image-20221221133801195.png)

2.Removed the bundled livox_ros_driver package; download the Livox ROS driver from the Livox website if needed

## 2022.12.22 update

1.An earlier slip copied a blank variable into the code and broke the build; removed

![image-20221221134339652](https://kaho-pic-1307106074.cos.ap-guangzhou.myqcloud.com/CSDN_Pictures/%E6%B7%B1%E8%93%9D%E5%A4%9A%E4%BC%A0%E6%84%9F%E5%99%A8%E8%9E%8D%E5%90%88%E5%AE%9A%E4%BD%8D/%E7%AC%AC%E4%BA%8C%E7%AB%A0%E6%BF%80%E5%85%89%E9%87%8C%E7%A8%8B%E8%AE%A11image-20221221134339652.png)

2.Fixed an earlier bug where the program crashed midway through a dataset; debugging found a null pointer. Details:

![image-20221221134358947](https://kaho-pic-1307106074.cos.ap-guangzhou.myqcloud.com/CSDN_Pictures/%E6%B7%B1%E8%93%9D%E5%A4%9A%E4%BC%A0%E6%84%9F%E5%99%A8%E8%9E%8D%E5%90%88%E5%AE%9A%E4%BD%8D/%E7%AC%AC%E4%BA%8C%E7%AB%A0%E6%BF%80%E5%85%89%E9%87%8C%E7%A8%8B%E8%AE%A11image-20221221134358947.png)

## 2023.12.27 update

1.Fixed the frame conversion for the parking dataset: the LIO-SAM parking dataset GNSS coordinates are north-east-down, mapped to XYZ

![comiit-pic](FAST_LIO_SAM/pic/comiit-pic.png)

edited by kaho 2023.12.27