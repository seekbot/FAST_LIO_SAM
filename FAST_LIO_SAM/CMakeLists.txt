cmake_minimum_required(VERSION 3.8)
project(fast_lio_sam)

# SET(CMAKE_BUILD_TYPE "Debug")
SET(CMAKE_BUILD_TYPE "Realese")

ADD_COMPILE_OPTIONS(-std=c++17 )
set( CMAKE_CXX_FLAGS "-std=c++17 -O3" )

add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fexceptions" )
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -pthread -std=c++0x -std=c++17 -fexceptions")

message("Current CPU archtecture: ${CMAKE_SYSTEM_PROCESSOR}")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)" )
  include(ProcessorCount)
  ProcessorCount(N)
  message("Processer number:  ${N}")
  if(N GREATER 4)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=3)
    message("core for MP: 3")
  elseif(N GREATER 3)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=2)
    message("core for MP: 2")
  else()
    add_definitions(-DMP_PROC_NUM=1)
  endif()
else()
  add_definitions(-DMP_PROC_NUM=1)
endif()

find_package(OpenMP QUIET)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}   ${OpenMP_C_FLAGS}")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

find_package( GTSAMCMakeTools )
find_package(GTSAM REQUIRED QUIET)

option(FAST_LIO_SAM_GNSS "Build the GNSS input (needs GeographicLib)" OFF)
if(FAST_LIO_SAM_GNSS)
  list(APPEND CMAKE_MODULE_PATH /usr/share/cmake/geographiclib)
  find_package(GeographicLib REQUIRED)
endif()

message(Eigen: ${EIGEN3_INCLUDE_DIR})

include_directories(include)
include_directories(SYSTEM   # third-party code
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  third_party)               # ikd-Tree, IKFoM: unmodified upstream code

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SaveMap.srv"
  "srv/SavePose.srv"
)

add_library(ikd_Tree third_party/ikd-Tree/ikd_Tree.cpp)
# ROS-free estimator code
add_library(fast_lio_sam_core STATIC
  src/core/preprocessing/lidar_preprocessor.cpp
  src/core/estimation/imu_processor.cpp
  src/core/estimation/lio_frontend.cpp
  src/core/estimation/process_model.cpp
  src/core/estimation/point_to_plane.cpp
  src/core/mapping/local_map.cpp
  src/core/mapping/keyframe_store.cpp
  src/core/mapping/loop_closer.cpp
  src/core/optimization/pose_graph.cpp
  src/core/io/map_saver.cpp
  src/core/runtime/estimator.cpp
  src/core/runtime/measurement_buffer.cpp
  src/core/runtime/estimator_worker.cpp
)
target_compile_options(fast_lio_sam_core PRIVATE -Wall -Wextra -Wpedantic)

# IKFoM's predict() triggers a false positive when inlined here
set_source_files_properties(src/core/estimation/imu_processor.cpp
  PROPERTIES COMPILE_OPTIONS -Wno-maybe-uninitialized
)

# and so does Eigen's umeyama() in PCL's ICP
set_source_files_properties(src/core/mapping/loop_closer.cpp
  PROPERTIES COMPILE_OPTIONS -Wno-array-bounds
)

set_target_properties(fast_lio_sam_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(fast_lio_sam_core ikd_Tree gtsam)

# ROS node, parameters and message conversion
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
add_library(fast_lio_sam_ros SHARED
  src/ros/lidar_conversion.cpp
  src/ros/extrinsic_lookup.cpp
  src/ros/message_conversion.cpp
  src/ros/parameters.cpp
  src/ros/visualization.cpp
  src/ros/laser_mapping_node.cpp
)
target_compile_options(fast_lio_sam_ros PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(fast_lio_sam_ros
  fast_lio_sam_core
  ${PCL_LIBRARIES}
  ${sensor_msgs_TARGETS}
  pcl_conversions::pcl_conversions
  rclcpp::rclcpp
  rclcpp_components::component
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${tf2_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  "${cpp_typesupport_target}"
)
if(FAST_LIO_SAM_GNSS)
  target_compile_definitions(fast_lio_sam_ros PUBLIC FAST_LIO_SAM_GNSS)
  target_include_directories(fast_lio_sam_ros PRIVATE src)   # GNSS_Processing.hpp
  target_link_libraries(fast_lio_sam_ros ${GeographicLib_LIBRARIES})
endif()

# the node for component containers
rclcpp_components_register_nodes(fast_lio_sam_ros "fast_lio_sam::ros::LaserMappingNode")

add_executable(fastlio_sam_mapping src/laserMapping.cpp)
target_compile_options(fastlio_sam_mapping PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(fastlio_sam_mapping fast_lio_sam_ros ${PCL_LIBRARIES})

install(TARGETS fastlio_sam_mapping DESTINATION lib/${PROJECT_NAME})
install(TARGETS ikd_Tree fast_lio_sam_ros LIBRARY DESTINATION lib)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # test_<name> is built from test/test_<name>.cpp and linked to LIBRARIES
  function(add_unit_tests)
    cmake_parse_arguments(ARG "" "" "LIBRARIES;TESTS" ${ARGN})
    foreach(name IN LISTS ARG_TESTS)
      ament_add_gtest(test_${name} test/test_${name}.cpp)
      target_link_libraries(test_${name} ${ARG_LIBRARIES})
    endforeach()
  endfunction()

  # these two do not need PCL
  add_unit_tests(LIBRARIES fast_lio_sam_core TESTS
    callback_gate
    pose_graph
  )
  add_unit_tests(LIBRARIES fast_lio_sam_core ${PCL_LIBRARIES} TESTS
    estimator
    estimator_worker
    imu_processor
    keyframe_store
    lidar_preprocessor
    lio_frontend
    local_map
    loop_closer
    map_saver
    measurement_buffer
    point_to_plane
  )
  add_unit_tests(LIBRARIES fast_lio_sam_ros ${PCL_LIBRARIES} TESTS
    extrinsic_lookup
    lidar_conversion
    message_conversion
    parameters
    visualization
  )
endif()

ament_package()
