# Build fixes for FAST_LIO_SAM 757d122 on Melodic (CMake 3.10), loaded right after project()
list(APPEND CMAKE_MODULE_PATH /usr/share/cmake/geographiclib)  # FindGeographicLib.cmake
find_package(Boost REQUIRED COMPONENTS timer)                   # Boost::timer target for GTSAM
