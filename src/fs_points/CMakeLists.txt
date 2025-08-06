cmake_minimum_required(VERSION 3.8)
cmake_policy(VERSION 3.14)  # 強制 CMake 使用新版本的行為
cmake_policy(SET CMP0074 NEW)
cmake_policy(SET CMP0144 NEW)

project(fs_points)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON) # vscode include path
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-O3 -pthread -fexceptions")

# 設定 Eigen 和 FLANN 路徑，確保 CMake 能正確找到它們
set(EIGEN_ROOT "/usr/include/eigen3" CACHE PATH "Path to Eigen3")
set(FLANN_ROOT "/usr" CACHE PATH "Path to FLANN")
set(PCL_DIR "/usr/lib/x86_64-linux-gnu/cmake/pcl")  # 設定 PCL CMake 目錄

# 使用 ROS 2 的 ament_cmake
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(PCL REQUIRED)  # 確保這行是在 PCL_DIR 設定之後

# 指定 include 目錄，確保 FS_Process.h 可見
include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
)

# 添加可執行文件
add_executable(fs_points_node src/fs_points.cpp src/FS_Process.cpp)

# 設定編譯依賴
ament_target_dependencies(fs_points_node
  rclcpp
  sensor_msgs
  pcl_conversions
  pcl_ros
  PCL
)

install(TARGETS fs_points_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()


