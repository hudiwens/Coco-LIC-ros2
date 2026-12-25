cmake_minimum_required(VERSION 3.22)
project(coco_lic LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# the flags of Coco-LIC
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -g -w -pthread")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -msse4.2")
# The original gets these ones from PCL 1.13, if that was built from source with its default options. They change the
# rounding, and the program runs only on processors like the one of this machine.
option(COCO_LIC_NATIVE "Compile for the processor of this machine" OFF)
if(COCO_LIC_NATIVE)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -mfpmath=sse -march=native -mavx2")
endif()

set(COCO_LIC_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Coco-LIC" CACHE PATH "Sources of Coco-LIC")
if(NOT EXISTS "${COCO_LIC_SOURCE_DIR}/src/odom/odometry_manager.cpp")
  message(FATAL_ERROR "Coco-LIC not found: run git submodule update --init")
endif()

find_package(ament_cmake REQUIRED)
set(ROS_PACKAGES geometry_msgs nav_msgs rclcpp rosbag2_cpp rosbag2_storage sensor_msgs std_msgs tf2_msgs)
foreach(package ${ROS_PACKAGES})
  find_package(${package} REQUIRED)
endforeach()
find_package(OpenMP REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem iostreams program_options serialization thread)
find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io kdtree)
find_package(yaml-cpp REQUIRED)

# the ROS 1 headers that Coco-LIC includes; all of them are ros1_compat.h
set(COMPAT_DIR "${CMAKE_CURRENT_BINARY_DIR}/ros1")
foreach(header
    cocolic/feature_cloud cocolic/imu_array cocolic/pose_array
    cv_bridge/cv_bridge eigen_conversions/eigen_msg
    geometry_msgs/PointStamped geometry_msgs/Pose geometry_msgs/PoseStamped geometry_msgs/TransformStamped geometry_msgs/Vector3
    livox_ros_driver/CustomMsg nav_msgs/Odometry nav_msgs/Path pcl_conversions/pcl_conversions
    ros/assert ros/package ros/ros rosbag/bag rosbag/view
    sensor_msgs/Image sensor_msgs/Imu sensor_msgs/PointCloud sensor_msgs/PointCloud2
    tf/transform_broadcaster tf/transform_datatypes visualization_msgs/Marker visualization_msgs/MarkerArray)
  file(CONFIGURE OUTPUT "${COMPAT_DIR}/${header}.h" CONTENT "#include \"ros1_compat.h\"\n")
endforeach()

set(source "${COCO_LIC_SOURCE_DIR}/src")
file(GLOB tracker_sources "${source}/camera/*.cpp" "${source}/camera/optical_flow/*.cpp" "${source}/camera/rgb_map/*.cpp")
add_executable(odometry_node
  src/node.cpp
  ${source}/imu/imu_state_estimator.cpp
  ${source}/imu/imu_initializer.cpp
  ${source}/lidar/lidar_handler.cpp
  ${source}/lidar/velodyne_feature_extraction.cpp
  ${source}/lidar/livox_feature_extraction.cpp
  ${source}/odom/msg_manager.cpp
  ${source}/odom/trajectory_manager.cpp
  ${source}/odom/trajectory_estimator.cpp
  ${source}/odom/odometry_manager.cpp
  ${source}/odom/factor/analytic_diff/marginalization_factor.cpp
  ${source}/spline/trajectory.cpp
  ${source}/utils/parameter_struct.cpp
  ${source}/camera/loam/IMU_Processing.cpp
  ${tracker_sources}
)
target_include_directories(odometry_node PRIVATE
  ${COMPAT_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${source}
  ${source}/camera
  ${source}/camera/loam/include
  ${source}/camera/tools
  ${source}/camera/rgb_map
  ${OpenCV_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
target_compile_definitions(odometry_node PRIVATE ${PCL_DEFINITIONS})
# standard headers that Coco-LIC uses without including them; older compilers include them in others
target_compile_options(odometry_node PRIVATE "SHELL:-include cstdint" "SHELL:-include memory" "SHELL:-include mutex")
target_link_libraries(odometry_node
  Boost::filesystem Boost::iostreams Boost::program_options Boost::serialization Boost::thread
  Ceres::ceres
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
  yaml-cpp::yaml-cpp
  ${OpenCV_LIBS}
  ${PCL_LIBRARIES}
)
ament_target_dependencies(odometry_node ${ROS_PACKAGES})

install(TARGETS odometry_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ${COCO_LIC_SOURCE_DIR}/config config launch DESTINATION share/${PROJECT_NAME})
ament_package()
