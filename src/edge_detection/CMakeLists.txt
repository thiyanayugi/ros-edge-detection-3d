cmake_minimum_required(VERSION 3.0.2)
project(edge_detection)

## Compile as C++14, with optimization flags
add_compile_options(-std=c++14 -O3 -march=native -Wall -Wextra)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  cv_bridge
  image_transport
  image_geometry
  pcl_ros
  pcl_conversions
  message_filters
  tf2
  tf2_ros
  tf2_geometry_msgs
  message_generation
)

## Find OpenCV
find_package(OpenCV 4 REQUIRED)

## Find PCL
find_package(PCL 1.10 REQUIRED)

## Find Boost
find_package(Boost REQUIRED COMPONENTS filesystem system)

## Generate messages in the 'msg' folder
add_message_files(
  FILES
  EdgeDetectionResult.msg
  EdgePoint3D.msg
)

## Generate services in the 'srv' folder
add_service_files(
  FILES
  DetectEdges.srv
)

## Generate added messages and services with any dependencies listed here
generate_messages(
  DEPENDENCIES
  std_msgs
  sensor_msgs
  geometry_msgs
)

###################################
## catkin specific configuration ##
###################################
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES edge_detector_lib
  CATKIN_DEPENDS
    roscpp
    rospy
    std_msgs
    sensor_msgs
    geometry_msgs
    visualization_msgs
    cv_bridge
    image_transport
    image_geometry
    pcl_ros
    pcl_conversions
    message_filters
    tf2
    tf2_ros
    tf2_geometry_msgs
    message_runtime
  DEPENDS
    OpenCV
    PCL
    Boost
)

###########
## Build ##
###########

## Specify additional locations of header files
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

## Add PCL definitions
add_definitions(${PCL_DEFINITIONS})

## Declare a C++ library for EdgeDetector
add_library(edge_detector_lib
  src/EdgeDetector.cpp
)

add_dependencies(edge_detector_lib
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(edge_detector_lib
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

## 1. Basic edge detector executable (Level 1)
add_executable(edge_detector_basic
  src/edge_detector_basic.cpp
)

add_dependencies(edge_detector_basic
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(edge_detector_basic
  edge_detector_lib
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

## 2. Edge detection service server (Level 2)
add_executable(edge_detection_server
  src/edge_detection_server.cpp
)

add_dependencies(edge_detection_server
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(edge_detection_server
  edge_detector_lib
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

## 3. Edge detection service client (Level 2)
add_executable(edge_detection_client
  src/edge_detection_client.cpp
)

add_dependencies(edge_detection_client
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(edge_detection_client
  edge_detector_lib
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${Boost_LIBRARIES}
)

## 4. Depth to pointcloud node (Level 3)
add_executable(depth_to_pointcloud
  src/depth_to_pointcloud.cpp
)

add_dependencies(depth_to_pointcloud
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(depth_to_pointcloud
  edge_detector_lib
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${PCL_LIBRARIES}
)

## 5. Edge visualization node (Level 3)
add_executable(edge_visualization
  src/edge_visualization.cpp
)

add_dependencies(edge_visualization
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(edge_visualization
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

#############
## Install ##
#############

## Mark executables for installation
install(TARGETS
  edge_detector_basic
  edge_detection_server
  edge_detection_client
  depth_to_pointcloud
  edge_visualization
  edge_detector_lib
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Mark cpp header files for installation
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.hpp"
)

## Mark other files for installation (launch, config, etc.)
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)

install(DIRECTORY rviz/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/rviz
)

## Mark Python scripts for installation
catkin_install_python(PROGRAMS
  scripts/gripper_joint_publisher.py
  scripts/static_joint_publisher.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

#############
## Testing ##
#############

## Add gtest based cpp test target and link libraries
# catkin_add_gtest(${PROJECT_NAME}-test test/test_edge_detector.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

