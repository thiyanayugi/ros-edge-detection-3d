# ROS Edge Detection with 3D Visualization - Technical Documentation

​ **_Thiyanayugi Mariraj_**

---

## Executive Summary

This package provides a complete implementation of edge detection for robotic vision applications across three integrated levels: Basic standalone edge detection, Vision_ROS service architecture, and Robot_ROS 3D visualization. The solution emphasizes code quality, modularity, and adherence to professional software engineering practices.

## Quick Launch - Complete System

```bash
roslaunch edge_detection robot_ros_complete.launch
```

This single command launches the complete system including robot visualization, edge detection, 3D conversion, RViz markers, and automatic bag file playback.

### Demo Video

A complete demonstration video (`Robot_ROS_Rviz.mp4`) is included in the repository showing the full system in action. The video demonstrates:

- Real-time edge detection with ArUco marker-based ROI
- 3D point cloud generation from RGB-D data
- RViz visualization with MIRA robotic arm
- Synchronized bag file playback with TF transformations

---

## System Requirements

### Operating Environment

- **Operating System**: Ubuntu 20.04 LTS (Focal Fossa)
- **ROS Distribution**: ROS Noetic Ninjemys
- **Compiler**: GCC 7.5+ with C++14 support

### Dependencies

- **OpenCV**: 4.x (with aruco module)
- **PCL**: 1.10 or later
- **Boost**: Filesystem and system libraries
- **ROS Packages**: cv_bridge, image_transport, pcl_ros, message_filters, tf2

---

## Installation Instructions

### Step 1: Install System Dependencies

```bash
sudo apt update
sudo apt install -y \
    ros-noetic-desktop-full \
    libopencv-dev \
    libpcl-dev \
    libboost-filesystem-dev \
    ros-noetic-cv-bridge \
    ros-noetic-image-transport \
    ros-noetic-image-geometry \
    ros-noetic-pcl-ros \
    ros-noetic-pcl-conversions \
    ros-noetic-message-filters \
    ros-noetic-tf2-ros \
    ros-noetic-tf2-geometry-msgs
```

### Step 2: Workspace Setup

```bash
# Create catkin workspace if not exists
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src

# Clone or copy the edge_detection package into src/
# Package structure as provided in submission

cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### Step 3: Verify Installation

```bash
# Verify package is found
rospack find edge_detection

# Expected output: /home/user/catkin_ws/src/edge_detection
```

---

## Implementation Level 1: Basic Edge Detection

**Objective**: Implement modular, object-oriented edge detection capable of handling different image sizes, checkerboard configurations, and robust to noise and rotation.

### Implementation

The solution provides a C++ `EdgeDetector` class with support for multiple algorithms:

- Canny edge detection (primary)
- Sobel gradient-based detection
- Laplacian second-derivative detection
- Hough Line Transform for geometric patterns

### Usage Instructions

```bash
# Navigate to package directory
cd $(rospack find edge_detection)

# Process sample images (5 provided test images)
rosrun edge_detection edge_detector_basic data/Image_1.png canny
rosrun edge_detection edge_detector_basic data/Image_2.png canny
rosrun edge_detection edge_detector_basic data/Image_3.png canny
rosrun edge_detection edge_detector_basic data/Image_4.png canny
rosrun edge_detection edge_detector_basic data/Image_5.jpg canny

# Process custom images
rosrun edge_detection edge_detector_basic /path/to/image.png canny

```

---

## Implementation Level 2: Vision_ROS Service

**Features**:

1. ROS service definition (.srv) for edge detection
2. Service server and client implementation
3. Process images from ROS bag file topics
4. Convert 2D edge pixels to 3D coordinates using depth data

### Service Definition

File: `srv/DetectEdges.srv`

```
# Request
sensor_msgs/Image input_image
string algorithm
float32 canny_low
float32 canny_high
---
# Response
sensor_msgs/Image edges_image
sensor_msgs/Image visualization_image
geometry_msgs/Point[] edge_pixels
bool success
string message
```

### Launch Instructions

```bash
# Terminal 1: Launch Vision_ROS system
roslaunch edge_detection vision_ros.launch

# Terminal 2: Play bag file with clock synchronization
rosbag play --clock -l /path/to/bagfile.bag
```

The launch file automatically starts:

- Edge detection service server
- Image topic subscriber (synchronized RGB, depth, camera_info)
- 2D to 3D conversion node
- Point cloud publisher
- RViz visualization

### Published Topics

- `/detect_edges` (service) - Edge detection service
- `/edge_detection/edges` - Binary edge image (sensor_msgs/Image)
- `/edge_detection/visualization` - Green edge overlay (sensor_msgs/Image)
- `/edge_detection/edge_points` - 3D point cloud (sensor_msgs/PointCloud2)

---

## Implementation Level 3: Robot_ROS Visualization

**Features**:

1. Visualize 3D edge points as RViz markers
2. Display markers together with robot URDF model
3. Real-time visualization synchronized with bag file playback

### Complete System Launch

```bash
# Single command launches entire system
roslaunch edge_detection robot_ros_complete.launch
```

This launch file executes the following:

1. Sets `/use_sim_time` parameter for bag file synchronization
2. Loads MIRA robot URDF model with Robotiq 2F-140 gripper
3. Starts robot_state_publisher for TF frame broadcasting
4. Launches gripper and arm joint state publishers
5. Starts edge detection service server
6. Starts 2D to 3D conversion node
7. Starts RViz marker visualization node
8. Opens RViz with pre-configured display settings
9. Automatically plays bag (withoutpointcloud.bag) file with `--clock` flag

### Launch File Parameters

```bash
# Specify custom bag file
roslaunch edge_detection robot_ros_complete.launch \
    bag_file:=/path/to/custom/bagfile.bag

# Disable automatic bag playback
roslaunch edge_detection robot_ros_complete.launch play_bag:=false

# Disable RViz for headless operation
roslaunch edge_detection robot_ros_complete.launch start_rviz:=false

# Change target coordinate frame
roslaunch edge_detection robot_ros_complete.launch target_frame:=camera_link
```

**Default bag file location**: `~/edge_detection_data/withoutpointcloud.bag`

### RViz Visualization

The system displays:

1. **Robot Model**: MIRA robotic arm with Robotiq gripper
2. **3D Edge Points**: Colored markers representing detected edges in 3D space
3. **Coordinate Frames**: TF tree showing all robot links and camera frames
4. **Real-time Updates**: Markers synchronized with bag file playback

**Marker Specifications:**

- Topic: `/edge_points_marker`
- Type: `visualization_msgs/MarkerArray`
- Marker Type: POINTS
- Color: RGB from camera image or green fallback
- Scale: 0.005m (configurable)
- Frame: `base_link` (transformed from camera frame via TF2)

---

## Implementation Details

### System Architecture

```
                    Bag File Topics
                          ↓
    ┌─────────────────────┴─────────────────────┐
    │                                            │
    ↓                                            ↓
RGB Image ──┐                            Depth Image
            │                                    │
            ↓                                    ↓
    Edge Detection ──→ 2D Edge Pixels ──→ 3D Projection
            │                                    │
            ↓                                    ↓
    Visualization Image              Point Cloud (X,Y,Z,RGB)
                                                 │
                                                 ↓
                                    TF2 Transform to base_link
                                                 │
                                                 ↓
                                         RViz Markers
                                                 │
                                                 ↓
                                    Display with Robot Model
```

### 3D Projection Implementation

**Mathematical Model - Pinhole Camera:**

Given:

- Pixel coordinates: (u, v)
- Depth value: Z (meters)
- Camera intrinsics: fx, fy (focal lengths), cx, cy (principal point)

3D coordinate computation:

```
X = (u - cx) × Z / fx
Y = (v - cy) × Z / fy
Z = depth_value
```

**Implementation Steps:**

1. Subscribe to synchronized RGB, depth, and camera_info topics
2. Extract camera intrinsic matrix K from CameraInfo message
3. Detect edges in RGB image
4. For each edge pixel (u,v):
   - Retrieve depth value Z from aligned depth image
   - Validate depth (check for NaN, zero, out-of-range)
   - Apply pinhole projection formula
   - Extract RGB color from color image
5. Construct PointCloud2 message with XYZRGB fields
6. Publish point cloud

### Coordinate Frame Transformations

**TF2 Pipeline:**

```
camera_color_optical_frame (edge detection occurs here)
         ↓
    [TF2 lookup]
         ↓
base_link (robot base frame)
         ↓
  RViz markers published
```

**Implementation:**

```cpp
// Transform point from camera frame to robot base frame
geometry_msgs::PointStamped pt_camera, pt_base;
pt_camera.header.frame_id = "camera_color_optical_frame";
pt_camera.point.x = X;
pt_camera.point.y = Y;
pt_camera.point.z = Z;

pt_base = tf_buffer_.transform(pt_camera, "base_link", ros::Duration(1.0));
```

### Message Synchronization

Uses `message_filters::TimeSynchronizer` to ensure RGB, depth, and camera_info messages correspond to the same timestamp:

```cpp
typedef message_filters::TimeSynchronizer<
    sensor_msgs::Image,        // RGB
    sensor_msgs::Image,        // Depth
    sensor_msgs::CameraInfo    // Camera parameters
> SyncPolicy;
```

This ensures accurate 3D projection by matching color and depth data from the same frame.

### Object-Oriented Design

**EdgeDetector Class Structure:**

```cpp
class EdgeDetector {
public:
    // Primary interface
    cv::Mat detectEdges(const cv::Mat& input, Algorithm algorithm);
    cv::Mat visualizeEdges(const cv::Mat& input, const cv::Mat& edges);
    std::vector<cv::Point> getEdgePixels(const cv::Mat& edges);

    // Configuration management
    void setConfig(const EdgeDetectorConfig& config);
    const EdgeDetectorConfig& getConfig() const;

private:
    // Modular algorithm implementations
    cv::Mat preprocess(const cv::Mat& input);
    cv::Mat applyCanny(const cv::Mat& gray);
    cv::Mat applySobel(const cv::Mat& gray);
    cv::Mat applyLaplacian(const cv::Mat& gray);
    cv::Mat applyROIBased(const cv::Mat& input);

    EdgeDetectorConfig config_;
};
```

**Design Principles:**

- Encapsulation: Private implementation details
- Single Responsibility: Each method has one clear purpose
- Strategy Pattern: Runtime algorithm selection
- Configuration via data structures (not hardcoded values)
- Comprehensive error handling with exceptions

---

## Algorithm Description

### ROI-Based Detection with ArUco Markers

**Rationale**: Checkerboard patterns in robotics applications typically include ArUco markers for pose estimation. This algorithm leverages these markers to:

1. Define region of interest containing the checkerboard
2. Exclude marker regions from edge detection results

**Algorithm Steps:**

1. **Marker Detection**: Detect ArUco markers using OpenCV's aruco module (DICT_4X4_50 dictionary)
2. **ROI Computation**:
   - Extract all marker corners (4 corners per marker)
   - Compute convex hull of all corners
   - Expand hull by margin (default: 20 pixels)
3. **Mask Creation**:
   - Create ROI mask (region inside expanded hull)
   - Create marker exclusion mask (exclude marker bounding boxes)
   - Combine masks: `final_mask = roi_mask & ~marker_mask`
4. **Edge Detection**: Apply Canny edge detector within masked region
5. **Post-Processing**: Remove any remaining edges within marker bounding boxes
6. **Output**: Clean edge image containing only checkerboard edges

**Advantages:**

- Focuses processing on relevant image region
- Automatically excludes marker edges from results
- Robust to background clutter
- Adapts to different checkerboard sizes and orientations

---

## Package Structure

```
edge_detection/
├── CMakeLists.txt                    # Build configuration
├── package.xml                       # ROS package manifest
├── README.md                         # This documentation
│
├── config/
│   └── detector_params.yaml          # Configurable parameters
│
├── data                  # Test images
│
├── include/edge_detection/
│   └── EdgeDetector.hpp              # EdgeDetector class interface
│
├── src/
│   ├── EdgeDetector.cpp              # Core edge detection implementation
│   ├── edge_detector_basic.cpp       # Level 1: Standalone application
│   ├── edge_detection_server.cpp     # Level 2: ROS service server
│   ├── edge_detection_client.cpp     # Level 2: ROS service client
│   ├── depth_to_pointcloud.cpp       # Level 3: 2D to 3D conversion
│   └── edge_visualization.cpp        # Level 3: RViz visualization
│
├── scripts/
│   ├── gripper_joint_publisher.py    # Gripper joint state publisher
│   └── static_joint_publisher.py     # Arm joint state publisher
│
├── msg/
│   ├── EdgeDetectionResult.msg       # Custom message types
│   └── EdgePoint3D.msg
│
├── srv/
│   └── DetectEdges.srv               # Service definition
│
├── launch/
│   ├── vision_ros.launch             # Level 2 system launch
│   └── robot_ros_complete.launch     # Level 3 complete system
│
└── rviz/
    └── robot_visualization.rviz      # RViz configuration
```

---

## Summary

This package provides a complete, professional implementation of edge detection for robotic vision applications with the following features:

- Modular, object-oriented C++ implementation
- Multiple configurable edge detection algorithms
- Robust to noise, rotation, and varying image sizes
- ROS service architecture with .srv definition
- Image topic subscription and processing
- 3D coordinate conversion using camera intrinsics
- RViz marker visualization
- Robot URDF integration
- Complete documentation and usage instructions

This project demonstrates advanced computer vision techniques and ROS integration for robotics applications.

---

**Package Version**: 1.0.0
**ROS Distribution**: Noetic
**Last Updated**: December 2024
