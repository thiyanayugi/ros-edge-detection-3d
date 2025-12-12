# ROS Edge Detection with 3D Visualization

A comprehensive ROS package for real-time edge detection on checkerboard patterns with 3D point cloud visualization and robotic arm integration. This project demonstrates advanced computer vision techniques, ROS service architecture, and 3D coordinate transformations for robotics applications.

![ROS](https://img.shields.io/badge/ROS-Noetic-blue)
![C++](https://img.shields.io/badge/C++-14-green)
![Python](https://img.shields.io/badge/Python-3.8-yellow)
![OpenCV](https://img.shields.io/badge/OpenCV-4.x-red)
![License](https://img.shields.io/badge/License-MIT-brightgreen)

## 🎯 Project Overview

This project implements a complete edge detection pipeline for robotic vision applications, featuring:

- **Multi-Algorithm Edge Detection**: Canny, Sobel, Laplacian, and ArUco marker-based ROI detection
- **ROS Service Architecture**: Scalable service-based design for edge detection
- **3D Point Cloud Generation**: Convert 2D edge pixels to 3D coordinates using depth data
- **Real-time Visualization**: RViz markers synchronized with robotic arm model
- **Modular Design**: Object-oriented C++ implementation with clean interfaces

## 🎬 Demo

https://github.com/user-attachments/assets/Robot_ROS_Rviz.mp4

> **Live demonstration** of the complete system showing real-time edge detection, 3D point cloud generation, and RViz visualization with the MIRA robotic arm. The video showcases the synchronized processing of RGB and depth data, ArUco marker-based ROI detection, and 3D edge point visualization.

**What you see in the demo:**

- 🤖 MIRA robotic arm with Robotiq 2F-140 gripper in RViz
- 📹 Real-time camera feed with detected edges overlay
- 🎯 ArUco marker detection and ROI extraction
- 📊 3D edge points visualized as colored markers in robot's coordinate frame
- 🔄 Synchronized bag file playback with TF transformations

## ✨ Key Features

### 🔍 Advanced Edge Detection

- Multiple configurable algorithms (Canny, Sobel, Laplacian, Hough Transform)
- ArUco marker-based ROI detection for focused processing
- Robust to noise, rotation, and varying image sizes
- Automatic marker exclusion from edge results

### 🤖 ROS Integration

- Custom ROS service definitions for edge detection
- Message synchronization for RGB, depth, and camera info
- TF2-based coordinate frame transformations
- Point cloud publishing with RGB color information

### 📊 3D Visualization

- Real-time RViz marker visualization
- Integration with robotic arm URDF model
- Automatic bag file playback support
- Configurable visualization parameters

## 🚀 Quick Start

### Prerequisites

```bash
# Ubuntu 20.04 LTS with ROS Noetic
sudo apt update
sudo apt install -y \
    ros-noetic-desktop-full \
    libopencv-dev \
    libpcl-dev \
    libboost-filesystem-dev \
    ros-noetic-cv-bridge \
    ros-noetic-image-transport \
    ros-noetic-pcl-ros \
    ros-noetic-message-filters \
    ros-noetic-tf2-ros
```

### Installation

```bash
# Create catkin workspace
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src

# Clone this repository
git clone https://github.com/yourusername/ros-edge-detection-3d.git

# Build the workspace
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### Launch Complete System

```bash
# Launch the full 3D visualization system
roslaunch edge_detection robot_ros_complete.launch
```

This single command starts:

- Edge detection service server
- 2D to 3D conversion node
- RViz visualization with robot model
- Automatic bag file playback

## 📖 Usage Examples

### Standalone Edge Detection

```bash
# Process individual images
rosrun edge_detection edge_detector_basic data/Image_1.png canny
rosrun edge_detection edge_detector_basic data/Image_2.png sobel
```

### ROS Service Mode

```bash
# Terminal 1: Start the service
roslaunch edge_detection vision_ros.launch

# Terminal 2: Play your bag file
rosbag play --clock -l /path/to/your/bagfile.bag
```

### Custom Configuration

```bash
# Specify custom bag file
roslaunch edge_detection robot_ros_complete.launch \
    bag_file:=/path/to/custom.bag

# Disable auto-playback
roslaunch edge_detection robot_ros_complete.launch play_bag:=false

# Change target frame
roslaunch edge_detection robot_ros_complete.launch target_frame:=camera_link
```

## 🏗️ Architecture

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

## 📁 Project Structure

```
ros-edge-detection-3d/
├── src/
│   ├── edge_detection/              # Main ROS package
│   │   ├── include/                 # C++ headers
│   │   │   └── edge_detection/
│   │   │       └── EdgeDetector.hpp
│   │   ├── src/                     # Source files
│   │   │   ├── EdgeDetector.cpp
│   │   │   ├── edge_detector_basic.cpp
│   │   │   ├── edge_detection_server.cpp
│   │   │   ├── edge_detection_client.cpp
│   │   │   ├── depth_to_pointcloud.cpp
│   │   │   └── edge_visualization.cpp
│   │   ├── scripts/                 # Python utilities
│   │   ├── launch/                  # Launch files
│   │   ├── config/                  # Configuration files
│   │   ├── msg/                     # Custom messages
│   │   ├── srv/                     # Service definitions
│   │   ├── rviz/                    # RViz configs
│   │   └── data/                    # Test images
│   └── robot/                       # Robot URDF models
└── Documentation.md                 # Detailed technical docs
```

## 🔧 Technical Details

### Edge Detection Algorithms

#### 1. **Canny Edge Detection** (Primary)

- Gaussian blur for noise reduction
- Gradient computation using Sobel operators
- Non-maximum suppression
- Hysteresis thresholding

#### 2. **ArUco Marker-based ROI Detection**

- Detects ArUco markers (DICT_4X4_50)
- Computes convex hull of marker corners
- Creates focused ROI mask
- Excludes marker regions from results

#### 3. **Sobel & Laplacian**

- Gradient-based edge detection
- Second-derivative edge detection
- Configurable kernel sizes

### 3D Projection Mathematics

Using pinhole camera model:

```
Given:
- Pixel coordinates: (u, v)
- Depth value: Z (meters)
- Camera intrinsics: fx, fy, cx, cy

3D coordinates:
X = (u - cx) × Z / fx
Y = (v - cy) × Z / fy
Z = depth_value
```

### ROS Topics

| Topic                           | Type                           | Description            |
| ------------------------------- | ------------------------------ | ---------------------- |
| `/detect_edges`                 | Service                        | Edge detection service |
| `/edge_detection/edges`         | sensor_msgs/Image              | Binary edge image      |
| `/edge_detection/visualization` | sensor_msgs/Image              | Edge overlay           |
| `/edge_detection/edge_points`   | sensor_msgs/PointCloud2        | 3D point cloud         |
| `/edge_points_marker`           | visualization_msgs/MarkerArray | RViz markers           |

## 🎨 Visualization

The system provides rich visualization in RViz:

- **Robot Model**: MIRA robotic arm with Robotiq 2F-140 gripper
- **3D Edge Points**: Colored markers from camera RGB data
- **TF Frames**: Complete coordinate frame tree
- **Real-time Updates**: Synchronized with bag file playback

## 🧪 Testing

```bash
# Test with provided sample images
rosrun edge_detection edge_detector_basic data/Image_1.png canny
rosrun edge_detection edge_detector_basic data/Image_2.png canny
rosrun edge_detection edge_detector_basic data/Image_3.png canny
```

## 📚 Documentation

For detailed technical documentation, algorithm descriptions, and implementation details, see [Documentation.md](src/Documentation.md).

## 🛠️ Development

### Building from Source

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### Code Style

- C++14 standard
- Object-oriented design principles
- Comprehensive error handling
- Detailed inline documentation

## 🤝 Contributing

Contributions are welcome! Please feel free to submit issues or pull requests.

## 📄 License

This project is licensed under the MIT License - see the LICENSE file for details.

## 👤 Author

**Thiyanayugi Mariraj**

- GitHub: [@thiyanayugi](https://github.com/thiyanayugi)
- LinkedIn: [Thiyanayugi Mariraj](https://linkedin.com/in/thiyanayugi)

## 🙏 Acknowledgments

- ROS community for excellent documentation and tools
- OpenCV contributors for robust computer vision libraries
- PCL team for point cloud processing capabilities

## 📊 Project Stats

- **Language**: C++ (85%), Python (10%), CMake (5%)
- **ROS Version**: Noetic
- **Dependencies**: OpenCV 4.x, PCL 1.10+, Boost
- **Lines of Code**: ~2000+

---

⭐ If you find this project useful, please consider giving it a star!
