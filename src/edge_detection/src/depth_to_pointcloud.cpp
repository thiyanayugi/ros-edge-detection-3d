/**
 * @file depth_to_pointcloud.cpp
 * @brief Convert 2D edge pixels to 3D point cloud (Implementation Level 3: Robot_ROS)
 *
 * This node is the core of the 3D edge detection pipeline. It performs the following:
 * 1. Subscribes to synchronized RGB, depth, and camera info topics
 * 2. Detects edges in RGB images using the EdgeDetector class
 * 3. Converts 2D edge pixels to 3D coordinates using the pinhole camera model
 * 4. Publishes 3D edge points as PointCloud2 for visualization
 *
 * Coordinate Transformation:
 * The node uses the standard pinhole camera model to project 2D pixels to 3D:
 *   X = (u - cx) * Z / fx
 *   Y = (v - cy) * Z / fy
 *   Z = depth_value
 * where (u, v) are pixel coordinates, (cx, cy) is the principal point,
 * (fx, fy) are focal lengths, and Z is the depth value.
 *
 * ROS Topics:
 * - Subscribed:
 *   - /camera/color/image_raw (sensor_msgs/Image): RGB image
 *   - /camera/depth/image_rect_raw (sensor_msgs/Image): Depth image
 *   - /camera/color/camera_info (sensor_msgs/CameraInfo): Camera intrinsics
 * - Published:
 *   - ~edge_points (sensor_msgs/PointCloud2): 3D edge point cloud
 *   - ~edges (sensor_msgs/Image): Binary edge image
 *   - ~visualization (sensor_msgs/Image): Edge visualization
 *
 * Performance Considerations:
 * - Uses message_filters for time synchronization of RGB/depth/info
 * - Pre-allocates point cloud capacity to reduce reallocations
 * - Uses zero-copy cv_bridge when possible (toCvShare vs toCvCopy)
 * - Filters invalid depth values (NaN, zero, out of range)
 */

#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include "edge_detection/EdgeDetector.hpp"
#include <opencv2/opencv.hpp>
#include <memory>
#include <cmath>

/**
 * @brief Node class for converting depth images to 3D edge point clouds
 *
 * This class manages the ROS node lifecycle, message synchronization, edge detection,
 * and 3D coordinate transformation. It uses the EdgeDetector class for 2D edge detection
 * and implements the pinhole camera model for 3D projection.
 */
class DepthToPointCloud {
public:
    /**
     * @brief Constructor - initializes node, loads parameters, sets up publishers/subscribers
     *
     * Configures the EdgeDetector, creates synchronized subscribers for RGB/depth/camera_info,
     * and advertises output topics for point cloud and images.
     */
    DepthToPointCloud() : nh_("~"), it_(nh_), frame_count_(0) {
        // ========== Load ROS Parameters ==========
        nh_.param<double>("canny_low", canny_low_, 50.0);
        nh_.param<double>("canny_high", canny_high_, 150.0);
        nh_.param<int>("blur_kernel_size", blur_kernel_size_, 5);
        nh_.param<double>("gaussian_sigma", gaussian_sigma_, 1.4);
        nh_.param<int>("queue_size", queue_size_, 5);
        nh_.param<double>("min_depth", min_depth_, 0.1);   // Minimum valid depth (meters)
        nh_.param<double>("max_depth", max_depth_, 10.0);  // Maximum valid depth (meters)

        // Load algorithm parameter
        std::string algorithm_str;
        nh_.param<std::string>("algorithm", algorithm_str, "roi_based");

        // ========== Parse Algorithm String ==========
        try {
            algorithm_ = EdgeDetection::EdgeDetector::stringToAlgorithm(algorithm_str);
            ROS_INFO("Using edge detection algorithm: %s", algorithm_str.c_str());
        } catch (const std::exception& e) {
            ROS_WARN("Invalid algorithm '%s', defaulting to ROI_BASED. Error: %s",
                     algorithm_str.c_str(), e.what());
            algorithm_ = EdgeDetection::Algorithm::ROI_BASED;
        }

        // Configure EdgeDetector
        EdgeDetection::EdgeDetectorConfig config;
        config.canny_low_threshold = canny_low_;
        config.canny_high_threshold = canny_high_;
        config.blur_kernel_size = blur_kernel_size_;
        config.gaussian_sigma = gaussian_sigma_;
        config.edge_color = cv::Scalar(0, 255, 0);
        config.edge_thickness = 2;

        // ArUco configuration
        config.aruco_dict_type = 6;  // DICT_5X5_250
        config.aruco_inner_color = cv::Scalar(0, 0, 255);  // Red for inner grid
        config.aruco_outer_color = cv::Scalar(0, 255, 0);  // Green for outer hull
        config.aruco_inner_thickness = 1;
        config.aruco_outer_thickness = 2;

        // ROI-based configuration
        config.roi_expansion = 50;  // Expand ROI by 50 pixels
        config.roi_algorithm = EdgeDetection::Algorithm::CANNY;  // Use Canny within ROI
        config.roi_exclusion_margin = 3;  // Expand exclusion by 3 pixels for safety margin

        detector_ = std::make_unique<EdgeDetection::EdgeDetector>(std::move(config));

        // Publishers (all in node namespace: edge_detection/depth_to_pointcloud/*)
        cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("edge_points", 1);
        edges_pub_ = it_.advertise("edges", 1);
        viz_pub_ = it_.advertise("visualization", 1);

        // Subscribers with message_filters for synchronization
        rgb_sub_.subscribe(nh_, "/camera/color/image_raw", queue_size_);
        depth_sub_.subscribe(nh_, "/camera/depth/image_rect_raw", queue_size_);
        info_sub_.subscribe(nh_, "/camera/color/camera_info", queue_size_);

        // Synchronizer with ApproximateTime policy
        sync_ = std::make_shared<Synchronizer>(SyncPolicy(queue_size_), 
                                               rgb_sub_, depth_sub_, info_sub_);
        sync_->registerCallback(boost::bind(&DepthToPointCloud::callback, this, _1, _2, _3));

        ROS_INFO("DepthToPointCloud node initialized");
        ROS_INFO("  Subscribed to:");
        ROS_INFO("    - /camera/color/image_raw");
        ROS_INFO("    - /camera/depth/image_rect_raw");
        ROS_INFO("    - /camera/color/camera_info");
        ROS_INFO("  Publishing:");
        ROS_INFO("    - ~edge_points (PointCloud2)");
        ROS_INFO("    - ~edges (Image)");
        ROS_INFO("    - ~visualization (Image)");
        ROS_INFO("  Parameters:");
        ROS_INFO("    - Canny thresholds: [%.1f, %.1f]", canny_low_, canny_high_);
        ROS_INFO("    - Depth range: [%.2f, %.2f] m", min_depth_, max_depth_);
        ROS_INFO("    - Queue size: %d", queue_size_);
    }

    void callback(const sensor_msgs::ImageConstPtr& rgb_msg,
                 const sensor_msgs::ImageConstPtr& depth_msg,
                 const sensor_msgs::CameraInfoConstPtr& info_msg) {
        
        frame_count_++;
        auto start_time = ros::Time::now();

        // Debug output for first frame
        if (frame_count_ == 1) {
            ROS_INFO("First frame received:");
            ROS_INFO("  RGB: %dx%d, encoding: %s, frame_id: %s",
                     rgb_msg->width, rgb_msg->height, 
                     rgb_msg->encoding.c_str(), rgb_msg->header.frame_id.c_str());
            ROS_INFO("  Depth: %dx%d, encoding: %s, frame_id: %s",
                     depth_msg->width, depth_msg->height,
                     depth_msg->encoding.c_str(), depth_msg->header.frame_id.c_str());
        }

        try {
            // Convert images using zero-copy when possible
            cv_bridge::CvImageConstPtr rgb_ptr = cv_bridge::toCvShare(rgb_msg, 
                                                                      sensor_msgs::image_encodings::BGR8);
            cv_bridge::CvImageConstPtr depth_ptr = cv_bridge::toCvShare(depth_msg);

            cv::Mat rgb_image = rgb_ptr->image;
            cv::Mat depth_image = depth_ptr->image;

            // ========== Extract Camera Intrinsics ==========
            // Camera intrinsic matrix K is stored in row-major order:
            // K = [fx  0  cx]
            //     [ 0 fy cy]
            //     [ 0  0  1]
            // Stored as: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
            const double fx = info_msg->K[0];  // Focal length in X (pixels)
            const double fy = info_msg->K[4];  // Focal length in Y (pixels)
            const double cx = info_msg->K[2];  // Principal point X (pixels)
            const double cy = info_msg->K[5];  // Principal point Y (pixels)

            if (frame_count_ == 1) {
                ROS_INFO("  Camera intrinsics: fx=%.2f, fy=%.2f, cx=%.2f, cy=%.2f",
                         fx, fy, cx, cy);
            }

            // ========== Detect Edges in RGB Image ==========
            cv::Mat edges = detector_->detectEdges(rgb_image, algorithm_);
            cv::Mat visualization = detector_->detectAndDraw(rgb_image, algorithm_);

            // ========== Create Point Cloud ==========
            pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);

            // Set frame_id to match robot URDF TF tree
            // Note: The bag file uses camera_color_optical_frame, but we use
            // base_camera_1_color_optical_frame to match the robot's TF structure
            cloud->header.frame_id = "base_camera_1_color_optical_frame";

            // is_dense = false means the cloud may contain NaN/Inf values
            cloud->is_dense = false;

            // Pre-allocate capacity to reduce reallocations (performance optimization)
            cloud->points.reserve(10000);

            // ========== Convert Edge Pixels to 3D Coordinates ==========
            int valid_points = 0;
            int invalid_depth_count = 0;

            // Iterate through all pixels in the edge image
            for (int v = 0; v < edges.rows; ++v) {
                for (int u = 0; u < edges.cols; ++u) {
                    // Check if this pixel is an edge (non-zero in binary edge image)
                    if (edges.at<uchar>(v, u) > 0) {
                        // ========== Get Depth Value ==========
                        float depth_value = 0.0f;

                        // Handle different depth image encodings
                        if (depth_image.type() == CV_16UC1) {
                            // 16-bit unsigned int, typically in millimeters (RealSense format)
                            uint16_t depth_mm = depth_image.at<uint16_t>(v, u);
                            depth_value = static_cast<float>(depth_mm) / 1000.0f;  // Convert mm to meters
                        } else if (depth_image.type() == CV_32FC1) {
                            // 32-bit float, typically already in meters
                            depth_value = depth_image.at<float>(v, u);
                        } else {
                            // Unsupported depth format
                            if (frame_count_ == 1) {
                                ROS_WARN("Unsupported depth image type: %d (expected CV_16UC1 or CV_32FC1)",
                                         depth_image.type());
                            }
                            continue;
                        }

                        // ========== Validate Depth Value ==========
                        // Skip invalid depths: zero, NaN, or out of configured range
                        if (depth_value <= 0.0f || std::isnan(depth_value) ||
                            depth_value < static_cast<float>(min_depth_) ||
                            depth_value > static_cast<float>(max_depth_)) {
                            invalid_depth_count++;
                            continue;
                        }

                        // ========== Apply Pinhole Camera Model ==========
                        // Transform 2D pixel coordinates (u, v) to 3D coordinates (X, Y, Z)
                        // using the pinhole camera model:
                        //   X = (u - cx) * Z / fx
                        //   Y = (v - cy) * Z / fy
                        //   Z = depth_value
                        // where (cx, cy) is the principal point and (fx, fy) are focal lengths
                        pcl::PointXYZRGB point;
                        point.z = depth_value;                                    // Depth (forward)
                        point.x = (static_cast<float>(u) - static_cast<float>(cx)) * depth_value / static_cast<float>(fx);  // Horizontal
                        point.y = (static_cast<float>(v) - static_cast<float>(cy)) * depth_value / static_cast<float>(fy);  // Vertical

                        // ========== Add RGB Color Information ==========
                        // Copy color from the original RGB image at the same pixel location
                        const cv::Vec3b& color = rgb_image.at<cv::Vec3b>(v, u);
                        point.b = color[0];  // Blue channel
                        point.g = color[1];  // Green channel
                        point.r = color[2];  // Red channel

                        // Add point to cloud
                        cloud->points.push_back(point);
                        valid_points++;
                    }
                }
            }

            cloud->width = cloud->points.size();
            cloud->height = 1;

            // Convert to ROS message and publish
            sensor_msgs::PointCloud2 cloud_msg;
            pcl::toROSMsg(*cloud, cloud_msg);
            cloud_msg.header = rgb_msg->header;
            cloud_pub_.publish(cloud_msg);

            // Publish edge and visualization images
            cv_bridge::CvImage edges_msg;
            edges_msg.header = rgb_msg->header;
            edges_msg.encoding = sensor_msgs::image_encodings::MONO8;
            edges_msg.image = edges;
            edges_pub_.publish(edges_msg.toImageMsg());

            cv_bridge::CvImage viz_msg;
            viz_msg.header = rgb_msg->header;
            viz_msg.encoding = sensor_msgs::image_encodings::BGR8;
            viz_msg.image = visualization;
            viz_pub_.publish(viz_msg.toImageMsg());

            // Performance logging
            auto end_time = ros::Time::now();
            double elapsed_ms = (end_time - start_time).toSec() * 1000.0;

            if (frame_count_ % 15 == 0) {  // Log every ~1 second at 15Hz
                ROS_INFO("Frame %d: %d edge points, %d invalid depths, %.2f ms",
                         frame_count_, valid_points, invalid_depth_count, elapsed_ms);
            }

        } catch (const cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge exception: %s", e.what());
        } catch (const std::exception& e) {
            ROS_ERROR("Exception in callback: %s", e.what());
        }
    }

private:
    ros::NodeHandle nh_;
    image_transport::ImageTransport it_;

    // Message filters for synchronization
    typedef message_filters::sync_policies::ApproximateTime<
        sensor_msgs::Image, sensor_msgs::Image, sensor_msgs::CameraInfo> SyncPolicy;
    typedef message_filters::Synchronizer<SyncPolicy> Synchronizer;

    message_filters::Subscriber<sensor_msgs::Image> rgb_sub_;
    message_filters::Subscriber<sensor_msgs::Image> depth_sub_;
    message_filters::Subscriber<sensor_msgs::CameraInfo> info_sub_;
    std::shared_ptr<Synchronizer> sync_;

    // Publishers
    ros::Publisher cloud_pub_;
    image_transport::Publisher edges_pub_;
    image_transport::Publisher viz_pub_;

    // EdgeDetector
    std::unique_ptr<EdgeDetection::EdgeDetector> detector_;
    EdgeDetection::Algorithm algorithm_;

    // Parameters
    double canny_low_;
    double canny_high_;
    int blur_kernel_size_;
    double gaussian_sigma_;
    int queue_size_;
    double min_depth_;
    double max_depth_;

    // Statistics
    int frame_count_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "depth_to_pointcloud");

    try {
        DepthToPointCloud node;
        
        // Use multi-threaded spinner for parallel callbacks
        ros::MultiThreadedSpinner spinner(2);
        ROS_INFO("DepthToPointCloud node ready");
        spinner.spin();
        
    } catch (const std::exception& e) {
        ROS_FATAL("Fatal error: %s", e.what());
        return 1;
    }

    return 0;
}

