/**
 * @file edge_visualization.cpp
 * @brief Visualize 3D edge points as RViz markers (Implementation Level 3: Robot_ROS)
 *
 * This node provides RViz visualization for 3D edge point clouds. It subscribes to
 * the point cloud published by depth_to_pointcloud, optionally transforms it to a
 * target frame, and publishes visualization markers for display in RViz.
 *
 * Features:
 * - Transforms point clouds between coordinate frames using TF2
 * - Creates colored point markers for RViz visualization
 * - Configurable marker size, lifetime, and color
 * - Filters invalid points (NaN, Inf)
 * - Performance-optimized with throttled logging
 *
 * ROS Topics:
 * - Subscribed:
 *   - /edge_detection/depth_to_pointcloud/edge_points (sensor_msgs/PointCloud2)
 * - Published:
 *   - ~edge_markers (visualization_msgs/MarkerArray): Visualization markers
 *
 * ROS Parameters:
 * - ~target_frame (string): Target coordinate frame (default: "base_link")
 * - ~marker_scale (double): Size of marker points in meters (default: 0.005)
 * - ~marker_lifetime (double): Marker lifetime in seconds (default: 0.2)
 * - ~use_color (bool): Use RGB colors from point cloud (default: true)
 */

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_eigen/tf2_eigen.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/transforms.h>
#include <cmath>

/**
 * @brief Node class for visualizing 3D edge points in RViz
 *
 * This class manages the visualization pipeline: receiving point clouds,
 * transforming them to the target frame, and publishing RViz markers.
 */
class EdgeVisualization {
public:
    /**
     * @brief Constructor - initializes node, loads parameters, sets up publishers/subscribers
     */
    EdgeVisualization() : nh_("~"), tf_listener_(tf_buffer_), frame_count_(0) {
        // ========== Load ROS Parameters ==========
        nh_.param<std::string>("target_frame", target_frame_, "base_link");
        nh_.param<double>("marker_scale", marker_scale_, 0.005);      // 5mm point size
        nh_.param<double>("marker_lifetime", marker_lifetime_, 0.2);  // 200ms lifetime
        nh_.param<bool>("use_color", use_color_, true);               // Use RGB colors

        // ========== Setup Publishers ==========
        marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("edge_markers", 1);

        // ========== Setup Subscribers ==========
        cloud_sub_ = nh_.subscribe("/edge_detection/depth_to_pointcloud/edge_points", 1,
                                  &EdgeVisualization::cloudCallback, this);

        ROS_INFO("EdgeVisualization node initialized");
        ROS_INFO("  Subscribed to: /edge_detection/depth_to_pointcloud/edge_points");
        ROS_INFO("  Publishing: ~edge_markers");
        ROS_INFO("  Target frame: %s", target_frame_.c_str());
        ROS_INFO("  Marker scale: %.4f m", marker_scale_);
        ROS_INFO("  Marker lifetime: %.2f s", marker_lifetime_);
        ROS_INFO("  Use color: %s", use_color_ ? "true" : "false");
    }

    /**
     * @brief Callback for incoming point cloud messages
     *
     * Processes incoming point clouds by:
     * 1. Converting from ROS message to PCL format
     * 2. Transforming to target frame (if needed)
     * 3. Filtering invalid points
     * 4. Creating and publishing RViz markers
     *
     * @param cloud_msg Incoming point cloud message
     */
    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg) {
        frame_count_++;

        try {
            // ========== Convert ROS Message to PCL ==========
            pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_in(new pcl::PointCloud<pcl::PointXYZRGB>);
            pcl::fromROSMsg(*cloud_msg, *cloud_in);

            if (cloud_in->points.empty()) {
                ROS_WARN_THROTTLE(5.0, "Received empty point cloud");
                return;
            }

            // ========== Transform Point Cloud to Target Frame ==========
            pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);

            if (cloud_msg->header.frame_id == target_frame_) {
                // No transformation needed - source and target frames are the same
                cloud = cloud_in;
            } else {
                // Transform required
                try {
                    // Check if transform is available
                    if (!tf_buffer_.canTransform(target_frame_, cloud_msg->header.frame_id,
                                                 cloud_msg->header.stamp, ros::Duration(0.1))) {
                        ROS_WARN_THROTTLE(5.0, "Transform not available from %s to %s",
                                         cloud_msg->header.frame_id.c_str(), target_frame_.c_str());
                        return;
                    }

                    // Lookup transform
                    geometry_msgs::TransformStamped transform_stamped = tf_buffer_.lookupTransform(
                        target_frame_, cloud_msg->header.frame_id,
                        cloud_msg->header.stamp, ros::Duration(0.1));

                    // Convert to Eigen format for PCL
                    Eigen::Affine3d transform_eigen = tf2::transformToEigen(transform_stamped);

                    // Apply transformation
                    pcl::transformPointCloud(*cloud_in, *cloud, transform_eigen);
                    cloud->header.frame_id = target_frame_;

                } catch (const tf2::TransformException& ex) {
                    ROS_WARN_THROTTLE(5.0, "Transform lookup failed: %s", ex.what());
                    return;
                }
            }

            // ========== Create RViz Marker ==========
            visualization_msgs::Marker marker;
            marker.header.frame_id = target_frame_;
            marker.header.stamp = cloud_msg->header.stamp;
            marker.ns = "edge_points";
            marker.id = 0;
            marker.type = visualization_msgs::Marker::POINTS;
            marker.action = visualization_msgs::Marker::ADD;
            marker.pose.orientation.w = 1.0;  // Identity orientation

            // Set marker scale (size of points)
            marker.scale.x = marker_scale_;
            marker.scale.y = marker_scale_;

            // Set marker lifetime (how long to display before fading)
            marker.lifetime = ros::Duration(marker_lifetime_);

            // ========== Add Points and Colors to Marker ==========
            // Pre-allocate for performance
            marker.points.reserve(cloud->points.size());
            marker.colors.reserve(cloud->points.size());

            int invalid_count = 0;
            for (const auto& point : cloud->points) {
                // Filter out invalid points (NaN, Inf)
                if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
                    invalid_count++;
                    continue;
                }

                // Add point position
                geometry_msgs::Point p;
                p.x = point.x;
                p.y = point.y;
                p.z = point.z;
                marker.points.push_back(p);

                // Add point color
                std_msgs::ColorRGBA color;
                if (use_color_) {
                    // Use RGB color from point cloud (normalized to [0, 1])
                    color.r = static_cast<float>(point.r) / 255.0f;
                    color.g = static_cast<float>(point.g) / 255.0f;
                    color.b = static_cast<float>(point.b) / 255.0f;
                } else {
                    // Use uniform green color
                    color.r = 0.0f;
                    color.g = 1.0f;
                    color.b = 0.0f;
                }
                color.a = 1.0f;  // Fully opaque
                marker.colors.push_back(color);
            }

            // Check if we have any valid points
            if (marker.points.empty()) {
                ROS_WARN_THROTTLE(5.0, "No valid points to visualize after filtering (all NaN/Inf)");
                return;
            }

            // ========== Publish Marker Array ==========
            visualization_msgs::MarkerArray marker_array;
            marker_array.markers.push_back(marker);
            marker_pub_.publish(marker_array);

            // ========== Logging ==========
            // Log periodically (every ~1 second at 15Hz)
            if (frame_count_ % 15 == 0) {
                ROS_INFO("Published %zu edge markers in frame %s (filtered %d invalid points)",
                         marker.points.size(), target_frame_.c_str(), invalid_count);
            }

        } catch (const std::exception& e) {
            ROS_ERROR("Exception in cloudCallback: %s", e.what());
        }
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber cloud_sub_;
    ros::Publisher marker_pub_;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    std::string target_frame_;
    double marker_scale_;
    double marker_lifetime_;
    bool use_color_;

    int frame_count_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "edge_visualization");

    try {
        EdgeVisualization node;
        ROS_INFO("EdgeVisualization node ready");
        ros::spin();
    } catch (const std::exception& e) {
        ROS_FATAL("Fatal error: %s", e.what());
        return 1;
    }

    return 0;
}

