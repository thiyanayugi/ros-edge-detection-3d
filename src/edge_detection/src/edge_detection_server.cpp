/**
 * @file edge_detection_server.cpp
 * @brief ROS service server for edge detection (Implementation Level 2: Vision_ROS)
 *
 * This node provides a ROS service interface for edge detection, allowing clients
 * to request edge detection on images with configurable parameters. It bridges
 * the EdgeDetector class with ROS messaging infrastructure.
 *
 * Service Interface:
 * - Service Name: /detect_edges
 * - Service Type: edge_detection/DetectEdges
 * - Request: input_image, algorithm, canny_low, canny_high
 * - Response: edges_image, visualization_image, edge_pixels, success, message
 *
 * ROS Parameters:
 * - ~canny_low (double): Default lower Canny threshold (default: 50.0)
 * - ~canny_high (double): Default upper Canny threshold (default: 150.0)
 * - ~blur_kernel_size (int): Gaussian blur kernel size (default: 5)
 * - ~gaussian_sigma (double): Gaussian blur sigma (default: 1.4)
 */

#include <ros/ros.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <geometry_msgs/Point.h>
#include "edge_detection/DetectEdges.h"
#include "edge_detection/EdgeDetector.hpp"

/**
 * @brief ROS service server for edge detection
 *
 * This class encapsulates the ROS service server logic, handling service requests
 * and managing the EdgeDetector instance. It provides parameter-based configuration
 * and comprehensive error handling.
 */
class EdgeDetectionServer {
public:
    /**
     * @brief Constructor - initializes ROS node and advertises service
     *
     * Loads parameters from the ROS parameter server and advertises the
     * /detect_edges service. The service is ready to accept requests immediately
     * after construction.
     */
    EdgeDetectionServer() : nh_("~") {
        // ========== Load ROS Parameters ==========
        nh_.param<double>("canny_low", default_canny_low_, 50.0);
        nh_.param<double>("canny_high", default_canny_high_, 150.0);
        nh_.param<int>("blur_kernel_size", blur_kernel_size_, 5);
        nh_.param<double>("gaussian_sigma", gaussian_sigma_, 1.4);

        // ========== Advertise Service ==========
        // Service is advertised on global namespace for easy access
        service_ = nh_.advertiseService("/detect_edges",
                                       &EdgeDetectionServer::detectEdgesCallback,
                                       this);

        ROS_INFO("Edge Detection Server initialized");
        ROS_INFO("  Service: /detect_edges");
        ROS_INFO("  Default Canny thresholds: [%.1f, %.1f]",
                 default_canny_low_, default_canny_high_);
        ROS_INFO("  Blur kernel size: %d", blur_kernel_size_);
        ROS_INFO("  Gaussian sigma: %.2f", gaussian_sigma_);
    }

    /**
     * @brief Service callback for edge detection requests
     *
     * This method is called whenever a client sends a request to the /detect_edges service.
     * It performs the following steps:
     * 1. Converts ROS image message to OpenCV format
     * 2. Configures EdgeDetector with request parameters
     * 3. Performs edge detection
     * 4. Extracts edge pixel coordinates
     * 5. Converts results back to ROS messages
     * 6. Returns response to client
     *
     * @param req Service request containing input image and parameters
     * @param res Service response containing edge results
     *
     * @return true (always, to indicate service call was handled)
     *
     * @note Even on error, this returns true with res.success = false
     *       This is ROS convention - returning false would indicate service failure
     */
    bool detectEdgesCallback(edge_detection::DetectEdges::Request& req,
                            edge_detection::DetectEdges::Response& res) {
        ROS_INFO("Received edge detection request");
        ROS_INFO("  Algorithm: %s", req.algorithm.empty() ? "default (canny)" : req.algorithm.c_str());
        ROS_INFO("  Canny thresholds: [%.1f, %.1f]", req.canny_low, req.canny_high);

        try {
            // ========== Convert ROS Image to OpenCV ==========
            cv_bridge::CvImagePtr cv_ptr;
            try {
                cv_ptr = cv_bridge::toCvCopy(req.input_image,
                                             sensor_msgs::image_encodings::BGR8);
            } catch (const cv_bridge::Exception& e) {
                ROS_ERROR("cv_bridge exception during image conversion: %s", e.what());
                res.success = false;
                res.message = std::string("Failed to convert input image: ") + e.what();
                return true;  // Service call handled, but with error
            }

            const cv::Mat& input_image = cv_ptr->image;

            // Validate image dimensions
            if (input_image.empty() || input_image.cols == 0 || input_image.rows == 0) {
                ROS_ERROR("Received empty or invalid image");
                res.success = false;
                res.message = "Input image is empty or invalid";
                return true;
            }

            ROS_INFO("  Input image size: %dx%d", input_image.cols, input_image.rows);

            // ========== Configure EdgeDetector ==========
            EdgeDetection::EdgeDetectorConfig config;

            // Use request parameters if provided (> 0), otherwise use server defaults
            config.canny_low_threshold = (req.canny_low > 0) ? req.canny_low : default_canny_low_;
            config.canny_high_threshold = (req.canny_high > 0) ? req.canny_high : default_canny_high_;
            config.blur_kernel_size = blur_kernel_size_;
            config.gaussian_sigma = gaussian_sigma_;

            // Visualization settings
            config.edge_color = cv::Scalar(0, 255, 0);  // Green (BGR)
            config.edge_thickness = 2;

            EdgeDetection::EdgeDetector detector(std::move(config));

            // ========== Parse Algorithm String ==========
            EdgeDetection::Algorithm algorithm = EdgeDetection::Algorithm::CANNY;  // Default
            if (!req.algorithm.empty()) {
                try {
                    algorithm = EdgeDetection::EdgeDetector::stringToAlgorithm(req.algorithm);
                } catch (const std::exception& e) {
                    ROS_WARN("Invalid algorithm '%s', defaulting to Canny. Error: %s",
                             req.algorithm.c_str(), e.what());
                    // Continue with default Canny algorithm
                }
            }

            // ========== Perform Edge Detection ==========
            auto start_time = ros::Time::now();

            cv::Mat edges = detector.detectEdges(input_image, algorithm);
            cv::Mat visualization = detector.detectAndDraw(input_image, algorithm);

            auto end_time = ros::Time::now();

            // ========== Compute Statistics ==========
            double elapsed_ms = (end_time - start_time).toSec() * 1000.0;
            int edge_count = cv::countNonZero(edges);

            ROS_INFO("  Edge detection completed in %.2f ms", elapsed_ms);
            ROS_INFO("  Edge pixels detected: %d", edge_count);

            // ========== Extract Edge Pixel Coordinates ==========
            std::vector<cv::Point> edge_points;
            cv::findNonZero(edges, edge_points);

            // Convert OpenCV points to ROS geometry_msgs::Point
            res.edge_pixels.clear();
            res.edge_pixels.reserve(edge_points.size());

            for (const auto& pt : edge_points) {
                geometry_msgs::Point point;
                point.x = static_cast<double>(pt.x);  // Pixel u coordinate
                point.y = static_cast<double>(pt.y);  // Pixel v coordinate
                point.z = 0.0;                        // Not used for 2D pixels
                res.edge_pixels.push_back(point);
            }

            // ========== Convert OpenCV Images to ROS Messages ==========
            try {
                // Edge image (binary, single channel)
                cv_bridge::CvImage edges_msg;
                edges_msg.header = req.input_image.header;  // Preserve timestamp and frame_id
                edges_msg.encoding = sensor_msgs::image_encodings::MONO8;
                edges_msg.image = edges;
                res.edges_image = *edges_msg.toImageMsg();

                // Visualization image (color, BGR)
                cv_bridge::CvImage viz_msg;
                viz_msg.header = req.input_image.header;
                viz_msg.encoding = sensor_msgs::image_encodings::BGR8;
                viz_msg.image = visualization;
                res.visualization_image = *viz_msg.toImageMsg();

            } catch (const cv_bridge::Exception& e) {
                ROS_ERROR("cv_bridge exception during result conversion: %s", e.what());
                res.success = false;
                res.message = std::string("Failed to convert result images: ") + e.what();
                return true;  // Service call handled, but with error
            }

            // ========== Prepare Success Response ==========
            res.success = true;
            res.message = "Edge detection successful";

            ROS_INFO("  Response prepared with %zu edge pixels", res.edge_pixels.size());
            return true;

        } catch (const std::exception& e) {
            // Catch any unexpected exceptions
            ROS_ERROR("Unexpected exception during edge detection: %s", e.what());
            res.success = false;
            res.message = std::string("Unexpected exception: ") + e.what();
            return true;  // Service call handled, but with error
        }
    }

private:
    ros::NodeHandle nh_;           ///< Private node handle for parameters and service
    ros::ServiceServer service_;   ///< Service server handle

    // Default parameters (loaded from ROS parameter server)
    double default_canny_low_;     ///< Default lower Canny threshold
    double default_canny_high_;    ///< Default upper Canny threshold
    int blur_kernel_size_;         ///< Gaussian blur kernel size
    double gaussian_sigma_;        ///< Gaussian blur sigma
};

/**
 * @brief Main entry point for the edge detection server node
 *
 * Initializes the ROS node, creates the EdgeDetectionServer instance,
 * and spins to handle service requests.
 *
 * @param argc Argument count
 * @param argv Argument vector
 *
 * @return 0 on success, 1 on fatal error
 */
int main(int argc, char** argv) {
    // Initialize ROS node
    ros::init(argc, argv, "edge_detection_server");

    try {
        EdgeDetectionServer server;
        ROS_INFO("Edge Detection Server ready - waiting for service requests");

        // Spin to handle callbacks
        ros::spin();

    } catch (const std::exception& e) {
        ROS_FATAL("Fatal error during server initialization: %s", e.what());
        return 1;
    }

    ROS_INFO("Edge Detection Server shutting down");
    return 0;
}

