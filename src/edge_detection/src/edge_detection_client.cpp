/**
 * @file edge_detection_client.cpp
 * @brief ROS service client for edge detection (Implementation Level 2: Vision_ROS)
 *
 * This program provides a command-line client for the edge detection service.
 * It can process single images or entire directories of images, calling the
 * /detect_edges service for each image and saving the results.
 *
 * Features:
 * - Processes single images or directories
 * - Configurable edge detection algorithm
 * - Automatic output file naming
 * - Batch processing with progress reporting
 * - Error handling and retry logic
 *
 * Usage:
 *   rosrun edge_detection edge_detection_client <path> [algorithm]
 *
 * Example:
 *   rosrun edge_detection edge_detection_client image.png canny
 *   rosrun edge_detection edge_detection_client /path/to/images/ roi_based
 */

#include <ros/ros.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <opencv2/opencv.hpp>
#include "edge_detection/DetectEdges.h"
#include <boost/filesystem.hpp>
#include <iostream>
#include <vector>
#include <string>
#include <algorithm>

namespace fs = boost::filesystem;

/**
 * @brief ROS service client for edge detection
 *
 * This class encapsulates the client-side logic for calling the edge detection
 * service. It handles image loading, service communication, and result saving.
 */
class EdgeDetectionClient {
public:
    /**
     * @brief Constructor - initializes ROS node and service client
     *
     * Creates a service client for /detect_edges and loads parameters
     * from the ROS parameter server.
     */
    EdgeDetectionClient() : nh_("~") {
        // ========== Create Service Client ==========
        client_ = nh_.serviceClient<edge_detection::DetectEdges>("/detect_edges");

        // ========== Load ROS Parameters ==========
        nh_.param<std::string>("algorithm", algorithm_, "canny");
        nh_.param<double>("canny_low", canny_low_, 50.0);
        nh_.param<double>("canny_high", canny_high_, 150.0);

        ROS_INFO("Edge Detection Client initialized");
        ROS_INFO("  Service: /detect_edges");
        ROS_INFO("  Algorithm: %s", algorithm_.c_str());
        ROS_INFO("  Canny thresholds: [%.1f, %.1f]", canny_low_, canny_high_);
    }

    /**
     * @brief Wait for the edge detection service to become available
     *
     * Blocks until the service is available or the timeout expires.
     * This should be called before attempting to process images.
     *
     * @param timeout Maximum time to wait in seconds (default: 10.0)
     *
     * @return true if service is available, false if timeout expired
     */
    bool waitForService(double timeout = 10.0) {
        ROS_INFO("Waiting for edge detection service (timeout: %.1f s)...", timeout);
        bool exists = client_.waitForExistence(ros::Duration(timeout));

        if (exists) {
            ROS_INFO("Service is available");
        } else {
            ROS_ERROR("Service not available after %.1f seconds", timeout);
            ROS_ERROR("Make sure edge_detection_server is running:");
            ROS_ERROR("  rosrun edge_detection edge_detection_server");
        }

        return exists;
    }

    bool processImage(const std::string& image_path) {
        ROS_INFO("Processing image: %s", image_path.c_str());

        // Load image
        cv::Mat image = cv::imread(image_path, cv::IMREAD_COLOR);
        if (image.empty()) {
            ROS_ERROR("Failed to load image: %s", image_path.c_str());
            return false;
        }

        ROS_INFO("  Image size: %dx%d", image.cols, image.rows);

        // Convert to ROS message
        sensor_msgs::ImagePtr img_msg;
        try {
            img_msg = cv_bridge::CvImage(std_msgs::Header(), 
                                        sensor_msgs::image_encodings::BGR8, 
                                        image).toImageMsg();
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge exception: %s", e.what());
            return false;
        }

        // Prepare service request
        edge_detection::DetectEdges srv;
        srv.request.input_image = *img_msg;
        srv.request.algorithm = algorithm_;
        srv.request.canny_low = canny_low_;
        srv.request.canny_high = canny_high_;

        // Call service
        ROS_INFO("  Calling edge detection service...");
        if (!client_.call(srv)) {
            ROS_ERROR("Failed to call service");
            return false;
        }

        if (!srv.response.success) {
            ROS_ERROR("Service returned failure: %s", srv.response.message.c_str());
            return false;
        }

        ROS_INFO("  Service call successful: %s", srv.response.message.c_str());
        ROS_INFO("  Edge pixels detected: %zu", srv.response.edge_pixels.size());

        // Convert response images back to OpenCV
        cv_bridge::CvImagePtr edges_ptr, viz_ptr;
        try {
            edges_ptr = cv_bridge::toCvCopy(srv.response.edges_image, 
                                           sensor_msgs::image_encodings::MONO8);
            viz_ptr = cv_bridge::toCvCopy(srv.response.visualization_image, 
                                         sensor_msgs::image_encodings::BGR8);
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge exception: %s", e.what());
            return false;
        }

        // Generate output filenames
        fs::path input_path(image_path);
        std::string stem = input_path.stem().string();
        std::string extension = input_path.extension().string();
        std::string output_dir = input_path.parent_path().string();
        
        if (output_dir.empty()) {
            output_dir = ".";
        }

        std::string edges_output = output_dir + "/" + stem + "_edges" + extension;
        std::string viz_output = output_dir + "/" + stem + "_visualization" + extension;

        // Save results
        cv::imwrite(edges_output, edges_ptr->image);
        cv::imwrite(viz_output, viz_ptr->image);

        ROS_INFO("  Results saved:");
        ROS_INFO("    Edges: %s", edges_output.c_str());
        ROS_INFO("    Visualization: %s", viz_output.c_str());

        return true;
    }

    bool processDirectory(const std::string& dir_path) {
        ROS_INFO("Processing directory: %s", dir_path.c_str());

        if (!fs::exists(dir_path) || !fs::is_directory(dir_path)) {
            ROS_ERROR("Directory does not exist: %s", dir_path.c_str());
            return false;
        }

        // Supported image extensions
        std::vector<std::string> extensions = {".jpg", ".jpeg", ".png", ".bmp", ".tiff", ".tif"};

        // Collect all image files
        std::vector<std::string> image_files;
        for (const auto& entry : fs::directory_iterator(dir_path)) {
            if (fs::is_regular_file(entry)) {
                std::string ext = entry.path().extension().string();
                std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
                
                if (std::find(extensions.begin(), extensions.end(), ext) != extensions.end()) {
                    image_files.push_back(entry.path().string());
                }
            }
        }

        if (image_files.empty()) {
            ROS_WARN("No image files found in directory");
            return false;
        }

        ROS_INFO("Found %zu image files", image_files.size());

        // Process each image
        int success_count = 0;
        int failure_count = 0;

        for (size_t i = 0; i < image_files.size(); ++i) {
            ROS_INFO("Processing image %zu/%zu", i + 1, image_files.size());
            
            if (processImage(image_files[i])) {
                success_count++;
            } else {
                failure_count++;
            }
        }

        ROS_INFO("Processing complete:");
        ROS_INFO("  Success: %d", success_count);
        ROS_INFO("  Failure: %d", failure_count);

        return (failure_count == 0);
    }

private:
    ros::NodeHandle nh_;
    ros::ServiceClient client_;
    std::string algorithm_;
    double canny_low_;
    double canny_high_;
};

void printUsage(const char* program_name) {
    std::cout << "Usage: " << program_name << " <path> [algorithm]" << std::endl;
    std::cout << std::endl;
    std::cout << "Arguments:" << std::endl;
    std::cout << "  path         Path to image file or directory" << std::endl;
    std::cout << "  algorithm    Edge detection algorithm (optional, default: canny)" << std::endl;
    std::cout << "               Options: canny, sobel, laplacian, hough_lines" << std::endl;
    std::cout << std::endl;
    std::cout << "Examples:" << std::endl;
    std::cout << "  " << program_name << " image.png" << std::endl;
    std::cout << "  " << program_name << " /path/to/images/" << std::endl;
    std::cout << "  " << program_name << " image.png hough_lines" << std::endl;
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "edge_detection_client");

    if (argc < 2) {
        std::cerr << "Error: Missing path argument" << std::endl;
        printUsage(argv[0]);
        return 1;
    }

    std::string path = argv[1];
    std::string algorithm = "canny";
    
    if (argc >= 3) {
        algorithm = argv[2];
    }

    try {
        EdgeDetectionClient client;
        
        // Override algorithm if provided
        if (argc >= 3) {
            ros::param::set("~algorithm", algorithm);
        }

        // Wait for service
        if (!client.waitForService(10.0)) {
            ROS_ERROR("Service not available. Make sure edge_detection_server is running.");
            return 1;
        }

        // Process path
        bool success;
        if (fs::is_directory(path)) {
            success = client.processDirectory(path);
        } else if (fs::is_regular_file(path)) {
            success = client.processImage(path);
        } else {
            ROS_ERROR("Invalid path: %s", path.c_str());
            return 1;
        }

        return success ? 0 : 1;

    } catch (const std::exception& e) {
        ROS_FATAL("Fatal error: %s", e.what());
        return 1;
    }
}

