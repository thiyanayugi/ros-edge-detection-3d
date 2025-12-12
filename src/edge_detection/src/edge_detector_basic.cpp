/**
 * @file edge_detector_basic.cpp
 * @brief Standalone edge detection application (Implementation Level 1: Basic)
 *
 * This program provides a command-line interface for edge detection on static images.
 * It demonstrates the basic usage of the EdgeDetector class without ROS dependencies.
 *
 * Features:
 * - Loads images from disk
 * - Applies configurable edge detection algorithms
 * - Displays results in OpenCV windows
 * - Saves edge images and visualizations to disk
 * - Reports performance metrics (processing time, edge count)
 *
 * Usage:
 *   edge_detector_basic <image_path> [algorithm]
 *
 * Example:
 *   edge_detector_basic checkerboard.png canny
 */

#include "edge_detection/EdgeDetector.hpp"
#include <iostream>
#include <iomanip>
#include <string>
#include <boost/filesystem.hpp>

namespace fs = boost::filesystem;

/**
 * @brief Print usage information to console
 *
 * Displays command-line syntax, available options, and usage examples.
 *
 * @param program_name Name of the executable (typically argv[0])
 */
void printUsage(const char* program_name) {
    std::cout << "Usage: " << program_name << " <image_path> [algorithm]" << std::endl;
    std::cout << std::endl;
    std::cout << "Arguments:" << std::endl;
    std::cout << "  image_path    Path to input image (PNG, JPG, BMP, etc.)" << std::endl;
    std::cout << "  algorithm     Edge detection algorithm (optional, default: canny)" << std::endl;
    std::cout << "                Options: canny, sobel, laplacian, hough_lines, roi_based" << std::endl;
    std::cout << std::endl;
    std::cout << "Examples:" << std::endl;
    std::cout << "  " << program_name << " image.png" << std::endl;
    std::cout << "  " << program_name << " image.png canny" << std::endl;
    std::cout << "  " << program_name << " image.png hough_lines" << std::endl;
    std::cout << "  " << program_name << " checkerboard.png roi_based" << std::endl; // for rosbag data only
}

/**
 * @brief Main entry point for the edge detection application
 *
 * Parses command-line arguments, loads the image, performs edge detection,
 * and displays/saves the results.
 *
 * @param argc Argument count
 * @param argv Argument vector
 *
 * @return 0 on success, 1 on error
 */
int main(int argc, char** argv) {
    // ========== Parse Command Line Arguments ==========
    if (argc < 2) {
        std::cerr << "Error: Missing image path argument" << std::endl;
        printUsage(argv[0]);
        return 1;
    }

    std::string image_path = argv[1];
    std::string algorithm_str = "canny";  // Default algorithm

    if (argc >= 3) {
        algorithm_str = argv[2];
    }

    // ========== Validate Input File ==========
    if (!fs::exists(image_path)) {
        std::cerr << "Error: Image file does not exist: " << image_path << std::endl;
        return 1;
    }

    // ========== Load Image ==========
    std::cout << "Loading image: " << image_path << std::endl;
    cv::Mat input_image = cv::imread(image_path, cv::IMREAD_COLOR);

    if (input_image.empty()) {
        std::cerr << "Error: Failed to load image: " << image_path << std::endl;
        std::cerr << "Supported formats: PNG, JPG, BMP, TIFF" << std::endl;
        return 1;
    }

    std::cout << "Image loaded successfully" << std::endl;
    std::cout << "  Size: " << input_image.cols << "x" << input_image.rows << " pixels" << std::endl;
    std::cout << "  Channels: " << input_image.channels() << std::endl;

    try {
        // ========== Parse Algorithm String ==========
        EdgeDetection::Algorithm algorithm;
        try {
            algorithm = EdgeDetection::EdgeDetector::stringToAlgorithm(algorithm_str);
        } catch (const std::exception& e) {
            std::cerr << "Error: Invalid algorithm: " << algorithm_str << std::endl;
            std::cerr << "Valid options: canny, sobel, laplacian, hough_lines, roi_based" << std::endl;
            return 1;
        }

        std::cout << "Using algorithm: " << algorithm_str << std::endl;

        // ========== Configure EdgeDetector ==========
        EdgeDetection::EdgeDetectorConfig config;
        // Preprocessing - stronger blur to reduce noise
        config.blur_kernel_size = 7;
        config.gaussian_sigma = 2.0;
        // Visualization
        config.edge_color = cv::Scalar(0, 255, 0);  // Green (BGR format)
        config.edge_thickness = 4;  // 2x thickness for better visibility
        // Canny parameters - higher thresholds to reduce noise and detect only strong edges
        config.canny_low_threshold = 100.0;
        config.canny_high_threshold = 200.0;

        EdgeDetection::EdgeDetector detector(std::move(config));

        // ========== Perform Edge Detection ==========
        std::cout << "Detecting edges..." << std::endl;
        auto start_time = cv::getTickCount();

        cv::Mat edges = detector.detectEdges(input_image, algorithm);
        cv::Mat visualization = detector.detectAndDraw(input_image, algorithm);

        auto end_time = cv::getTickCount();
        double elapsed_ms = (end_time - start_time) / cv::getTickFrequency() * 1000.0;

        // ========== Compute Statistics ==========
        int edge_count = cv::countNonZero(edges);
        double edge_percentage = (edge_count * 100.0) / (edges.rows * edges.cols);

        std::cout << "Edge detection completed" << std::endl;
        std::cout << "  Processing time: " << elapsed_ms << " ms" << std::endl;
        std::cout << "  Edge pixels detected: " << edge_count
                  << " (" << std::fixed << std::setprecision(2) << edge_percentage << "%)" << std::endl;

        // ========== Generate Output Filename ==========
        fs::path input_path(image_path);
        std::string stem = input_path.stem().string();
        std::string extension = input_path.extension().string();

        // Get the data directory path
        fs::path data_dir = input_path.parent_path();
        std::string output_dir = data_dir.string() + "/output";

        // Create output directory if it doesn't exist
        fs::create_directories(output_dir);

        std::string viz_output = output_dir + "/" + stem + "_visualization" + extension;

        // ========== Save Visualization to Disk ==========
        std::cout << "Saving visualization..." << std::endl;

        bool viz_saved = cv::imwrite(viz_output, visualization);

        if (!viz_saved) {
            std::cerr << "Warning: Failed to save visualization image" << std::endl;
        } else {
            std::cout << "  Visualization saved to: " << viz_output << std::endl;
        }

        // ========== Display Results in Windows (Disabled for batch processing) ==========
        // std::cout << "Displaying results (press any key to close)..." << std::endl;
        // cv::namedWindow("Visualization", cv::WINDOW_AUTOSIZE);
        // cv::imshow("Visualization", visualization);
        // cv::waitKey(0);
        // cv::destroyAllWindows();

        std::cout << "Done!" << std::endl;
        return 0;

    } catch (const std::exception& e) {
        std::cerr << "Error during edge detection: " << e.what() << std::endl;
        return 1;
    }
}

