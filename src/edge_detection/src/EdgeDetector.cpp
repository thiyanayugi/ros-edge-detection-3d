/**
 * @file EdgeDetector.cpp
 * @brief Implementation of the EdgeDetector class for multi-algorithm edge detection
 *
 * This file implements the EdgeDetector class which provides flexible edge detection
 * with support for multiple algorithms (Canny, Sobel, Laplacian, Hough Lines) and
 * ArUco marker-based ROI detection for checkerboard edge detection.
 *
 * Key Implementation Details:
 * - Uses OpenCV's optimized computer vision algorithms
 * - Implements RAII for automatic resource management
 * - Provides comprehensive error handling with descriptive exceptions
 * - Separates preprocessing, detection, and visualization stages for modularity
 *
 * Performance Considerations:
 * - Preprocessing filters can be disabled (PreprocessFilter::NONE) for speed
 * - Canny with L1 gradient (default) is faster than L2
 * - ROI-based detection adds overhead for ArUco marker detection but focuses
 *   edge detection on relevant regions
 */

#include "edge_detection/EdgeDetector.hpp"
#include <opencv2/aruco.hpp>
#include <stdexcept>
#include <algorithm>
#include <cmath>

namespace EdgeDetection {

// ============================================================================
// Constructor
// ============================================================================

EdgeDetector::EdgeDetector(const EdgeDetectorConfig& config)
    : config_(config) {
    // Configuration is validated during use (e.g., kernel sizes checked in preprocess())
    // This allows for flexible configuration without upfront validation overhead
}

// ============================================================================
// Public Interface Methods
// ============================================================================

cv::Mat EdgeDetector::detectEdges(const cv::Mat& input, Algorithm algorithm) {
    // Validate input
    if (input.empty()) {
        throw std::invalid_argument("Input image is empty");
    }

    try {
        // ROI-based algorithm requires special handling as it works on color/grayscale
        // directly and manages its own preprocessing
        if (algorithm == Algorithm::ROI_BASED) {
            return applyROIBased(input);
        }

        // For other algorithms, apply standard preprocessing pipeline
        cv::Mat gray = preprocess(input);

        // Apply the selected edge detection algorithm
        cv::Mat edges;
        switch (algorithm) {
            case Algorithm::CANNY:
                edges = applyCanny(gray);
                break;
            case Algorithm::SOBEL:
                edges = applySobel(gray);
                break;
            case Algorithm::LAPLACIAN:
                edges = applyLaplacian(gray);
                break;
            case Algorithm::HOUGH_LINES:
                // Hough Lines requires edge image as input, so we use Canny first
                // The actual line detection happens in detectLines()
                edges = applyCanny(gray);
                break;
            default:
                throw std::invalid_argument("Unknown algorithm");
        }

        return edges;
    } catch (const cv::Exception& e) {
        // Wrap OpenCV exceptions with more context
        throw std::runtime_error(std::string("OpenCV error in detectEdges: ") + e.what());
    }
}

cv::Mat EdgeDetector::detectAndDraw(const cv::Mat& input, Algorithm algorithm) {
    // Validate input
    if (input.empty()) {
        throw std::invalid_argument("Input image is empty");
    }

    try {
        // First, detect edges using the specified algorithm
        cv::Mat edges = detectEdges(input, algorithm);

        // Create visualization image (must be color for colored edge overlay)
        cv::Mat visualization;
        if (input.channels() == 1) {
            // Convert grayscale to BGR to allow colored edge visualization
            cv::cvtColor(input, visualization, cv::COLOR_GRAY2BGR);
        } else {
            // Clone to avoid modifying the input image
            visualization = input.clone();
        }

        // Different visualization strategies for different algorithms
        if (algorithm == Algorithm::HOUGH_LINES) {
            // For Hough Lines, detect and draw line segments
            std::vector<cv::Vec4i> lines = detectLines(edges);
            drawLines(visualization, lines);
        } else {
            // For other algorithms, overlay edge pixels with configured color
            // Apply dilation to make edges thicker based on edge_thickness parameter
            cv::Mat thickened_edges = edges.clone();
            if (config_.edge_thickness > 1) {
                int kernel_size = config_.edge_thickness;
                cv::Mat kernel = cv::getStructuringElement(
                    cv::MORPH_ELLIPSE,
                    cv::Size(kernel_size, kernel_size)
                );
                cv::dilate(edges, thickened_edges, kernel);
            }

            // Iterate through all pixels and color edge pixels
            for (int y = 0; y < thickened_edges.rows; ++y) {
                for (int x = 0; x < thickened_edges.cols; ++x) {
                    // Check if this pixel is an edge (non-zero in binary edge image)
                    if (thickened_edges.at<uchar>(y, x) > 0) {
                        // Set pixel to configured edge color (BGR format)
                        visualization.at<cv::Vec3b>(y, x) = cv::Vec3b(
                            static_cast<uchar>(config_.edge_color[0]),  // Blue
                            static_cast<uchar>(config_.edge_color[1]),  // Green
                            static_cast<uchar>(config_.edge_color[2])   // Red
                        );
                    }
                }
            }
        }

        return visualization;
    } catch (const cv::Exception& e) {
        // Wrap OpenCV exceptions with more context
        throw std::runtime_error(std::string("OpenCV error in detectAndDraw: ") + e.what());
    }
}

std::vector<cv::Vec4i> EdgeDetector::detectLines(const cv::Mat& edge_image) {
    // Validate input
    if (edge_image.empty()) {
        throw std::invalid_argument("Edge image is empty");
    }

    std::vector<cv::Vec4i> lines;
    try {
        // Apply Probabilistic Hough Line Transform
        // This detects line segments (not infinite lines) which is more useful for visualization
        cv::HoughLinesP(
            edge_image,                      // Input: binary edge image
            lines,                           // Output: vector of line segments
            config_.hough_rho,               // Distance resolution (pixels)
            config_.hough_theta,             // Angle resolution (radians)
            config_.hough_threshold,         // Minimum votes in accumulator
            config_.hough_min_line_length,   // Minimum line length (pixels)
            config_.hough_max_line_gap       // Maximum gap between segments (pixels)
        );
    } catch (const cv::Exception& e) {
        // Wrap OpenCV exceptions with more context
        throw std::runtime_error(std::string("Hough transform error: ") + e.what());
    }

    return lines;
}

// ============================================================================
// Configuration Management
// ============================================================================

void EdgeDetector::setConfig(const EdgeDetectorConfig& config) {
    // Simple assignment - configuration is validated during use
    config_ = config;
}

const EdgeDetectorConfig& EdgeDetector::getConfig() const {
    return config_;
}

// ============================================================================
// Utility Methods (Static)
// ============================================================================

std::string EdgeDetector::algorithmToString(Algorithm algorithm) {
    // Convert enum to lowercase string for logging and serialization
    switch (algorithm) {
        case Algorithm::CANNY:
            return "canny";
        case Algorithm::SOBEL:
            return "sobel";
        case Algorithm::LAPLACIAN:
            return "laplacian";
        case Algorithm::HOUGH_LINES:
            return "hough_lines";
        case Algorithm::ROI_BASED:
            return "roi_based";
        default:
            // Should never happen with proper enum usage, but handle gracefully
            return "unknown";
    }
}

Algorithm EdgeDetector::stringToAlgorithm(const std::string& str) {
    // Convert to lowercase for case-insensitive comparison
    std::string lower = str;
    std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);

    // Parse string to enum with support for common variations
    if (lower == "canny") {
        return Algorithm::CANNY;
    } else if (lower == "sobel") {
        return Algorithm::SOBEL;
    } else if (lower == "laplacian") {
        return Algorithm::LAPLACIAN;
    } else if (lower == "hough_lines" || lower == "hough") {
        // Accept both "hough_lines" and "hough" for convenience
        return Algorithm::HOUGH_LINES;
    } else if (lower == "roi_based" || lower == "aruco_roi") {
        // Support legacy name "aruco_roi" for backward compatibility
        return Algorithm::ROI_BASED;
    } else {
        // Invalid algorithm name
        throw std::invalid_argument("Unknown algorithm: " + str);
    }
}

// ============================================================================
// Private Implementation Methods
// ============================================================================

cv::Mat EdgeDetector::preprocess(const cv::Mat& input) {
    // Step 1: Convert to grayscale if needed
    cv::Mat gray;
    if (input.channels() > 1) {
        // Input is color (BGR), convert to grayscale
        cv::cvtColor(input, gray, cv::COLOR_BGR2GRAY);
    } else {
        // Input is already grayscale, clone to avoid modifying original
        gray = input.clone();
    }

    // Step 2: Apply preprocessing filter based on configuration
    cv::Mat filtered;
    switch (config_.preprocess_filter) {
        case PreprocessFilter::GAUSSIAN:
            // Gaussian blur: good for general noise reduction
            if (config_.blur_kernel_size > 0) {
                // Ensure kernel size is odd (OpenCV requirement)
                int kernel_size = config_.blur_kernel_size;
                if (kernel_size % 2 == 0) {
                    kernel_size++;  // Round up to next odd number
                }
                cv::GaussianBlur(
                    gray,
                    filtered,
                    cv::Size(kernel_size, kernel_size),
                    config_.gaussian_sigma  // Standard deviation
                );
            } else {
                // Kernel size of 0 means no filtering
                filtered = gray;
            }
            break;

        case PreprocessFilter::MEDIAN:
            // Median blur: excellent for salt-and-pepper noise
            if (config_.median_kernel_size > 0) {
                // Ensure kernel size is odd (OpenCV requirement)
                int kernel_size = config_.median_kernel_size;
                if (kernel_size % 2 == 0) {
                    kernel_size++;  // Round up to next odd number
                }
                cv::medianBlur(gray, filtered, kernel_size);
            } else {
                // Kernel size of 0 means no filtering
                filtered = gray;
            }
            break;

        case PreprocessFilter::BILATERAL:
            // Bilateral filter: edge-preserving smoothing (slower but higher quality)
            cv::bilateralFilter(
                gray,
                filtered,
                config_.bilateral_d,              // Diameter of pixel neighborhood
                config_.bilateral_sigma_color,    // Filter sigma in color space
                config_.bilateral_sigma_space     // Filter sigma in coordinate space
            );
            break;

        case PreprocessFilter::NONE:
        default:
            // No preprocessing filter
            filtered = gray;
            break;
    }

    return filtered;
}

cv::Mat EdgeDetector::applyCanny(const cv::Mat& gray) {
    cv::Mat edges;

    // Apply Canny edge detector with hysteresis thresholding
    // Canny algorithm steps:
    // 1. Gaussian smoothing (implicit)
    // 2. Gradient computation using Sobel
    // 3. Non-maximum suppression
    // 4. Hysteresis thresholding (using low and high thresholds)
    cv::Canny(
        gray,                            // Input: grayscale image
        edges,                           // Output: binary edge image
        config_.canny_low_threshold,     // Lower threshold (weak edges)
        config_.canny_high_threshold,    // Upper threshold (strong edges)
        config_.canny_aperture_size,     // Sobel kernel size (3, 5, or 7)
        config_.canny_l2_gradient        // Use L2 norm (more accurate) vs L1 (faster)
    );

    return edges;
}

cv::Mat EdgeDetector::applySobel(const cv::Mat& gray) {
    cv::Mat grad_x, grad_y;
    cv::Mat abs_grad_x, abs_grad_y;

    // Compute gradients in X direction (vertical edges)
    // Using CV_16S to handle negative gradients before taking absolute value
    cv::Sobel(
        gray,                        // Input: grayscale image
        grad_x,                      // Output: gradient in X direction
        CV_16S,                      // Output depth (16-bit signed)
        1,                           // Order of derivative in X (1 = first derivative)
        0,                           // Order of derivative in Y (0 = no derivative)
        config_.sobel_kernel_size,   // Kernel size (1, 3, 5, or 7)
        config_.sobel_scale,         // Scale factor for gradients
        config_.sobel_delta,         // Delta added to results
        cv::BORDER_DEFAULT           // Border extrapolation method
    );

    // Compute gradients in Y direction (horizontal edges)
    cv::Sobel(
        gray,
        grad_y,
        CV_16S,
        0,                           // No derivative in X
        1,                           // First derivative in Y
        config_.sobel_kernel_size,
        config_.sobel_scale,
        config_.sobel_delta,
        cv::BORDER_DEFAULT
    );

    // Convert gradients to absolute values (CV_8U)
    cv::convertScaleAbs(grad_x, abs_grad_x);
    cv::convertScaleAbs(grad_y, abs_grad_y);

    // Combine X and Y gradients using weighted sum to approximate gradient magnitude
    // Formula: |G| ≈ 0.5*|Gx| + 0.5*|Gy| (approximation of sqrt(Gx² + Gy²))
    cv::Mat edges;
    cv::addWeighted(abs_grad_x, 0.5, abs_grad_y, 0.5, 0, edges);

    // Apply threshold to create binary edge image
    // TODO: Consider making threshold configurable (currently hardcoded to 50)
    cv::threshold(edges, edges, 50, 255, cv::THRESH_BINARY);

    return edges;
}

cv::Mat EdgeDetector::applyLaplacian(const cv::Mat& gray) {
    cv::Mat laplacian, edges;

    // Apply Laplacian operator (second derivative)
    // Laplacian detects edges by finding zero-crossings in the second derivative
    // More sensitive to noise than Canny, but can detect edges in all directions simultaneously
    cv::Laplacian(
        gray,                          // Input: grayscale image
        laplacian,                     // Output: Laplacian image
        CV_16S,                        // Output depth (16-bit signed for negative values)
        config_.laplacian_kernel_size, // Kernel size (must be odd: 1, 3, 5, etc.)
        config_.laplacian_scale,       // Scale factor for Laplacian values
        config_.laplacian_delta,       // Delta added to results
        cv::BORDER_DEFAULT             // Border extrapolation method
    );

    // Convert to absolute values (CV_8U)
    cv::convertScaleAbs(laplacian, edges);

    // Apply threshold to create binary edge image
    // TODO: Consider making threshold configurable (currently hardcoded to 50)
    cv::threshold(edges, edges, 50, 255, cv::THRESH_BINARY);

    return edges;
}

cv::Mat EdgeDetector::applyROIBased(const cv::Mat& input) {
    // ========== Step 1: Prepare grayscale image for ArUco detection ==========
    cv::Mat gray;
    if (input.channels() > 1) {
        cv::cvtColor(input, gray, cv::COLOR_BGR2GRAY);
    } else {
        gray = input.clone();
    }

    // ========== Step 2: Setup ArUco marker detection ==========
    // ArUco markers are used to define the checkerboard region of interest
    cv::Ptr<cv::aruco::Dictionary> dictionary =
        cv::aruco::getPredefinedDictionary(config_.aruco_dict_type);
    cv::Ptr<cv::aruco::DetectorParameters> parameters =
        cv::aruco::DetectorParameters::create();

    // ========== Step 3: Detect ArUco markers in the image ==========
    std::vector<std::vector<cv::Point2f>> corners;  // Marker corner coordinates
    std::vector<int> ids;                            // Marker IDs
    cv::aruco::detectMarkers(gray, dictionary, corners, ids, parameters);

    // ========== Step 4: Create masks for ROI and marker exclusion ==========
    // ROI mask: defines the region where we want to detect edges (white = include)
    cv::Mat roi_mask = cv::Mat::zeros(input.size(), CV_8UC1);

    // Marker exclusion mask: defines regions to exclude (white = include, black = exclude)
    cv::Mat marker_exclusion_mask = cv::Mat::ones(input.size(), CV_8UC1) * 255;

    if (!ids.empty()) {
        // ========== Step 5: Collect all marker corners ==========
        std::vector<cv::Point2f> all_corners;
        for (const auto& corner : corners) {
            // Each marker has 4 corners, collect them all
            all_corners.insert(all_corners.end(), corner.begin(), corner.end());
        }

        if (!all_corners.empty()) {
            // ========== Step 6: Compute convex hull of all markers ==========
            // The convex hull defines the outer boundary of the checkerboard region
            std::vector<cv::Point2f> hull;
            cv::convexHull(all_corners, hull);

            // ========== Step 7: Expand the hull outward to capture checkerboard edges ==========
            // We expand from the centroid to ensure we capture edges beyond the markers
            std::vector<cv::Point2f> expanded_hull;

            // Calculate centroid of the hull
            cv::Point2f center(0, 0);
            for (const auto& pt : hull) {
                center += pt;
            }
            center.x /= static_cast<float>(hull.size());
            center.y /= static_cast<float>(hull.size());

            // Expand each hull point radially from the centroid
            for (const auto& pt : hull) {
                cv::Point2f direction = pt - center;
                float length = std::sqrt(direction.x * direction.x + direction.y * direction.y);

                if (length > 0) {
                    // Normalize direction vector
                    direction.x /= length;
                    direction.y /= length;

                    // Expand point by configured amount
                    cv::Point2f expanded_pt = pt + direction * static_cast<float>(config_.roi_expansion);
                    expanded_hull.push_back(expanded_pt);
                } else {
                    // Point is at centroid (shouldn't happen), keep as-is
                    expanded_hull.push_back(pt);
                }
            }

            // ========== Step 8: Convert to integer coordinates and fill ROI mask ==========
            std::vector<cv::Point> hull_int;
            for (const auto& pt : expanded_hull) {
                hull_int.push_back(cv::Point(static_cast<int>(pt.x), static_cast<int>(pt.y)));
            }

            // Fill the expanded hull region in the ROI mask (white = include)
            std::vector<std::vector<cv::Point>> contours = {hull_int};
            cv::fillPoly(roi_mask, contours, cv::Scalar(255));

            // ========== Step 9: Mark individual ArUco markers for exclusion ==========
            // We don't want to detect edges on the markers themselves
            for (const auto& corner : corners) {
                std::vector<cv::Point> marker_contour;
                for (const auto& pt : corner) {
                    marker_contour.push_back(cv::Point(static_cast<int>(pt.x), static_cast<int>(pt.y)));
                }

                // Fill marker region with black (0) in exclusion mask
                std::vector<std::vector<cv::Point>> marker_contours = {marker_contour};
                cv::fillPoly(marker_exclusion_mask, marker_contours, cv::Scalar(0));
            }

            // ========== Step 10: Expand exclusion regions with safety margin ==========
            // This accounts for ArUco detection uncertainty and ensures no marker edges leak through
            if (config_.roi_exclusion_margin > 0) {
                cv::Mat kernel = cv::getStructuringElement(
                    cv::MORPH_RECT,
                    cv::Size(2 * config_.roi_exclusion_margin + 1,
                             2 * config_.roi_exclusion_margin + 1)
                );
                // Erode the exclusion mask to expand the excluded (black) regions
                cv::erode(marker_exclusion_mask, marker_exclusion_mask, kernel);
            }
        }
    } else {
        // ========== No markers detected: use entire image as ROI ==========
        roi_mask = cv::Mat::ones(input.size(), CV_8UC1) * 255;
    }

    // ========== Step 11: Combine masks ==========
    // Final mask = ROI AND (NOT markers) = only checkerboard region, excluding markers
    cv::Mat final_mask;
    cv::bitwise_and(roi_mask, marker_exclusion_mask, final_mask);

    // ========== Step 12: Apply edge detection algorithm on full image ==========
    // Recursively call detectEdges with the configured ROI algorithm (typically CANNY)
    // This avoids infinite recursion because roi_algorithm != ROI_BASED
    cv::Mat edges = detectEdges(input, config_.roi_algorithm);

    // ========== Step 13: Apply mask to exclude marker regions ==========
    // This ensures NO edges from marker regions appear in the final output
    cv::Mat masked_edges = cv::Mat::zeros(edges.size(), edges.type());
    edges.copyTo(masked_edges, final_mask);

    return masked_edges;
}

void EdgeDetector::drawLines(cv::Mat& image, const std::vector<cv::Vec4i>& lines) {
    // Draw each detected line segment on the image
    for (const auto& line : lines) {
        // Each line is represented as (x1, y1, x2, y2)
        cv::line(
            image,                                  // Image to draw on (modified in-place)
            cv::Point(line[0], line[1]),           // Start point (x1, y1)
            cv::Point(line[2], line[3]),           // End point (x2, y2)
            config_.edge_color,                    // Line color (BGR)
            config_.edge_thickness,                // Line thickness in pixels
            config_.edge_line_type                 // Line type (LINE_AA for anti-aliased)
        );
    }
}

}  // namespace EdgeDetection

