/**
 * @file EdgeDetector.hpp
 * @brief Edge detection class with multiple algorithms and ArUco marker-based ROI support
 *
 * This header defines the EdgeDetector class which provides a flexible, configurable
 * interface for detecting edges in images using various computer vision algorithms.
 * The primary use case is detecting checkerboard edges while excluding ArUco markers
 * from the detection results.
 *
 * Key Features:
 * - Multiple edge detection algorithms (Canny, Sobel, Laplacian, Hough Lines)
 * - ArUco marker-based ROI detection to focus on regions of interest
 * - Configurable preprocessing filters for noise reduction
 * - Visualization support with colored edge overlays
 *
 * Dependencies:
 * - OpenCV 3.x or 4.x (core, imgproc, highgui, aruco modules)
 * - C++11 or later
 */

#ifndef CHECKERBOARD_DETECTION_EDGE_DETECTOR_HPP
#define CHECKERBOARD_DETECTION_EDGE_DETECTOR_HPP

#include <opencv2/opencv.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
#include <vector>
#include <string>
#include <memory>

namespace EdgeDetection {

/**
 * @brief Enumeration of supported edge detection algorithms
 *
 * These algorithms can be used standalone or within ROI_BASED mode.
 * Each algorithm has different characteristics:
 * - CANNY: Best for general-purpose edge detection with hysteresis thresholding
 * - SOBEL: Good for gradient-based edge detection, sensitive to noise
 * - LAPLACIAN: Detects edges using second derivative, sensitive to noise
 * - HOUGH_LINES: Detects straight lines, ideal for geometric patterns
 * - ROI_BASED: Uses ArUco markers to define ROI, then applies another algorithm
 */
enum class Algorithm {
    CANNY,          ///< Canny edge detector with hysteresis thresholding
    SOBEL,          ///< Sobel gradient-based edge detector
    LAPLACIAN,      ///< Laplacian second-derivative edge detector
    HOUGH_LINES,    ///< Hough Line Transform for straight line detection
    ROI_BASED       ///< ArUco marker-based ROI detection (primary method)
};

/**
 * @brief Enumeration of preprocessing filters
 *
 * Preprocessing filters reduce noise and improve edge detection quality.
 * - NONE: No filtering, fastest but most noise-sensitive
 * - GAUSSIAN: Smooth blur, good for general noise reduction
 * - MEDIAN: Non-linear filter, excellent for salt-and-pepper noise
 * - BILATERAL: Edge-preserving filter, best quality but slowest
 */
enum class PreprocessFilter {
    NONE,           ///< No preprocessing filter applied
    GAUSSIAN,       ///< Gaussian blur for smooth noise reduction (default)
    MEDIAN,         ///< Median blur for salt-and-pepper noise removal
    BILATERAL       ///< Bilateral filter for edge-preserving smoothing
};

/**
 * @brief Configuration structure for EdgeDetector
 *
 * This structure contains all configurable parameters for edge detection algorithms.
 * Default values are chosen to work well for checkerboard detection in typical
 * lighting conditions. Adjust parameters based on your specific use case:
 * - Increase blur_kernel_size for noisier images
 * - Adjust Canny thresholds based on edge strength in your images
 * - Modify ROI expansion to capture more or less area around ArUco markers
 */
struct EdgeDetectorConfig {
    // ========== Canny Edge Detection Parameters ==========
    /// Lower threshold for Canny hysteresis (edges below this are discarded)
    double canny_low_threshold = 50.0;

    /// Upper threshold for Canny hysteresis (edges above this are kept)
    double canny_high_threshold = 150.0;

    /// Aperture size for Sobel operator used in Canny (3, 5, or 7)
    int canny_aperture_size = 3;

    /// Use L2 gradient norm (more accurate but slower) vs L1 (faster)
    bool canny_l2_gradient = false;

    // ========== Preprocessing Filter Parameters ==========
    /// Type of preprocessing filter to apply before edge detection
    PreprocessFilter preprocess_filter = PreprocessFilter::GAUSSIAN;

    /// Kernel size for Gaussian blur (must be odd, e.g., 3, 5, 7)
    int blur_kernel_size = 5;

    /// Standard deviation for Gaussian kernel (higher = more blur)
    double gaussian_sigma = 1.4;

    /// Kernel size for median blur (must be odd)
    int median_kernel_size = 5;

    /// Diameter of pixel neighborhood for bilateral filter
    int bilateral_d = 9;

    /// Filter sigma in color space for bilateral filter
    double bilateral_sigma_color = 75.0;

    /// Filter sigma in coordinate space for bilateral filter
    double bilateral_sigma_space = 75.0;

    // ========== Sobel Edge Detection Parameters ==========
    /// Kernel size for Sobel operator (1, 3, 5, or 7)
    int sobel_kernel_size = 3;

    /// Scale factor for computed gradient values
    double sobel_scale = 1.0;

    /// Delta value added to gradient results
    double sobel_delta = 0.0;

    // ========== Laplacian Edge Detection Parameters ==========
    /// Kernel size for Laplacian operator (must be odd and positive)
    int laplacian_kernel_size = 3;

    /// Scale factor for computed Laplacian values
    double laplacian_scale = 1.0;

    /// Delta value added to Laplacian results
    double laplacian_delta = 0.0;

    // ========== Hough Line Transform Parameters ==========
    /// Distance resolution in pixels for Hough accumulator
    double hough_rho = 1.0;

    /// Angle resolution in radians for Hough accumulator (π/180 = 1 degree)
    double hough_theta = CV_PI / 180.0;

    /// Minimum number of intersections to detect a line
    int hough_threshold = 50;

    /// Minimum line length in pixels (shorter lines are rejected)
    double hough_min_line_length = 50.0;

    /// Maximum gap in pixels between line segments to treat them as one line
    double hough_max_line_gap = 10.0;

    // ========== ArUco Marker Detection Parameters ==========
    /// ArUco dictionary type (6 = DICT_5X5_250, see OpenCV ArUco docs)
    int aruco_dict_type = 6;

    /// Color for inner marker grid visualization (BGR format)
    cv::Scalar aruco_inner_color = cv::Scalar(0, 0, 255);  // Red

    /// Color for outer convex hull visualization (BGR format)
    cv::Scalar aruco_outer_color = cv::Scalar(0, 255, 0);  // Green

    /// Line thickness for inner marker outlines
    int aruco_inner_thickness = 1;

    /// Line thickness for outer convex hull
    int aruco_outer_thickness = 2;

    // ========== ROI-Based Detection Parameters ==========
    /// Pixels to expand ROI beyond ArUco marker convex hull (captures checkerboard edges)
    int roi_expansion = 50;

    /// Edge detection algorithm to use within the ROI (CANNY, SOBEL, LAPLACIAN, or HOUGH_LINES)
    Algorithm roi_algorithm = Algorithm::CANNY;

    /// Safety margin in pixels to expand exclusion mask around markers (prevents marker edge detection)
    int roi_exclusion_margin = 3;

    // ========== Visualization Parameters ==========
    /// Color for edge visualization (BGR format, default: green)
    cv::Scalar edge_color = cv::Scalar(0, 255, 0);

    /// Thickness of edge lines in visualization
    int edge_thickness = 4;

    /// Line type for edge drawing (cv::LINE_AA for anti-aliased, cv::LINE_8 for 8-connected)
    int edge_line_type = cv::LINE_AA;
};

/**
 * @brief EdgeDetector class for detecting edges in images
 *
 * This class provides a comprehensive edge detection solution with multiple algorithms
 * and ArUco marker-based ROI support. It is designed for detecting checkerboard edges
 * while excluding ArUco markers from the results.
 *
 * Key Design Decisions:
 * - Move-only semantics to prevent accidental copies of potentially large configurations
 * - Const-correct interface to clearly indicate which operations modify state
 * - Exception-based error handling for invalid inputs (empty images, bad parameters)
 * - Modular design with separate preprocessing, detection, and visualization stages
 *
 * Typical Usage:
 * @code
 *   EdgeDetectorConfig config;
 *   config.canny_low_threshold = 50.0;
 *   config.canny_high_threshold = 150.0;
 *   EdgeDetector detector(config);
 *
 *   cv::Mat image = cv::imread("checkerboard.png");
 *   cv::Mat edges = detector.detectEdges(image, Algorithm::ROI_BASED);
 *   cv::Mat visualization = detector.detectAndDraw(image, Algorithm::ROI_BASED);
 * @endcode
 *
 * Thread Safety: This class is NOT thread-safe. Create separate instances for
 * concurrent processing or use external synchronization.
 */
class EdgeDetector {
public:
    /**
     * @brief Constructor with configuration
     *
     * Creates an EdgeDetector with the specified configuration. The configuration
     * is copied internally and can be modified later using setConfig().
     *
     * @param config Configuration parameters for edge detection (default: EdgeDetectorConfig())
     *
     * @note This constructor is explicit to prevent implicit conversions
     */
    explicit EdgeDetector(const EdgeDetectorConfig& config = EdgeDetectorConfig());

    /**
     * @brief Destructor
     *
     * Default destructor. All resources are managed by RAII (cv::Mat, std::vector).
     */
    ~EdgeDetector() = default;

    // Delete copy operations to prevent expensive accidental copies
    EdgeDetector(const EdgeDetector&) = delete;
    EdgeDetector& operator=(const EdgeDetector&) = delete;

    // Enable move operations for efficient transfer of ownership
    EdgeDetector(EdgeDetector&&) = default;
    EdgeDetector& operator=(EdgeDetector&&) = default;

    /**
     * @brief Detect edges in an image
     *
     * Applies the specified edge detection algorithm to the input image.
     * The image is automatically converted to grayscale if needed (except for ROI_BASED).
     * Preprocessing filters are applied based on the configuration.
     *
     * @param input Input image (can be grayscale CV_8UC1 or color CV_8UC3)
     * @param algorithm Algorithm to use for edge detection (default: ROI_BASED)
     *
     * @return Binary edge image (single channel, CV_8UC1, values 0 or 255)
     *
     * @throws std::invalid_argument if input image is empty
     * @throws std::runtime_error if OpenCV operations fail
     *
     * @note ROI_BASED algorithm uses ArUco markers to define the region of interest
     *       and excludes marker regions from the final edge detection result
     */
    cv::Mat detectEdges(const cv::Mat& input, Algorithm algorithm = Algorithm::ROI_BASED);

    /**
     * @brief Detect edges and draw them on the original image
     *
     * Convenience method that combines edge detection with visualization.
     * Detected edges are overlaid on the original image using the configured
     * edge color (default: green).
     *
     * @param input Input image (can be grayscale CV_8UC1 or color CV_8UC3)
     * @param algorithm Algorithm to use for edge detection (default: ROI_BASED)
     *
     * @return Visualization image (color CV_8UC3) with edges overlaid
     *
     * @throws std::invalid_argument if input image is empty
     * @throws std::runtime_error if OpenCV operations fail
     *
     * @note For HOUGH_LINES algorithm, detected lines are drawn instead of edge pixels
     */
    cv::Mat detectAndDraw(const cv::Mat& input, Algorithm algorithm = Algorithm::ROI_BASED);

    /**
     * @brief Detect lines using Hough Line Transform
     *
     * Applies probabilistic Hough Line Transform to detect straight lines in
     * a binary edge image. Uses configuration parameters for line detection.
     *
     * @param edge_image Binary edge image (CV_8UC1, typically from detectEdges())
     *
     * @return Vector of detected lines, each represented as (x1, y1, x2, y2)
     *
     * @throws std::invalid_argument if edge_image is empty
     * @throws std::runtime_error if Hough transform fails
     *
     * @note This method is typically used internally by detectAndDraw() when
     *       algorithm is HOUGH_LINES, but can be called directly for custom processing
     */
    std::vector<cv::Vec4i> detectLines(const cv::Mat& edge_image);

    /**
     * @brief Set configuration parameters
     *
     * Updates the internal configuration. Changes take effect immediately
     * for subsequent edge detection operations.
     *
     * @param config New configuration parameters
     *
     * @note This method is thread-unsafe. Do not call while detectEdges() is running.
     */
    void setConfig(const EdgeDetectorConfig& config);

    /**
     * @brief Get current configuration
     *
     * Returns a const reference to the current configuration. The returned
     * reference is valid until setConfig() is called or the object is destroyed.
     *
     * @return Const reference to current configuration
     */
    const EdgeDetectorConfig& getConfig() const;

    /**
     * @brief Convert algorithm enum to string
     *
     * Utility method for logging and debugging. Converts Algorithm enum
     * to lowercase string representation.
     *
     * @param algorithm Algorithm enum value
     *
     * @return String representation (e.g., "canny", "sobel", "roi_based")
     *         Returns "unknown" for invalid enum values
     */
    static std::string algorithmToString(Algorithm algorithm);

    /**
     * @brief Convert string to algorithm enum
     *
     * Parses a string (case-insensitive) to Algorithm enum. Useful for
     * loading configuration from files or ROS parameters.
     *
     * @param str String representation (e.g., "canny", "SOBEL", "Hough_Lines")
     *
     * @return Algorithm enum value
     *
     * @throws std::invalid_argument if string does not match any known algorithm
     *
     * @note Accepts variations: "hough_lines" or "hough", "roi_based" or "aruco_roi"
     */
    static Algorithm stringToAlgorithm(const std::string& str);

private:
    /**
     * @brief Preprocess image (convert to grayscale and apply filtering)
     *
     * Internal preprocessing pipeline that:
     * 1. Converts color images to grayscale (if needed)
     * 2. Applies the configured preprocessing filter (Gaussian, Median, Bilateral, or None)
     * 3. Ensures kernel sizes are odd (required by OpenCV)
     *
     * @param input Input image (color or grayscale)
     *
     * @return Preprocessed grayscale image (CV_8UC1)
     *
     * @note This method is called internally by detectEdges() for most algorithms
     *       (ROI_BASED handles preprocessing differently)
     */
    cv::Mat preprocess(const cv::Mat& input);

    /**
     * @brief Apply Canny edge detection
     *
     * Applies Canny edge detector with hysteresis thresholding.
     * Uses configuration parameters: canny_low_threshold, canny_high_threshold,
     * canny_aperture_size, and canny_l2_gradient.
     *
     * Algorithm: Canny is a multi-stage edge detector that:
     * 1. Applies Gaussian smoothing
     * 2. Computes intensity gradients
     * 3. Applies non-maximum suppression
     * 4. Uses hysteresis thresholding to track edges
     *
     * @param gray Preprocessed grayscale input image (CV_8UC1)
     *
     * @return Binary edge image (CV_8UC1, values 0 or 255)
     */
    cv::Mat applyCanny(const cv::Mat& gray);

    /**
     * @brief Apply Sobel edge detection
     *
     * Applies Sobel operator to compute image gradients in X and Y directions,
     * then combines them to produce edge magnitude. A fixed threshold (50) is
     * applied to create a binary edge image.
     *
     * Algorithm: Sobel uses convolution with derivative kernels to approximate
     * the gradient of the image intensity function.
     *
     * @param gray Preprocessed grayscale input image (CV_8UC1)
     *
     * @return Binary edge image (CV_8UC1, values 0 or 255)
     *
     * @note The threshold value (50) is hardcoded. Consider making it configurable
     *       for production use if Sobel is used frequently.
     */
    cv::Mat applySobel(const cv::Mat& gray);

    /**
     * @brief Apply Laplacian edge detection
     *
     * Applies Laplacian operator (second derivative) to detect edges.
     * A fixed threshold (50) is applied to create a binary edge image.
     *
     * Algorithm: Laplacian detects edges by finding zero-crossings in the
     * second derivative of the image. More sensitive to noise than Canny.
     *
     * @param gray Preprocessed grayscale input image (CV_8UC1)
     *
     * @return Binary edge image (CV_8UC1, values 0 or 255)
     *
     * @note The threshold value (50) is hardcoded. Consider making it configurable
     *       for production use if Laplacian is used frequently.
     */
    cv::Mat applyLaplacian(const cv::Mat& gray);

    /**
     * @brief Apply ROI-based edge detection using ArUco markers
     *
     * This is the primary edge detection method for checkerboard pattern detection.
     * It performs the following steps:
     * 1. Detects ArUco markers in the image
     * 2. Computes convex hull of all marker corners
     * 3. Expands the hull by roi_expansion pixels to capture checkerboard edges
     * 4. Creates exclusion mask for marker regions (with safety margin)
     * 5. Applies configured edge detection algorithm (roi_algorithm) to full image
     * 6. Masks out marker regions from the final result
     *
     * This approach ensures that:
     * - Only edges within the checkerboard region are detected
     * - ArUco marker edges are completely excluded from results
     * - The method is robust to marker placement and orientation
     *
     * @param input Input image (color or grayscale)
     *
     * @return Binary edge image (CV_8UC1) with edges only in ROI, markers excluded
     *
     * @note If no markers are detected, the entire image is used as ROI
     * @note Uses recursive call to detectEdges() with roi_algorithm (typically CANNY)
     */
    cv::Mat applyROIBased(const cv::Mat& input);

    /**
     * @brief Draw lines on an image (in-place modification)
     *
     * Draws a vector of lines on the provided image using the configured
     * edge color, thickness, and line type. Used for visualizing Hough line
     * detection results.
     *
     * @param image Image to draw on (modified in-place, must be CV_8UC3)
     * @param lines Vector of lines, each represented as (x1, y1, x2, y2)
     *
     * @note This method modifies the input image directly
     */
    void drawLines(cv::Mat& image, const std::vector<cv::Vec4i>& lines);

    /// Configuration parameters (mutable state)
    EdgeDetectorConfig config_;
};

}  // namespace EdgeDetection

#endif  // CHECKERBOARD_DETECTION_EDGE_DETECTOR_HPP

