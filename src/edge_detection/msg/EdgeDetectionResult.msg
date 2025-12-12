# EdgeDetectionResult.msg
#
# Custom message type for comprehensive edge detection results.
# This message encapsulates all outputs from the edge detection pipeline,
# including images, pixel coordinates, statistics, and metadata.
#
# Typical Usage:
#   - Published by edge detection nodes as a complete result package
#   - Contains both binary edge data and visualization for debugging
#   - Includes performance metrics and algorithm information

# Standard ROS header with timestamp and coordinate frame
# - stamp: Time when edge detection was performed
# - frame_id: Coordinate frame of the input image (e.g., "camera_color_optical_frame")
Header header

# Binary edge image (single channel, CV_8UC1)
# - Pixel values: 0 (no edge) or 255 (edge)
# - Same dimensions as input image
# - Can be used for further processing or analysis
sensor_msgs/Image edges_image

# Visualization image with green edges overlaid on original image (BGR color)
# - Useful for visual inspection, debugging, and presentations
# - Same dimensions as input image
# - Edge pixels are highlighted in green (0, 255, 0)
sensor_msgs/Image visualization_image

# 2D pixel coordinates of all detected edge pixels
# - Each Point contains: x (column/u), y (row/v), z (always 0 for 2D)
# - Can be used for 3D projection with depth data
# - Array length equals edge_count
geometry_msgs/Point[] edge_pixels

# Total number of edge pixels detected
# - Equals length of edge_pixels array
# - Useful for quick statistics without iterating through array
int32 edge_count

# Algorithm used for edge detection
# - Possible values: "canny", "sobel", "laplacian", "hough_lines", "roi_based"
# - Useful for logging and result comparison
string algorithm

# Processing time in milliseconds
# - Measures time from input to output (excluding I/O)
# - Useful for performance monitoring and optimization
float32 processing_time_ms

# Success flag indicating whether edge detection completed successfully
# - true: Detection succeeded, all fields are valid
# - false: Detection failed, check message field for error details
bool success

# Status or error message
# - On success: Descriptive status (e.g., "Edge detection successful")
# - On failure: Detailed error description for debugging
string message

