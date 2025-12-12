# EdgePoint3D.msg
#
# Custom message type for a 3D edge point with associated metadata.
# This message represents a single edge pixel that has been projected from
# 2D image space to 3D world coordinates using depth information and camera intrinsics.
#
# Typical Usage:
#   - Represents individual points in a 3D edge point cloud
#   - Contains both 2D and 3D representations for traceability
#   - Includes depth and intensity for additional analysis

# 3D coordinates in the camera coordinate frame (meters)
# - x: Horizontal position (right is positive)
# - y: Vertical position (down is positive in optical frame)
# - z: Depth (forward is positive)
# Computed using pinhole camera model: X = (u - cx) * Z / fx, Y = (v - cy) * Z / fy
geometry_msgs/Point point

# Original 2D pixel coordinates in the image (pixels)
# - x: Column coordinate (u)
# - y: Row coordinate (v)
# - z: Always 0 (not used for 2D pixels)
# Useful for tracing back to the original image location
geometry_msgs/Point pixel

# Depth value at this pixel in meters
# - Extracted from the depth image at pixel location (u, v)
# - Same as point.z, but stored separately for convenience
# - Valid range typically 0.1 to 10.0 meters (depends on camera)
float32 depth

# Grayscale intensity at this pixel (0-255)
# - Extracted from the grayscale or RGB image at pixel location (u, v)
# - Can be used for intensity-based filtering or analysis
# - 0 = black, 255 = white
uint8 intensity

