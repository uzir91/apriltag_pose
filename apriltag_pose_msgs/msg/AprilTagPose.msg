# Metric pose of one configured standalone tag or physical tag bundle.
# For a standalone tag, sizes and detections.detections contain one element.
# For a bundle, sizes[i] corresponds to detections.detections[i].
string name
geometry_msgs/PoseWithCovarianceStamped pose
float64[] sizes
apriltag_msgs/AprilTagDetectionArray detections
# RMS pixel distance between detected corners and corners reprojected from pose.
float64 reprojection_error_rms
