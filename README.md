# apriltag_pose bundle

This bundle contains two ROS 2 Humble packages:

```text
apriltag_pose_msgs/  # two actions, combined pose messages, config service
apriltag_pose/      # component, standalone node, pose solver, pose stream
```

Copy both directories directly into the workspace `src` directory.

The interface provides:

1. raw AprilTag lookup by detector ID list
2. named pose lookup for standalone tags and physical bundles
3. one quality-filtered continuous combined named-pose stream
4. serialized-YAML configuration through a parameter and service

See `apriltag_pose/README.md` for configuration, behavior, build, and examples.

Pose outputs use `geometry_msgs/PoseWithCovarianceStamped`, include RMS pixel
reprojection error, and reject results above the configured quality limit.
