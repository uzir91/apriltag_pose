# apriltag_pose_msgs

ROS 2 Humble interfaces used by `apriltag_pose`.

## Actions

### `LookupAprilTag`

Returns raw `apriltag_msgs/msg/AprilTagDetectionArray` data.

- `ids: []`: return the newest non-empty array.
- `ids: [1, 2]`: require IDs 1 and 2 in the same array.

### `LookupAprilTagPose`

Returns metric poses by configured name. A name may identify either:

- one configured standalone tag, or
- one configured physical tag bundle.

- `names: []`: return every configured pose solvable in one camera frame.
- `names: ["dock_left", "dock_bundle"]`: require both named poses in one frame.

Both actions use:

```text
T - cache_duration  ->  T  ->  T + lookup_timeout
       history                    future
```

## Messages

### `AprilTagPose`

One combined named pose:

```text
name
pose  # geometry_msgs/PoseWithCovarianceStamped
sizes[]
detections
reprojection_error_rms
```

For a standalone tag:

```text
sizes.size() == 1
detections.detections.size() == 1
```

For a bundle, `sizes[i]` corresponds to `detections.detections[i]`.

### `AprilTagPoseArray`

A list of standalone-tag and bundle poses solved from one camera frame.

## Service

`SetAprilTagConfig` accepts serialized YAML and reports the active standalone-tag
and bundle counts.

The stamped pose owns the authoritative timestamp and frame. RMS reprojection
error is in pixels. Pose producers should not use an all-zero covariance.
