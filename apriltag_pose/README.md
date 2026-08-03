# apriltag_pose

ROS 2 Humble component and standalone node for cached AprilTag lookup, named
standalone-tag pose estimation, and physical tag-bundle pose estimation.

The package follows the project C++ node template:

- composable component
- standalone executable
- multithreaded executor
- separate subscription, action, and service callback groups
- YAML parameter file
- Python and YAML launch files
- runtime validated serialized-YAML configuration

## Inputs

```text
detections
  apriltag_msgs/msg/AprilTagDetectionArray

camera_info
  sensor_msgs/msg/CameraInfo
```

The raw action only requires `detections`. Pose calculation uses:

```text
AprilTag pixel corners
+ CameraInfo.P intrinsics
+ configured physical tag size/layout
```

The image topic is not required.

## Actions

### Raw lookup

```text
lookup_apriltag
apriltag_pose_msgs/action/LookupAprilTag
```

Goal selector:

```text
int32[] ids
```

- Empty `ids`: return the newest non-empty detection array.
- Non-empty `ids`: all IDs must appear in the same detection array.

### Named pose lookup

```text
lookup_apriltag_pose
apriltag_pose_msgs/action/LookupAprilTagPose
```

Goal selector:

```text
string[] names
```

A name may identify either a standalone tag or a physical bundle. Names are
resolved from `tag_config_yaml`.

- Empty `names`: return all configured poses solvable from one frame.
- Non-empty `names`: every requested name must be solved from one frame.
- Unknown names are rejected when the goal is received.
- Configuration is snapshotted when the goal is accepted. Runtime updates do
  not alter an active goal.

## Time range

Both actions use:

```text
Goal accepted at T

history: T - cache_duration  -> T
future:                       T -> T + lookup_timeout
```

History is searched newest to oldest. Detections from different camera frames
or timestamps are never merged into one action result.

## Combined pose message

```text
apriltag_pose_msgs/msg/AprilTagPose
```

```text
string name
geometry_msgs/PoseWithCovarianceStamped pose
float64[] sizes
apriltag_msgs/AprilTagDetectionArray detections
float64 reprojection_error_rms
```

Standalone tag result:

```text
name: dock_left
sizes: [0.07]
detections.detections: [tag ID 1]
pose: camera -> tag
```

Bundle result:

```text
name: dock_bundle
sizes: [0.07, 0.07]
detections.detections: [tag ID 1, tag ID 2]
pose: camera -> bundle
```

For every result:

```text
sizes[i] corresponds to detections.detections[i]
pose.header is the authoritative timestamp and camera frame
reprojection_error_rms is measured in pixels; lower is better
```

## Pose quality filtering and covariance

Every PnP result is reprojected into the image and compared with the detected
corners. The node calculates RMS pixel error across all corners actually used.

```text
RMS <= pose_quality.max_reprojection_error_rms
  stream: publish pose
  action: pose may satisfy the goal

RMS > limit
  stream: skip pose
  action: keep searching until lookup_timeout
```

The pose uses `geometry_msgs/PoseWithCovarianceStamped`. Covariance is non-zero
and increases heuristically with reprojection RMS and camera-to-pose distance.
The diagonal order is `x, y, z, roll, pitch, yaw`; depth and tilt can use larger
configured multipliers. This covariance is a conservative weighting model, not
a full calibration-derived PnP Jacobian covariance.

A bundle may still be solved from one visible layout tag. When multiple layout
tags are visible, all visible corners are tried in one combined PnP solve. If
that solve is degenerate or fails the RMS limit, the valid individual tag with
the lowest RMS is used as the bundle-pose fallback.

## Continuous pose stream

```text
apriltag_poses
apriltag_pose_msgs/msg/AprilTagPoseArray
```

One array contains every configured standalone-tag and bundle pose solvable from
the current `AprilTagDetectionArray` frame.

The stream and pose action use the same message type and pose solver.

## Configuration

`config/apriltag_pose.yaml` contains a serialized YAML parameter:

```yaml
tag_config_yaml: |
  standalone_tags:
    - {id: 1, size: 0.07, name: "dock_left"}
    - {id: 2, size: 0.07, name: "dock_right"}

  tag_bundles:
    - name: "dock_bundle"
      layout:
        - {id: 1, size: 0.07, x: -0.05, y: 0.0, z: 0.0, qw: 1.0}
        - {id: 2, size: 0.07, x:  0.05, y: 0.0, z: 0.0, qw: 1.0}
```

Rules:

- Every standalone tag requires `id`, `size`, and `name`.
- Standalone IDs must be unique.
- Every bundle requires a non-empty `name` and `layout`.
- Names are globally unique across standalone tags and bundles.
- A bundle layout cannot repeat an ID.
- Sizes must be finite and greater than zero.
- Bundle positions and quaternions must be finite.
- A zero-length quaternion is rejected.
- Valid quaternions are normalized when loaded.
- Layout transforms mean `bundle_frame -> tag_frame`.

## Runtime configuration update

### Parameter

```bash
ros2 param set /apriltag_pose tag_config_yaml "$(cat tags.yaml)"
```

### Service

```text
set_apriltag_config
apriltag_pose_msgs/srv/SetAprilTagConfig
```

```bash
ros2 service call \
  /set_apriltag_config \
  apriltag_pose_msgs/srv/SetAprilTagConfig \
  "{yaml: 'standalone_tags: [{id: 1, size: 0.07, name: dock_left}]\ntag_bundles: []'}"
```

Updates are atomic:

1. Parse into a temporary configuration.
2. Validate all definitions.
3. Build temporary lookup maps.
4. Replace the active configuration only after full success.

A rejected update leaves the previous configuration active. Runtime parameter
changes are not automatically written back to the source YAML file.

## Parameters

| Parameter | Default |
|---|---|
| `input.detection_topic` | `detections` |
| `input.camera_info_topic` | `camera_info` |
| `output.pose_topic` | `apriltag_poses` |
| `action.raw_name` | `lookup_apriltag` |
| `action.pose_name` | `lookup_apriltag_pose` |
| `action.check_period_ms` | `20` |
| `action.feedback_period_ms` | `200` |
| `action.max_cache_duration_sec` | `10.0` |
| `service.set_config_name` | `set_apriltag_config` |
| `require_camera_frame_match` | `true` |
| `pose_quality.max_reprojection_error_rms` | `3.0` px |
| `pose_quality.base_position_variance` | `0.0004` |
| `pose_quality.base_rotation_variance` | `0.0025` |
| `pose_quality.depth_variance_multiplier` | `4.0` |
| `pose_quality.tilt_variance_multiplier` | `2.0` |
| `pose_quality.reprojection_variance_scale` | `0.25` |
| `pose_quality.distance_variance_scale` | `0.10` |
| `tag_config_yaml` | empty definitions |

## Build

```bash
cd ~/colcon_ws

rosdep install \
  --from-paths \
    src/apriltag_pose \
    src/apriltag_pose_msgs \
  --ignore-src \
  -r \
  -y

colcon build --packages-up-to apriltag_pose
source install/setup.bash
```

## Run

Standalone node:

```bash
ros2 launch apriltag_pose apriltag_pose_node.launch.py
```

Composable component container:

```bash
ros2 launch apriltag_pose apriltag_pose_component.launch.py
```

## Examples

Raw IDs 1 and 2, with two seconds of history and five seconds of future wait:

```bash
ros2 action send_goal \
  /lookup_apriltag \
  apriltag_pose_msgs/action/LookupAprilTag \
  "{
    cache_duration: {sec: 2, nanosec: 0},
    lookup_timeout: {sec: 5, nanosec: 0},
    ids: [1, 2]
  }" \
  --feedback
```

Named standalone tag and bundle in one pose request:

```bash
ros2 action send_goal \
  /lookup_apriltag_pose \
  apriltag_pose_msgs/action/LookupAprilTagPose \
  "{
    cache_duration: {sec: 2, nanosec: 0},
    lookup_timeout: {sec: 5, nanosec: 0},
    names: [dock_left, dock_bundle]
  }" \
  --feedback
```

Observe the combined stream:

```bash
ros2 topic echo /apriltag_poses
```
