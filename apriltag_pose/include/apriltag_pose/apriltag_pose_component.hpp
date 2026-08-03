// include/apriltag_pose/apriltag_pose_component.hpp

#ifndef APRILTAG_POSE__APRILTAG_POSE_COMPONENT_HPP_
#define APRILTAG_POSE__APRILTAG_POSE_COMPONENT_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <apriltag_pose_msgs/action/lookup_april_tag.hpp>
#include <apriltag_pose_msgs/action/lookup_april_tag_pose.hpp>
#include <apriltag_pose_msgs/msg/april_tag_pose.hpp>
#include <apriltag_pose_msgs/msg/april_tag_pose_array.hpp>
#include <apriltag_pose_msgs/srv/set_april_tag_config.hpp>
#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <builtin_interfaces/msg/duration.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

namespace apriltag_pose
{

class AprilTagPoseComponent : public rclcpp::Node
{
public:
  explicit AprilTagPoseComponent(const rclcpp::NodeOptions & options);
  ~AprilTagPoseComponent() override;

private:
  using LookupAprilTag = apriltag_pose_msgs::action::LookupAprilTag;
  using LookupAprilTagPose = apriltag_pose_msgs::action::LookupAprilTagPose;
  using SetAprilTagConfig = apriltag_pose_msgs::srv::SetAprilTagConfig;

  using RawGoalHandle = rclcpp_action::ServerGoalHandle<LookupAprilTag>;
  using PoseGoalHandle = rclcpp_action::ServerGoalHandle<LookupAprilTagPose>;

  struct StandaloneTagDefinition
  {
    std::int32_t id{0};
    double size{0.0};
    std::string name;
  };

  struct BundleTagDefinition
  {
    std::int32_t id{0};
    double size{0.0};
    tf2::Transform bundle_to_tag;
  };

  struct BundleDefinition
  {
    std::string name;
    std::vector<BundleTagDefinition> layout;
  };

  struct NamedPoseDefinition
  {
    enum class Type
    {
      STANDALONE,
      BUNDLE,
    };

    Type type{Type::STANDALONE};
    StandaloneTagDefinition standalone;
    BundleDefinition bundle;

    const std::string & name() const
    {
      return type == Type::STANDALONE ? standalone.name : bundle.name;
    }
  };

  struct TagConfiguration
  {
    std::string yaml;
    std::vector<StandaloneTagDefinition> standalone_tags;
    std::vector<BundleDefinition> bundles;
    std::unordered_map<std::string, std::size_t> standalone_index_by_name;
    std::unordered_map<std::string, std::size_t> bundle_index_by_name;
  };

  struct CachedDetectionArray
  {
    std::chrono::steady_clock::time_point received_at;
    apriltag_msgs::msg::AprilTagDetectionArray value;
  };

  struct RawMatch
  {
    apriltag_msgs::msg::AprilTagDetectionArray detection_array;
  };

  struct PoseMatch
  {
    apriltag_pose_msgs::msg::AprilTagPoseArray pose_array;
  };

  struct PoseEstimate
  {
    geometry_msgs::msg::Pose pose;
    double reprojection_error_rms{0.0};
  };

  struct ActiveRawGoal
  {
    std::shared_ptr<RawGoalHandle> handle;
    std::vector<std::int32_t> requested_ids;
    std::vector<std::int32_t> last_detected_ids;
    std::optional<RawMatch> match;
    std::chrono::steady_clock::time_point started_at;
    std::chrono::steady_clock::time_point last_feedback_at;
    std::chrono::nanoseconds cache_duration{0};
    std::chrono::nanoseconds lookup_timeout{0};
    bool matched_from_cache{false};
  };

  struct ActivePoseGoal
  {
    std::shared_ptr<PoseGoalHandle> handle;
    std::vector<NamedPoseDefinition> definitions;
    std::vector<std::string> last_detected_names;
    std::optional<PoseMatch> match;
    std::chrono::steady_clock::time_point started_at;
    std::chrono::steady_clock::time_point last_feedback_at;
    std::chrono::nanoseconds cache_duration{0};
    std::chrono::nanoseconds lookup_timeout{0};
    bool require_all{true};
    bool matched_from_cache{false};
  };

  void declare_parameters();
  bool load_parameters();
  bool configure_qos(
    rclcpp::QoS & qos,
    const std::string & reliability,
    const std::string & durability,
    const std::string & prefix) const;

  void run();
  void stop();

  bool parse_tag_config(
    const std::string & yaml,
    TagConfiguration & configuration,
    std::string & error) const;
  rcl_interfaces::msg::SetParametersResult parameter_callback(
    const std::vector<rclcpp::Parameter> & parameters);
  void set_config_service_callback(
    const std::shared_ptr<SetAprilTagConfig::Request> request,
    std::shared_ptr<SetAprilTagConfig::Response> response);
  std::shared_ptr<const TagConfiguration> get_configuration() const;

  void detection_callback(
    apriltag_msgs::msg::AprilTagDetectionArray::ConstSharedPtr message);
  void camera_info_callback(
    sensor_msgs::msg::CameraInfo::ConstSharedPtr message);
  void publish_pose_stream(
    const apriltag_msgs::msg::AprilTagDetectionArray & detections);
  void action_timer_callback();

  rclcpp_action::GoalResponse handle_raw_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const LookupAprilTag::Goal> goal);
  rclcpp_action::CancelResponse handle_raw_cancel(
    const std::shared_ptr<RawGoalHandle> handle);
  void handle_raw_accepted(const std::shared_ptr<RawGoalHandle> handle);

  rclcpp_action::GoalResponse handle_pose_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const LookupAprilTagPose::Goal> goal);
  rclcpp_action::CancelResponse handle_pose_cancel(
    const std::shared_ptr<PoseGoalHandle> handle);
  void handle_pose_accepted(const std::shared_ptr<PoseGoalHandle> handle);

  void process_raw_goal(std::chrono::steady_clock::time_point now);
  void process_pose_goal(std::chrono::steady_clock::time_point now);

  void prune_detection_cache_locked(
    std::chrono::steady_clock::time_point now);

  std::optional<RawMatch> find_raw_match_locked(
    const std::vector<std::int32_t> & ids,
    std::chrono::steady_clock::time_point oldest,
    std::chrono::steady_clock::time_point newest) const;
  std::optional<PoseMatch> find_pose_match_locked(
    const std::vector<NamedPoseDefinition> & definitions,
    bool require_all,
    std::chrono::steady_clock::time_point oldest,
    std::chrono::steady_clock::time_point newest) const;

  std::optional<sensor_msgs::msg::CameraInfo> get_camera_info_locked(
    const apriltag_msgs::msg::AprilTagDetectionArray & detections) const;

  std::optional<apriltag_pose_msgs::msg::AprilTagPoseArray>
  estimate_pose_array(
    const apriltag_msgs::msg::AprilTagDetectionArray & detections,
    const std::vector<NamedPoseDefinition> & definitions,
    bool require_all,
    const sensor_msgs::msg::CameraInfo & camera_info) const;

  std::optional<apriltag_pose_msgs::msg::AprilTagPose>
  estimate_named_pose(
    const apriltag_msgs::msg::AprilTagDetectionArray & detections,
    const NamedPoseDefinition & definition,
    const sensor_msgs::msg::CameraInfo & camera_info) const;

  std::optional<apriltag_pose_msgs::msg::AprilTagPose>
  estimate_tag_pose(
    const apriltag_msgs::msg::AprilTagDetectionArray & detections,
    const StandaloneTagDefinition & definition,
    const sensor_msgs::msg::CameraInfo & camera_info) const;

  std::optional<apriltag_pose_msgs::msg::AprilTagPose>
  estimate_bundle_pose(
    const apriltag_msgs::msg::AprilTagDetectionArray & detections,
    const BundleDefinition & definition,
    const sensor_msgs::msg::CameraInfo & camera_info) const;

  static bool solve_square_pose(
    double size,
    const apriltag_msgs::msg::AprilTagDetection & detection,
    const sensor_msgs::msg::CameraInfo & camera_info,
    PoseEstimate & estimate);
  static bool solve_pose(
    const std::vector<double> & object_points_xyz,
    const std::vector<double> & image_points_xy,
    const sensor_msgs::msg::CameraInfo & camera_info,
    PoseEstimate & estimate);
  bool passes_pose_quality(const PoseEstimate & estimate) const;
  void set_pose_with_covariance(
    const std_msgs::msg::Header & header,
    const PoseEstimate & estimate,
    geometry_msgs::msg::PoseWithCovarianceStamped & output) const;

  static std::optional<std::chrono::nanoseconds> duration_to_nanoseconds(
    const builtin_interfaces::msg::Duration & duration);
  static builtin_interfaces::msg::Duration nanoseconds_to_duration(
    std::chrono::nanoseconds duration);
  static std::vector<std::int32_t> make_unique_ids(
    const std::vector<std::int32_t> & ids);
  static std::vector<std::string> make_unique_names(
    const std::vector<std::string> & names);
  static std::vector<std::int32_t> get_detected_ids(
    const apriltag_msgs::msg::AprilTagDetectionArray & detections);
  static std::optional<apriltag_msgs::msg::AprilTagDetectionArray>
  select_detection_array(
    const apriltag_msgs::msg::AprilTagDetectionArray & detections,
    const std::vector<std::int32_t> & ids);
  static bool valid_camera_info(const sensor_msgs::msg::CameraInfo & message);
  static bool valid_pose(const geometry_msgs::msg::Pose & pose);

  std::string detection_topic_;
  std::string camera_info_topic_;
  std::string pose_topic_;
  std::string raw_action_name_;
  std::string pose_action_name_;
  std::string set_config_service_name_;
  std::string tag_config_yaml_;

  std::int64_t detection_qos_depth_{1};
  std::string detection_qos_reliability_;
  std::string detection_qos_durability_;
  std::int64_t camera_info_qos_depth_{10};
  std::string camera_info_qos_reliability_;
  std::string camera_info_qos_durability_;
  std::int64_t output_qos_depth_{10};
  std::string output_qos_reliability_;
  std::string output_qos_durability_;

  std::int64_t action_check_period_ms_{20};
  std::int64_t feedback_period_ms_{200};
  std::chrono::nanoseconds max_cache_duration_{0};
  bool require_camera_frame_match_{true};

  double max_reprojection_error_rms_{3.0};
  double base_position_variance_{0.0004};
  double base_rotation_variance_{0.0025};
  double depth_variance_multiplier_{4.0};
  double tilt_variance_multiplier_{2.0};
  double reprojection_variance_scale_{0.25};
  double distance_variance_scale_{0.10};

  rclcpp::CallbackGroup::SharedPtr detection_callback_group_;
  rclcpp::CallbackGroup::SharedPtr camera_callback_group_;
  rclcpp::CallbackGroup::SharedPtr action_callback_group_;
  rclcpp::CallbackGroup::SharedPtr service_callback_group_;

  rclcpp::Subscription<apriltag_msgs::msg::AprilTagDetectionArray>::SharedPtr
  detection_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr
  camera_info_subscription_;
  rclcpp::Publisher<apriltag_pose_msgs::msg::AprilTagPoseArray>::SharedPtr
  pose_publisher_;

  rclcpp_action::Server<LookupAprilTag>::SharedPtr raw_action_server_;
  rclcpp_action::Server<LookupAprilTagPose>::SharedPtr pose_action_server_;
  rclcpp::Service<SetAprilTagConfig>::SharedPtr set_config_service_;
  rclcpp::TimerBase::SharedPtr action_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
  parameter_callback_handle_;

  mutable std::mutex config_mutex_;
  std::shared_ptr<const TagConfiguration> configuration_;

  mutable std::mutex state_mutex_;
  std::deque<CachedDetectionArray> detection_cache_;
  std::optional<sensor_msgs::msg::CameraInfo> latest_camera_info_;
  std::optional<ActiveRawGoal> raw_goal_;
  std::optional<ActivePoseGoal> pose_goal_;
  std::optional<std::vector<NamedPoseDefinition>> pending_pose_definitions_;
  bool pending_pose_require_all_{true};

  std::atomic_bool raw_reserved_{false};
  std::atomic_bool pose_reserved_{false};
};

}  // namespace apriltag_pose

#endif  // APRILTAG_POSE__APRILTAG_POSE_COMPONENT_HPP_
