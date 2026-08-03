// src/apriltag_pose/apriltag_pose_component.cpp

#include "apriltag_pose/apriltag_pose_component.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <utility>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <yaml-cpp/yaml.h>

namespace apriltag_pose
{

namespace
{

constexpr std::uint32_t NANOSECONDS_PER_SECOND = 1000000000U;
constexpr double QUATERNION_EPSILON = 1.0e-12;

bool finite_value(double value)
{
  return std::isfinite(value);
}

std::string normalized_policy(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(),
    [](unsigned char character) {
      if (character == '-') {
        return '_';
      }
      return static_cast<char>(std::tolower(character));
    });
  return value;
}

const apriltag_msgs::msg::AprilTagDetection * find_detection(
  const apriltag_msgs::msg::AprilTagDetectionArray & detections,
  std::int32_t id)
{
  const auto iterator = std::find_if(
    detections.detections.begin(), detections.detections.end(),
    [id](const auto & detection) {return detection.id == id;});

  if (iterator == detections.detections.end()) {
    return nullptr;
  }
  return &(*iterator);
}

bool pose_from_rvec_tvec(
  const cv::Mat & rvec,
  const cv::Mat & tvec,
  geometry_msgs::msg::Pose & pose)
{
  cv::Mat rotation_matrix;
  cv::Rodrigues(rvec, rotation_matrix);

  if (rotation_matrix.rows != 3 || rotation_matrix.cols != 3 ||
    tvec.total() < 3)
  {
    return false;
  }

  tf2::Matrix3x3 rotation(
    rotation_matrix.at<double>(0, 0), rotation_matrix.at<double>(0, 1),
    rotation_matrix.at<double>(0, 2), rotation_matrix.at<double>(1, 0),
    rotation_matrix.at<double>(1, 1), rotation_matrix.at<double>(1, 2),
    rotation_matrix.at<double>(2, 0), rotation_matrix.at<double>(2, 1),
    rotation_matrix.at<double>(2, 2));

  tf2::Quaternion quaternion;
  rotation.getRotation(quaternion);
  quaternion.normalize();

  pose.position.x = tvec.at<double>(0);
  pose.position.y = tvec.at<double>(1);
  pose.position.z = tvec.at<double>(2);
  pose.orientation.x = quaternion.x();
  pose.orientation.y = quaternion.y();
  pose.orientation.z = quaternion.z();
  pose.orientation.w = quaternion.w();

  return finite_value(pose.position.x) && finite_value(pose.position.y) &&
         finite_value(pose.position.z) && finite_value(pose.orientation.x) &&
         finite_value(pose.orientation.y) && finite_value(pose.orientation.z) &&
         finite_value(pose.orientation.w);
}

cv::Matx33d camera_matrix_from_info(
  const sensor_msgs::msg::CameraInfo & camera_info)
{
  cv::Matx33d camera_matrix = cv::Matx33d::eye();
  camera_matrix(0, 0) = camera_info.p[0];
  camera_matrix(1, 1) = camera_info.p[5];
  camera_matrix(0, 2) = camera_info.p[2];
  camera_matrix(1, 2) = camera_info.p[6];
  return camera_matrix;
}

double calculate_reprojection_error_rms(
  const std::vector<cv::Point3d> & object_points,
  const std::vector<cv::Point2d> & image_points,
  const cv::Mat & rvec,
  const cv::Mat & tvec,
  const sensor_msgs::msg::CameraInfo & camera_info)
{
  if (object_points.empty() || object_points.size() != image_points.size()) {
    return std::numeric_limits<double>::infinity();
  }

  std::vector<cv::Point2d> projected_points;
  try {
    cv::projectPoints(
      object_points,
      rvec,
      tvec,
      camera_matrix_from_info(camera_info),
      cv::noArray(),
      projected_points);
  } catch (const cv::Exception &) {
    return std::numeric_limits<double>::infinity();
  }

  if (projected_points.size() != image_points.size()) {
    return std::numeric_limits<double>::infinity();
  }

  double squared_error_sum = 0.0;
  for (std::size_t index = 0; index < image_points.size(); ++index) {
    const double dx = projected_points[index].x - image_points[index].x;
    const double dy = projected_points[index].y - image_points[index].y;
    squared_error_sum += dx * dx + dy * dy;
  }

  return std::sqrt(
    squared_error_sum / static_cast<double>(image_points.size()));
}

geometry_msgs::msg::Pose transform_to_pose(const tf2::Transform & transform)
{
  geometry_msgs::msg::Pose pose;
  const auto & origin = transform.getOrigin();
  const auto & rotation = transform.getRotation();
  pose.position.x = origin.x();
  pose.position.y = origin.y();
  pose.position.z = origin.z();
  pose.orientation.x = rotation.x();
  pose.orientation.y = rotation.y();
  pose.orientation.z = rotation.z();
  pose.orientation.w = rotation.w();
  return pose;
}

tf2::Transform pose_to_transform(const geometry_msgs::msg::Pose & pose)
{
  tf2::Quaternion rotation(
    pose.orientation.x,
    pose.orientation.y,
    pose.orientation.z,
    pose.orientation.w);
  rotation.normalize();

  return tf2::Transform(
    rotation,
    tf2::Vector3(
      pose.position.x,
      pose.position.y,
      pose.position.z));
}

}  // namespace

AprilTagPoseComponent::AprilTagPoseComponent(
  const rclcpp::NodeOptions & options)
: rclcpp::Node("apriltag_pose", options)
{
  declare_parameters();

  if (!load_parameters()) {
    throw std::invalid_argument("Invalid apriltag_pose parameters");
  }

  run();

  RCLCPP_INFO(
    get_logger(),
    "AprilTag action component started: raw='%s', pose='%s'",
    raw_action_name_.c_str(),
    pose_action_name_.c_str());
}

AprilTagPoseComponent::~AprilTagPoseComponent()
{
  stop();
}

void AprilTagPoseComponent::declare_parameters()
{
  declare_parameter<std::string>("input.detection_topic", "detections");
  declare_parameter<std::string>("input.camera_info_topic", "camera_info");

  declare_parameter<std::string>("output.pose_topic", "apriltag_poses");

  declare_parameter<std::string>("action.raw_name", "lookup_apriltag");
  declare_parameter<std::string>("action.pose_name", "lookup_apriltag_pose");
  declare_parameter<std::int64_t>("action.check_period_ms", 20);
  declare_parameter<std::int64_t>("action.feedback_period_ms", 200);
  declare_parameter<double>("action.max_cache_duration_sec", 10.0);

  declare_parameter<std::string>(
    "service.set_config_name", "set_apriltag_config");

  declare_parameter<bool>("require_camera_frame_match", true);

  declare_parameter<double>(
    "pose_quality.max_reprojection_error_rms", 3.0);
  declare_parameter<double>(
    "pose_quality.base_position_variance", 0.0004);
  declare_parameter<double>(
    "pose_quality.base_rotation_variance", 0.0025);
  declare_parameter<double>(
    "pose_quality.depth_variance_multiplier", 4.0);
  declare_parameter<double>(
    "pose_quality.tilt_variance_multiplier", 2.0);
  declare_parameter<double>(
    "pose_quality.reprojection_variance_scale", 0.25);
  declare_parameter<double>(
    "pose_quality.distance_variance_scale", 0.10);

  declare_parameter<std::int64_t>("input.detection_qos.depth", 1);
  declare_parameter<std::string>(
    "input.detection_qos.reliability", "reliable");
  declare_parameter<std::string>(
    "input.detection_qos.durability", "volatile");

  declare_parameter<std::int64_t>("input.camera_info_qos.depth", 10);
  declare_parameter<std::string>(
    "input.camera_info_qos.reliability", "best_effort");
  declare_parameter<std::string>(
    "input.camera_info_qos.durability", "volatile");

  declare_parameter<std::int64_t>("output.qos.depth", 10);
  declare_parameter<std::string>("output.qos.reliability", "reliable");
  declare_parameter<std::string>("output.qos.durability", "volatile");

  declare_parameter<std::string>(
    "tag_config_yaml",
    "standalone_tags: []\ntag_bundles: []\n");
}

bool AprilTagPoseComponent::load_parameters()
{
  detection_topic_ = get_parameter("input.detection_topic").as_string();
  camera_info_topic_ = get_parameter("input.camera_info_topic").as_string();
  pose_topic_ = get_parameter("output.pose_topic").as_string();

  raw_action_name_ = get_parameter("action.raw_name").as_string();
  pose_action_name_ = get_parameter("action.pose_name").as_string();
  action_check_period_ms_ = get_parameter("action.check_period_ms").as_int();
  feedback_period_ms_ = get_parameter("action.feedback_period_ms").as_int();

  const double max_cache_duration_sec =
    get_parameter("action.max_cache_duration_sec").as_double();

  set_config_service_name_ =
    get_parameter("service.set_config_name").as_string();
  require_camera_frame_match_ =
    get_parameter("require_camera_frame_match").as_bool();

  max_reprojection_error_rms_ = get_parameter(
    "pose_quality.max_reprojection_error_rms").as_double();
  base_position_variance_ = get_parameter(
    "pose_quality.base_position_variance").as_double();
  base_rotation_variance_ = get_parameter(
    "pose_quality.base_rotation_variance").as_double();
  depth_variance_multiplier_ = get_parameter(
    "pose_quality.depth_variance_multiplier").as_double();
  tilt_variance_multiplier_ = get_parameter(
    "pose_quality.tilt_variance_multiplier").as_double();
  reprojection_variance_scale_ = get_parameter(
    "pose_quality.reprojection_variance_scale").as_double();
  distance_variance_scale_ = get_parameter(
    "pose_quality.distance_variance_scale").as_double();

  detection_qos_depth_ = get_parameter("input.detection_qos.depth").as_int();
  detection_qos_reliability_ =
    get_parameter("input.detection_qos.reliability").as_string();
  detection_qos_durability_ =
    get_parameter("input.detection_qos.durability").as_string();

  camera_info_qos_depth_ =
    get_parameter("input.camera_info_qos.depth").as_int();
  camera_info_qos_reliability_ =
    get_parameter("input.camera_info_qos.reliability").as_string();
  camera_info_qos_durability_ =
    get_parameter("input.camera_info_qos.durability").as_string();

  output_qos_depth_ = get_parameter("output.qos.depth").as_int();
  output_qos_reliability_ =
    get_parameter("output.qos.reliability").as_string();
  output_qos_durability_ =
    get_parameter("output.qos.durability").as_string();

  tag_config_yaml_ = get_parameter("tag_config_yaml").as_string();

  if (detection_topic_.empty() || camera_info_topic_.empty() ||
    pose_topic_.empty() || raw_action_name_.empty() ||
    pose_action_name_.empty() || set_config_service_name_.empty())
  {
    RCLCPP_ERROR(
      get_logger(),
      "Input, output, action, and service names must not be empty");
    return false;
  }

  if (raw_action_name_ == pose_action_name_) {
    RCLCPP_ERROR(get_logger(), "The two action names must be different");
    return false;
  }

  if (!finite_value(max_cache_duration_sec) || max_cache_duration_sec < 0.0) {
    RCLCPP_ERROR(
      get_logger(),
      "action.max_cache_duration_sec must be finite and non-negative");
    return false;
  }

  if (!finite_value(max_reprojection_error_rms_) ||
    max_reprojection_error_rms_ <= 0.0 ||
    !finite_value(base_position_variance_) ||
    base_position_variance_ <= 0.0 ||
    !finite_value(base_rotation_variance_) ||
    base_rotation_variance_ <= 0.0 ||
    !finite_value(depth_variance_multiplier_) ||
    depth_variance_multiplier_ <= 0.0 ||
    !finite_value(tilt_variance_multiplier_) ||
    tilt_variance_multiplier_ <= 0.0 ||
    !finite_value(reprojection_variance_scale_) ||
    reprojection_variance_scale_ < 0.0 ||
    !finite_value(distance_variance_scale_) ||
    distance_variance_scale_ < 0.0)
  {
    RCLCPP_ERROR(
      get_logger(),
      "Pose-quality limits and variances are invalid");
    return false;
  }

  if (action_check_period_ms_ <= 0 || feedback_period_ms_ <= 0 ||
    detection_qos_depth_ <= 0 || camera_info_qos_depth_ <= 0 ||
    output_qos_depth_ <= 0)
  {
    RCLCPP_ERROR(
      get_logger(),
      "Action periods and QoS depths must be greater than zero");
    return false;
  }

  max_cache_duration_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(max_cache_duration_sec));

  rclcpp::QoS detection_qos(
    rclcpp::KeepLast(static_cast<std::size_t>(detection_qos_depth_)));
  rclcpp::QoS camera_info_qos(
    rclcpp::KeepLast(static_cast<std::size_t>(camera_info_qos_depth_)));
  rclcpp::QoS output_qos(
    rclcpp::KeepLast(static_cast<std::size_t>(output_qos_depth_)));

  if (!configure_qos(
      detection_qos,
      detection_qos_reliability_,
      detection_qos_durability_,
      "input.detection_qos") ||
    !configure_qos(
      camera_info_qos,
      camera_info_qos_reliability_,
      camera_info_qos_durability_,
      "input.camera_info_qos") ||
    !configure_qos(
      output_qos,
      output_qos_reliability_,
      output_qos_durability_,
      "output.qos"))
  {
    return false;
  }

  TagConfiguration parsed_configuration;
  std::string error;
  if (!parse_tag_config(tag_config_yaml_, parsed_configuration, error)) {
    RCLCPP_ERROR(
      get_logger(),
      "Invalid tag_config_yaml: %s",
      error.c_str());
    return false;
  }

  configuration_ =
    std::make_shared<const TagConfiguration>(std::move(parsed_configuration));

  RCLCPP_INFO(
    get_logger(),
    "Loaded %zu standalone tags and %zu tag bundles",
    configuration_->standalone_tags.size(),
    configuration_->bundles.size());
  RCLCPP_INFO(
    get_logger(),
    "Pose quality filter: reprojection RMS <= %.3f px",
    max_reprojection_error_rms_);

  return true;
}

bool AprilTagPoseComponent::configure_qos(
  rclcpp::QoS & qos,
  const std::string & reliability,
  const std::string & durability,
  const std::string & prefix) const
{
  const auto normalized_reliability = normalized_policy(reliability);
  const auto normalized_durability = normalized_policy(durability);

  if (normalized_reliability == "reliable") {
    qos.reliable();
  } else if (normalized_reliability == "best_effort") {
    qos.best_effort();
  } else if (normalized_reliability == "system_default") {
    qos.reliability(RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT);
  } else {
    RCLCPP_ERROR(
      get_logger(),
      "%s.reliability must be reliable, best_effort, or system_default",
      prefix.c_str());
    return false;
  }

  if (normalized_durability == "volatile") {
    qos.durability_volatile();
  } else if (normalized_durability == "transient_local") {
    qos.transient_local();
  } else if (normalized_durability == "system_default") {
    qos.durability(RMW_QOS_POLICY_DURABILITY_SYSTEM_DEFAULT);
  } else {
    RCLCPP_ERROR(
      get_logger(),
      "%s.durability must be volatile, transient_local, or system_default",
      prefix.c_str());
    return false;
  }

  return true;
}

void AprilTagPoseComponent::run()
{
  detection_callback_group_ = create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  camera_callback_group_ = create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  action_callback_group_ = create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  service_callback_group_ = create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::QoS detection_qos(
    rclcpp::KeepLast(static_cast<std::size_t>(detection_qos_depth_)));
  configure_qos(
    detection_qos,
    detection_qos_reliability_,
    detection_qos_durability_,
    "input.detection_qos");

  rclcpp::SubscriptionOptions detection_options;
  detection_options.callback_group = detection_callback_group_;
  detection_subscription_ =
    create_subscription<apriltag_msgs::msg::AprilTagDetectionArray>(
    detection_topic_,
    detection_qos,
    [this](
      apriltag_msgs::msg::AprilTagDetectionArray::ConstSharedPtr message)
    {
      detection_callback(message);
    },
    detection_options);

  rclcpp::QoS camera_info_qos(
    rclcpp::KeepLast(static_cast<std::size_t>(camera_info_qos_depth_)));
  configure_qos(
    camera_info_qos,
    camera_info_qos_reliability_,
    camera_info_qos_durability_,
    "input.camera_info_qos");

  rclcpp::SubscriptionOptions camera_options;
  camera_options.callback_group = camera_callback_group_;
  camera_info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic_,
    camera_info_qos,
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message)
    {
      camera_info_callback(message);
    },
    camera_options);

  rclcpp::QoS output_qos(
    rclcpp::KeepLast(static_cast<std::size_t>(output_qos_depth_)));
  configure_qos(
    output_qos,
    output_qos_reliability_,
    output_qos_durability_,
    "output.qos");

  pose_publisher_ =
    create_publisher<apriltag_pose_msgs::msg::AprilTagPoseArray>(
    pose_topic_, output_qos);

  using namespace std::placeholders;

  raw_action_server_ = rclcpp_action::create_server<LookupAprilTag>(
    get_node_base_interface(),
    get_node_clock_interface(),
    get_node_logging_interface(),
    get_node_waitables_interface(),
    raw_action_name_,
    std::bind(&AprilTagPoseComponent::handle_raw_goal, this, _1, _2),
    std::bind(&AprilTagPoseComponent::handle_raw_cancel, this, _1),
    std::bind(&AprilTagPoseComponent::handle_raw_accepted, this, _1),
    rcl_action_server_get_default_options(),
    action_callback_group_);

  pose_action_server_ = rclcpp_action::create_server<LookupAprilTagPose>(
    get_node_base_interface(),
    get_node_clock_interface(),
    get_node_logging_interface(),
    get_node_waitables_interface(),
    pose_action_name_,
    std::bind(&AprilTagPoseComponent::handle_pose_goal, this, _1, _2),
    std::bind(&AprilTagPoseComponent::handle_pose_cancel, this, _1),
    std::bind(&AprilTagPoseComponent::handle_pose_accepted, this, _1),
    rcl_action_server_get_default_options(),
    action_callback_group_);

  set_config_service_ = create_service<SetAprilTagConfig>(
    set_config_service_name_,
    [this](
      const std::shared_ptr<SetAprilTagConfig::Request> request,
      std::shared_ptr<SetAprilTagConfig::Response> response)
    {
      set_config_service_callback(request, response);
    },
    rmw_qos_profile_services_default,
    service_callback_group_);

  parameter_callback_handle_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & parameters)
    {
      return parameter_callback(parameters);
    });

  action_timer_ = create_wall_timer(
    std::chrono::milliseconds(action_check_period_ms_),
    [this]() {action_timer_callback();},
    action_callback_group_);
}

void AprilTagPoseComponent::stop()
{
  parameter_callback_handle_.reset();

  if (action_timer_) {
    action_timer_->cancel();
  }

  action_timer_.reset();
  set_config_service_.reset();
  raw_action_server_.reset();
  pose_action_server_.reset();
  detection_subscription_.reset();
  camera_info_subscription_.reset();
  pose_publisher_.reset();

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    raw_goal_.reset();
    pose_goal_.reset();
    pending_pose_definitions_.reset();
    detection_cache_.clear();
    latest_camera_info_.reset();
  }

  raw_reserved_.store(false, std::memory_order_release);
  pose_reserved_.store(false, std::memory_order_release);

  detection_callback_group_.reset();
  camera_callback_group_.reset();
  action_callback_group_.reset();
  service_callback_group_.reset();
}

bool AprilTagPoseComponent::parse_tag_config(
  const std::string & yaml,
  TagConfiguration & configuration,
  std::string & error) const
{
  TagConfiguration parsed;
  parsed.yaml = yaml;

  try {
    const YAML::Node root = YAML::Load(yaml);
    if (!root || !root.IsMap()) {
      error = "Root must be a YAML map";
      return false;
    }

    std::set<std::string> global_names;

    const YAML::Node standalone_tags = root["standalone_tags"];
    if (standalone_tags) {
      if (!standalone_tags.IsSequence()) {
        error = "standalone_tags must be a sequence";
        return false;
      }

      std::set<std::int32_t> ids;
      for (std::size_t index = 0; index < standalone_tags.size(); ++index) {
        const YAML::Node item = standalone_tags[index];
        if (!item.IsMap() || !item["id"] || !item["size"] || !item["name"]) {
          error = "Every standalone tag requires id, size, and name";
          return false;
        }

        StandaloneTagDefinition definition;
        definition.id = item["id"].as<std::int32_t>();
        definition.size = item["size"].as<double>();
        definition.name = item["name"].as<std::string>();

        if (definition.id < 0) {
          error = "Standalone tag IDs must be non-negative";
          return false;
        }
        if (!finite_value(definition.size) || definition.size <= 0.0) {
          error = "Standalone tag sizes must be finite and greater than zero";
          return false;
        }
        if (definition.name.empty()) {
          error = "Standalone tag names must not be empty";
          return false;
        }
        if (!ids.insert(definition.id).second) {
          error = "Duplicate standalone tag ID: " +
            std::to_string(definition.id);
          return false;
        }
        if (!global_names.insert(definition.name).second) {
          error = "Duplicate configured pose name: " + definition.name;
          return false;
        }

        parsed.standalone_index_by_name[definition.name] =
          parsed.standalone_tags.size();
        parsed.standalone_tags.push_back(std::move(definition));
      }
    }

    const YAML::Node tag_bundles = root["tag_bundles"];
    if (tag_bundles) {
      if (!tag_bundles.IsSequence()) {
        error = "tag_bundles must be a sequence";
        return false;
      }

      for (std::size_t bundle_index = 0;
        bundle_index < tag_bundles.size(); ++bundle_index)
      {
        const YAML::Node bundle_node = tag_bundles[bundle_index];
        if (!bundle_node.IsMap() || !bundle_node["name"] ||
          !bundle_node["layout"])
        {
          error = "Every tag bundle requires name and layout";
          return false;
        }

        BundleDefinition bundle;
        bundle.name = bundle_node["name"].as<std::string>();
        if (bundle.name.empty()) {
          error = "Bundle name must not be empty";
          return false;
        }
        if (!global_names.insert(bundle.name).second) {
          error = "Duplicate configured pose name: " + bundle.name;
          return false;
        }

        const YAML::Node layout = bundle_node["layout"];
        if (!layout.IsSequence() || layout.size() == 0U) {
          error = "Bundle '" + bundle.name + "' requires a non-empty layout";
          return false;
        }

        std::set<std::int32_t> layout_ids;
        for (std::size_t layout_index = 0;
          layout_index < layout.size(); ++layout_index)
        {
          const YAML::Node tag_node = layout[layout_index];
          if (!tag_node.IsMap() || !tag_node["id"] || !tag_node["size"]) {
            error = "Every bundle layout entry requires id and size";
            return false;
          }

          BundleTagDefinition tag;
          tag.id = tag_node["id"].as<std::int32_t>();
          tag.size = tag_node["size"].as<double>();

          const double x = tag_node["x"] ? tag_node["x"].as<double>() : 0.0;
          const double y = tag_node["y"] ? tag_node["y"].as<double>() : 0.0;
          const double z = tag_node["z"] ? tag_node["z"].as<double>() : 0.0;
          const double qx = tag_node["qx"] ? tag_node["qx"].as<double>() : 0.0;
          const double qy = tag_node["qy"] ? tag_node["qy"].as<double>() : 0.0;
          const double qz = tag_node["qz"] ? tag_node["qz"].as<double>() : 0.0;
          const double qw = tag_node["qw"] ? tag_node["qw"].as<double>() : 1.0;

          if (tag.id < 0) {
            error = "Bundle tag IDs must be non-negative";
            return false;
          }
          if (!finite_value(tag.size) || tag.size <= 0.0) {
            error = "Bundle tag sizes must be finite and greater than zero";
            return false;
          }
          if (!finite_value(x) || !finite_value(y) || !finite_value(z) ||
            !finite_value(qx) || !finite_value(qy) || !finite_value(qz) ||
            !finite_value(qw))
          {
            error = "Bundle positions and quaternions must be finite";
            return false;
          }
          if (!layout_ids.insert(tag.id).second) {
            error = "Bundle '" + bundle.name +
              "' contains duplicate tag ID " + std::to_string(tag.id);
            return false;
          }

          tf2::Quaternion rotation(qx, qy, qz, qw);
          if (rotation.length2() <= QUATERNION_EPSILON) {
            error = "Bundle '" + bundle.name +
              "' contains a zero-length quaternion";
            return false;
          }
          rotation.normalize();
          tag.bundle_to_tag = tf2::Transform(
            rotation,
            tf2::Vector3(x, y, z));
          bundle.layout.push_back(std::move(tag));
        }

        parsed.bundle_index_by_name[bundle.name] = parsed.bundles.size();
        parsed.bundles.push_back(std::move(bundle));
      }
    }
  } catch (const YAML::Exception & exception) {
    error = exception.what();
    return false;
  } catch (const std::exception & exception) {
    error = exception.what();
    return false;
  }

  configuration = std::move(parsed);
  return true;
}

rcl_interfaces::msg::SetParametersResult
AprilTagPoseComponent::parameter_callback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  std::optional<std::string> candidate_yaml;
  for (const auto & parameter : parameters) {
    if (parameter.get_name() == "tag_config_yaml") {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        result.successful = false;
        result.reason = "tag_config_yaml must be a string";
        return result;
      }
      candidate_yaml = parameter.as_string();
    } else {
      result.successful = false;
      result.reason =
        "Only tag_config_yaml supports runtime updates; restart for other parameters";
      return result;
    }
  }

  if (!candidate_yaml.has_value()) {
    return result;
  }

  TagConfiguration parsed_configuration;
  std::string error;
  if (!parse_tag_config(*candidate_yaml, parsed_configuration, error)) {
    result.successful = false;
    result.reason = error;
    return result;
  }

  const auto standalone_count = parsed_configuration.standalone_tags.size();
  const auto bundle_count = parsed_configuration.bundles.size();

  {
    std::lock_guard<std::mutex> lock(config_mutex_);
    tag_config_yaml_ = *candidate_yaml;
    configuration_ = std::make_shared<const TagConfiguration>(
      std::move(parsed_configuration));
  }

  RCLCPP_INFO(
    get_logger(),
    "Applied runtime AprilTag configuration: %zu standalone tags, %zu bundles",
    standalone_count,
    bundle_count);

  return result;
}

void AprilTagPoseComponent::set_config_service_callback(
  const std::shared_ptr<SetAprilTagConfig::Request> request,
  std::shared_ptr<SetAprilTagConfig::Response> response)
{
  const auto result = set_parameters_atomically({
      rclcpp::Parameter("tag_config_yaml", request->yaml),
    });

  response->success = result.successful;
  response->message = result.successful ?
    "AprilTag configuration applied" : result.reason;

  const auto configuration = get_configuration();
  response->standalone_tag_count = static_cast<std::uint32_t>(
    configuration ? configuration->standalone_tags.size() : 0U);
  response->bundle_count = static_cast<std::uint32_t>(
    configuration ? configuration->bundles.size() : 0U);
}

std::shared_ptr<const AprilTagPoseComponent::TagConfiguration>
AprilTagPoseComponent::get_configuration() const
{
  std::lock_guard<std::mutex> lock(config_mutex_);
  return configuration_;
}

void AprilTagPoseComponent::detection_callback(
  apriltag_msgs::msg::AprilTagDetectionArray::ConstSharedPtr message)
{
  const auto now = std::chrono::steady_clock::now();

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    detection_cache_.push_back(CachedDetectionArray{now, *message});
    prune_detection_cache_locked(now);

    if (raw_goal_) {
      raw_goal_->last_detected_ids = get_detected_ids(*message);
      if (!raw_goal_->match &&
        now <= raw_goal_->started_at + raw_goal_->lookup_timeout)
      {
        const auto selected = select_detection_array(
          *message, raw_goal_->requested_ids);
        if (selected) {
          raw_goal_->match = RawMatch{*selected};
        }
      }
    }

    const auto camera_info = get_camera_info_locked(*message);
    if (pose_goal_) {
      pose_goal_->last_detected_names.clear();

      if (camera_info) {
        const auto pose_array = estimate_pose_array(
          *message,
          pose_goal_->definitions,
          false,
          *camera_info);

        if (pose_array) {
          pose_goal_->last_detected_names.reserve(pose_array->poses.size());
          for (const auto & pose : pose_array->poses) {
            pose_goal_->last_detected_names.push_back(pose.name);
          }

          const bool complete = !pose_array->poses.empty() &&
            (!pose_goal_->require_all ||
            pose_array->poses.size() == pose_goal_->definitions.size());

          if (!pose_goal_->match && complete &&
            now <= pose_goal_->started_at + pose_goal_->lookup_timeout)
          {
            pose_goal_->match = PoseMatch{*pose_array};
          }
        }
      }
    }
  }

  publish_pose_stream(*message);
}

void AprilTagPoseComponent::camera_info_callback(
  sensor_msgs::msg::CameraInfo::ConstSharedPtr message)
{
  if (!valid_camera_info(*message)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      5000,
      "Ignoring invalid CameraInfo projection matrix");
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  std::optional<apriltag_msgs::msg::AprilTagDetectionArray> latest_detection;

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_camera_info_ = *message;

    if (!detection_cache_.empty()) {
      latest_detection = detection_cache_.back().value;
    }

    if (pose_goal_ && latest_detection) {
      pose_goal_->last_detected_names.clear();
      const auto pose_array = estimate_pose_array(
        *latest_detection,
        pose_goal_->definitions,
        false,
        *message);
      if (pose_array) {
        pose_goal_->last_detected_names.reserve(pose_array->poses.size());
        for (const auto & pose : pose_array->poses) {
          pose_goal_->last_detected_names.push_back(pose.name);
        }
      }
    }

    if (pose_goal_ && !pose_goal_->match &&
      now <= pose_goal_->started_at + pose_goal_->lookup_timeout)
    {
      pose_goal_->match = find_pose_match_locked(
        pose_goal_->definitions,
        pose_goal_->require_all,
        pose_goal_->started_at - pose_goal_->cache_duration,
        std::min(now, pose_goal_->started_at + pose_goal_->lookup_timeout));
      if (pose_goal_->match) {
        pose_goal_->matched_from_cache = true;
      }
    }
  }

  // if (latest_detection) {
  //   publish_pose_stream(*latest_detection);
  // }
}

void AprilTagPoseComponent::publish_pose_stream(
  const apriltag_msgs::msg::AprilTagDetectionArray & detections)
{
  std::optional<sensor_msgs::msg::CameraInfo> camera_info;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    camera_info = get_camera_info_locked(detections);
  }

  if (!camera_info.has_value()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      5000,
      "Cannot publish AprilTag poses: no compatible CameraInfo received");
    return;
  }

  const auto configuration = get_configuration();
  if (!configuration) {
    return;
  }

  std::vector<NamedPoseDefinition> definitions;
  definitions.reserve(
    configuration->standalone_tags.size() + configuration->bundles.size());

  for (const auto & standalone : configuration->standalone_tags) {
    NamedPoseDefinition definition;
    definition.type = NamedPoseDefinition::Type::STANDALONE;
    definition.standalone = standalone;
    definitions.push_back(std::move(definition));
  }
  for (const auto & bundle : configuration->bundles) {
    NamedPoseDefinition definition;
    definition.type = NamedPoseDefinition::Type::BUNDLE;
    definition.bundle = bundle;
    definitions.push_back(std::move(definition));
  }

  const auto pose_array = estimate_pose_array(
    detections,
    definitions,
    false,
    *camera_info);
  if (pose_array.has_value()) {
    pose_publisher_->publish(*pose_array);
  }
}

void AprilTagPoseComponent::action_timer_callback()
{
  const auto now = std::chrono::steady_clock::now();
  process_raw_goal(now);
  process_pose_goal(now);
}

rclcpp_action::GoalResponse AprilTagPoseComponent::handle_raw_goal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const LookupAprilTag::Goal> goal)
{
  (void)uuid;

  const auto cache_duration = duration_to_nanoseconds(goal->cache_duration);
  const auto lookup_timeout = duration_to_nanoseconds(goal->lookup_timeout);
  if (!cache_duration || !lookup_timeout ||
    *cache_duration > max_cache_duration_)
  {
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (std::any_of(goal->ids.begin(), goal->ids.end(),
      [](std::int32_t id) {return id < 0;}))
  {
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (make_unique_ids(goal->ids).size() != goal->ids.size()) {
    return rclcpp_action::GoalResponse::REJECT;
  }

  bool expected = false;
  if (!raw_reserved_.compare_exchange_strong(
      expected, true, std::memory_order_acq_rel))
  {
    return rclcpp_action::GoalResponse::REJECT;
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse AprilTagPoseComponent::handle_raw_cancel(
  const std::shared_ptr<RawGoalHandle> handle)
{
  (void)handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void AprilTagPoseComponent::handle_raw_accepted(
  const std::shared_ptr<RawGoalHandle> handle)
{
  const auto now = std::chrono::steady_clock::now();
  const auto goal = handle->get_goal();

  ActiveRawGoal active;
  active.handle = handle;
  active.requested_ids = goal->ids;
  active.cache_duration = *duration_to_nanoseconds(goal->cache_duration);
  active.lookup_timeout = *duration_to_nanoseconds(goal->lookup_timeout);
  active.started_at = now;
  active.last_feedback_at = now;

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    active.match = find_raw_match_locked(
      active.requested_ids,
      now - active.cache_duration,
      now);
    active.matched_from_cache = active.match.has_value();
    raw_goal_ = std::move(active);
  }
}

rclcpp_action::GoalResponse AprilTagPoseComponent::handle_pose_goal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const LookupAprilTagPose::Goal> goal)
{
  (void)uuid;

  const auto cache_duration = duration_to_nanoseconds(goal->cache_duration);
  const auto lookup_timeout = duration_to_nanoseconds(goal->lookup_timeout);
  if (!cache_duration || !lookup_timeout ||
    *cache_duration > max_cache_duration_)
  {
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (std::any_of(goal->names.begin(), goal->names.end(),
      [](const std::string & name) {return name.empty();}))
  {
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (make_unique_names(goal->names).size() != goal->names.size()) {
    return rclcpp_action::GoalResponse::REJECT;
  }

  const auto configuration = get_configuration();
  if (!configuration) {
    return rclcpp_action::GoalResponse::REJECT;
  }

  std::vector<NamedPoseDefinition> definitions;
  const bool require_all = !goal->names.empty();

  if (goal->names.empty()) {
    definitions.reserve(
      configuration->standalone_tags.size() + configuration->bundles.size());

    for (const auto & standalone : configuration->standalone_tags) {
      NamedPoseDefinition definition;
      definition.type = NamedPoseDefinition::Type::STANDALONE;
      definition.standalone = standalone;
      definitions.push_back(std::move(definition));
    }
    for (const auto & bundle : configuration->bundles) {
      NamedPoseDefinition definition;
      definition.type = NamedPoseDefinition::Type::BUNDLE;
      definition.bundle = bundle;
      definitions.push_back(std::move(definition));
    }
  } else {
    definitions.reserve(goal->names.size());
    for (const auto & name : goal->names) {
      const auto standalone_index =
        configuration->standalone_index_by_name.find(name);
      if (standalone_index != configuration->standalone_index_by_name.end()) {
        NamedPoseDefinition definition;
        definition.type = NamedPoseDefinition::Type::STANDALONE;
        definition.standalone =
          configuration->standalone_tags[standalone_index->second];
        definitions.push_back(std::move(definition));
        continue;
      }

      const auto bundle_index = configuration->bundle_index_by_name.find(name);
      if (bundle_index != configuration->bundle_index_by_name.end()) {
        NamedPoseDefinition definition;
        definition.type = NamedPoseDefinition::Type::BUNDLE;
        definition.bundle = configuration->bundles[bundle_index->second];
        definitions.push_back(std::move(definition));
        continue;
      }

      return rclcpp_action::GoalResponse::REJECT;
    }
  }

  if (definitions.empty()) {
    return rclcpp_action::GoalResponse::REJECT;
  }

  bool expected = false;
  if (!pose_reserved_.compare_exchange_strong(
      expected, true, std::memory_order_acq_rel))
  {
    return rclcpp_action::GoalResponse::REJECT;
  }

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    pending_pose_definitions_ = std::move(definitions);
    pending_pose_require_all_ = require_all;
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse AprilTagPoseComponent::handle_pose_cancel(
  const std::shared_ptr<PoseGoalHandle> handle)
{
  (void)handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void AprilTagPoseComponent::handle_pose_accepted(
  const std::shared_ptr<PoseGoalHandle> handle)
{
  const auto now = std::chrono::steady_clock::now();
  const auto goal = handle->get_goal();

  ActivePoseGoal active;
  active.handle = handle;
  active.cache_duration = *duration_to_nanoseconds(goal->cache_duration);
  active.lookup_timeout = *duration_to_nanoseconds(goal->lookup_timeout);
  active.started_at = now;
  active.last_feedback_at = now;

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!pending_pose_definitions_) {
      pose_reserved_.store(false, std::memory_order_release);
      auto result = std::make_shared<LookupAprilTagPose::Result>();
      result->message = "Internal configuration snapshot was unavailable";
      handle->abort(result);
      return;
    }

    active.definitions = std::move(*pending_pose_definitions_);
    active.require_all = pending_pose_require_all_;
    pending_pose_definitions_.reset();

    active.match = find_pose_match_locked(
      active.definitions,
      active.require_all,
      now - active.cache_duration,
      now);
    active.matched_from_cache = active.match.has_value();
    pose_goal_ = std::move(active);
  }
}

void AprilTagPoseComponent::process_raw_goal(
  std::chrono::steady_clock::time_point now)
{
  std::shared_ptr<RawGoalHandle> handle;
  std::shared_ptr<LookupAprilTag::Result> terminal_result;
  std::shared_ptr<LookupAprilTag::Feedback> feedback;
  enum class TerminalState {NONE, SUCCEEDED, ABORTED, CANCELED};
  TerminalState terminal_state = TerminalState::NONE;

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!raw_goal_) {
      return;
    }

    auto & goal = *raw_goal_;
    handle = goal.handle;
    const auto deadline = goal.started_at + goal.lookup_timeout;

    if (!goal.match && now >= deadline) {
      goal.match = find_raw_match_locked(
        goal.requested_ids,
        goal.started_at - goal.cache_duration,
        deadline);
    }

    if (handle->is_canceling()) {
      terminal_result = std::make_shared<LookupAprilTag::Result>();
      terminal_result->message = "Raw AprilTag lookup canceled";
      terminal_state = TerminalState::CANCELED;
    } else if (goal.match) {
      terminal_result = std::make_shared<LookupAprilTag::Result>();
      terminal_result->detection_array = goal.match->detection_array;
      terminal_result->message = goal.matched_from_cache ?
        "Raw AprilTag detections found in cache" :
        "Raw AprilTag detections found";
      terminal_state = TerminalState::SUCCEEDED;
    } else if (now >= deadline) {
      terminal_result = std::make_shared<LookupAprilTag::Result>();
      terminal_result->message =
        "No matching raw AprilTag detections in the requested time range";
      terminal_state = TerminalState::ABORTED;
    } else if (now - goal.last_feedback_at >=
      std::chrono::milliseconds(feedback_period_ms_))
    {
      feedback = std::make_shared<LookupAprilTag::Feedback>();
      feedback->elapsed_time = nanoseconds_to_duration(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          now - goal.started_at));
      feedback->detected_ids = goal.last_detected_ids;
      goal.last_feedback_at = now;
    }

    if (terminal_result) {
      raw_goal_.reset();
      raw_reserved_.store(false, std::memory_order_release);
    }
  }

  if (feedback) {
    handle->publish_feedback(feedback);
  }
  if (!terminal_result) {
    return;
  }

  if (terminal_state == TerminalState::SUCCEEDED) {
    handle->succeed(terminal_result);
  } else if (terminal_state == TerminalState::CANCELED) {
    handle->canceled(terminal_result);
  } else {
    handle->abort(terminal_result);
  }
}

void AprilTagPoseComponent::process_pose_goal(
  std::chrono::steady_clock::time_point now)
{
  std::shared_ptr<PoseGoalHandle> handle;
  std::shared_ptr<LookupAprilTagPose::Result> terminal_result;
  std::shared_ptr<LookupAprilTagPose::Feedback> feedback;
  enum class TerminalState {NONE, SUCCEEDED, ABORTED, CANCELED};
  TerminalState terminal_state = TerminalState::NONE;

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!pose_goal_) {
      return;
    }

    auto & goal = *pose_goal_;
    handle = goal.handle;
    const auto deadline = goal.started_at + goal.lookup_timeout;

    if (!goal.match && now >= deadline) {
      goal.match = find_pose_match_locked(
        goal.definitions,
        goal.require_all,
        goal.started_at - goal.cache_duration,
        deadline);
    }

    if (handle->is_canceling()) {
      terminal_result = std::make_shared<LookupAprilTagPose::Result>();
      terminal_result->message = "AprilTag pose lookup canceled";
      terminal_state = TerminalState::CANCELED;
    } else if (goal.match) {
      terminal_result = std::make_shared<LookupAprilTagPose::Result>();
      terminal_result->pose_array = goal.match->pose_array;
      terminal_result->message = goal.matched_from_cache ?
        "AprilTag poses found in cache" : "AprilTag poses found";
      terminal_state = TerminalState::SUCCEEDED;
    } else if (now >= deadline) {
      terminal_result = std::make_shared<LookupAprilTagPose::Result>();
      terminal_result->message =
        "No matching AprilTag poses in the requested time range";
      terminal_state = TerminalState::ABORTED;
    } else if (now - goal.last_feedback_at >=
      std::chrono::milliseconds(feedback_period_ms_))
    {
      feedback = std::make_shared<LookupAprilTagPose::Feedback>();
      feedback->elapsed_time = nanoseconds_to_duration(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          now - goal.started_at));
      feedback->detected_names = goal.last_detected_names;
      goal.last_feedback_at = now;
    }

    if (terminal_result) {
      pose_goal_.reset();
      pose_reserved_.store(false, std::memory_order_release);
    }
  }

  if (feedback) {
    handle->publish_feedback(feedback);
  }
  if (!terminal_result) {
    return;
  }

  if (terminal_state == TerminalState::SUCCEEDED) {
    handle->succeed(terminal_result);
  } else if (terminal_state == TerminalState::CANCELED) {
    handle->canceled(terminal_result);
  } else {
    handle->abort(terminal_result);
  }
}

void AprilTagPoseComponent::prune_detection_cache_locked(
  std::chrono::steady_clock::time_point now)
{
  const auto oldest = now - max_cache_duration_;

  while (detection_cache_.size() > 1U &&
    detection_cache_.front().received_at < oldest)
  {
    detection_cache_.pop_front();
  }
}

std::optional<AprilTagPoseComponent::RawMatch>
AprilTagPoseComponent::find_raw_match_locked(
  const std::vector<std::int32_t> & ids,
  std::chrono::steady_clock::time_point oldest,
  std::chrono::steady_clock::time_point newest) const
{
  for (auto iterator = detection_cache_.rbegin();
    iterator != detection_cache_.rend(); ++iterator)
  {
    if (iterator->received_at > newest) {
      continue;
    }
    if (iterator->received_at < oldest) {
      break;
    }

    const auto selected = select_detection_array(iterator->value, ids);
    if (selected) {
      return RawMatch{*selected};
    }
  }
  return std::nullopt;
}

std::optional<AprilTagPoseComponent::PoseMatch>
AprilTagPoseComponent::find_pose_match_locked(
  const std::vector<NamedPoseDefinition> & definitions,
  bool require_all,
  std::chrono::steady_clock::time_point oldest,
  std::chrono::steady_clock::time_point newest) const
{
  for (auto iterator = detection_cache_.rbegin();
    iterator != detection_cache_.rend(); ++iterator)
  {
    if (iterator->received_at > newest) {
      continue;
    }
    if (iterator->received_at < oldest) {
      break;
    }

    const auto camera_info = get_camera_info_locked(iterator->value);
    if (!camera_info) {
      continue;
    }

    const auto pose_array = estimate_pose_array(
      iterator->value,
      definitions,
      require_all,
      *camera_info);

    if (pose_array && !pose_array->poses.empty()) {
      return PoseMatch{*pose_array};
    }
  }
  return std::nullopt;
}

std::optional<sensor_msgs::msg::CameraInfo>
AprilTagPoseComponent::get_camera_info_locked(
  const apriltag_msgs::msg::AprilTagDetectionArray & detections) const
{
  if (!latest_camera_info_ || !valid_camera_info(*latest_camera_info_)) {
    return std::nullopt;
  }

  if (require_camera_frame_match_ &&
    !detections.header.frame_id.empty() &&
    !latest_camera_info_->header.frame_id.empty() &&
    detections.header.frame_id != latest_camera_info_->header.frame_id)
  {
    return std::nullopt;
  }

  return latest_camera_info_;
}

std::optional<apriltag_pose_msgs::msg::AprilTagPoseArray>
AprilTagPoseComponent::estimate_pose_array(
  const apriltag_msgs::msg::AprilTagDetectionArray & detections,
  const std::vector<NamedPoseDefinition> & definitions,
  bool require_all,
  const sensor_msgs::msg::CameraInfo & camera_info) const
{
  apriltag_pose_msgs::msg::AprilTagPoseArray result;
  result.header = detections.header;

  for (const auto & definition : definitions) {
    const auto pose = estimate_named_pose(detections, definition, camera_info);
    if (!pose) {
      if (require_all) {
        return std::nullopt;
      }
      continue;
    }
    result.poses.push_back(*pose);
  }

  if (require_all && result.poses.size() != definitions.size()) {
    return std::nullopt;
  }

  return result;
}

std::optional<apriltag_pose_msgs::msg::AprilTagPose>
AprilTagPoseComponent::estimate_named_pose(
  const apriltag_msgs::msg::AprilTagDetectionArray & detections,
  const NamedPoseDefinition & definition,
  const sensor_msgs::msg::CameraInfo & camera_info) const
{
  if (definition.type == NamedPoseDefinition::Type::STANDALONE) {
    return estimate_tag_pose(detections, definition.standalone, camera_info);
  }
  return estimate_bundle_pose(detections, definition.bundle, camera_info);
}

std::optional<apriltag_pose_msgs::msg::AprilTagPose>
AprilTagPoseComponent::estimate_tag_pose(
  const apriltag_msgs::msg::AprilTagDetectionArray & detections,
  const StandaloneTagDefinition & definition,
  const sensor_msgs::msg::CameraInfo & camera_info) const
{
  const auto detection = find_detection(detections, definition.id);
  if (detection == nullptr) {
    return std::nullopt;
  }

  PoseEstimate estimate;
  if (!solve_square_pose(
      definition.size, *detection, camera_info, estimate) ||
    !passes_pose_quality(estimate))
  {
    return std::nullopt;
  }

  apriltag_pose_msgs::msg::AprilTagPose result;
  result.name = definition.name;
  result.sizes.push_back(definition.size);
  result.detections.header = detections.header;
  result.detections.detections.push_back(*detection);
  result.reprojection_error_rms = estimate.reprojection_error_rms;
  set_pose_with_covariance(detections.header, estimate, result.pose);
  return result;
}

std::optional<apriltag_pose_msgs::msg::AprilTagPose>
AprilTagPoseComponent::estimate_bundle_pose(
  const apriltag_msgs::msg::AprilTagDetectionArray & detections,
  const BundleDefinition & definition,
  const sensor_msgs::msg::CameraInfo & camera_info) const
{
  std::vector<const BundleTagDefinition *> visible_layout;
  std::vector<const apriltag_msgs::msg::AprilTagDetection *> visible_detections;

  for (const auto & layout : definition.layout) {
    const auto detection = find_detection(detections, layout.id);
    if (detection == nullptr) {
      continue;
    }
    visible_layout.push_back(&layout);
    visible_detections.push_back(detection);
  }

  if (visible_layout.empty()) {
    return std::nullopt;
  }

  apriltag_pose_msgs::msg::AprilTagPose result;
  result.name = definition.name;
  result.detections.header = detections.header;

  if (visible_layout.size() > 1U) {
    std::vector<double> object_points;
    std::vector<double> image_points;
    object_points.reserve(visible_layout.size() * 12U);
    image_points.reserve(visible_layout.size() * 8U);

    for (std::size_t visible_index = 0;
      visible_index < visible_layout.size(); ++visible_index)
    {
      const auto & layout = *visible_layout[visible_index];
      const auto & detection = *visible_detections[visible_index];
      const double half_size = layout.size / 2.0;

      // AprilTag corner order: (-x,+y), (+x,+y), (+x,-y), (-x,-y).
      const std::array<tf2::Vector3, 4> tag_corners = {
        tf2::Vector3(-half_size, +half_size, 0.0),
        tf2::Vector3(+half_size, +half_size, 0.0),
        tf2::Vector3(+half_size, -half_size, 0.0),
        tf2::Vector3(-half_size, -half_size, 0.0),
      };

      for (std::size_t corner_index = 0;
        corner_index < tag_corners.size(); ++corner_index)
      {
        const tf2::Vector3 point =
          layout.bundle_to_tag * tag_corners[corner_index];
        object_points.push_back(point.x());
        object_points.push_back(point.y());
        object_points.push_back(point.z());
        image_points.push_back(detection.corners[corner_index].x);
        image_points.push_back(detection.corners[corner_index].y);
      }
    }

    PoseEstimate combined_estimate;
    if (solve_pose(
        object_points, image_points, camera_info, combined_estimate) &&
      passes_pose_quality(combined_estimate))
    {
      for (std::size_t index = 0; index < visible_layout.size(); ++index) {
        result.sizes.push_back(visible_layout[index]->size);
        result.detections.detections.push_back(*visible_detections[index]);
      }
      result.reprojection_error_rms =
        combined_estimate.reprojection_error_rms;
      set_pose_with_covariance(
        detections.header, combined_estimate, result.pose);
      return result;
    }
  }

  // A bundle remains solvable from one visible layout tag. This also acts as
  // a fallback when the combined multi-tag solve is degenerate or poor quality.
  // Select the valid tag pose with the lowest RMS reprojection error.
  std::optional<PoseEstimate> best_tag_estimate;
  std::size_t best_tag_index = 0U;
  for (std::size_t index = 0; index < visible_layout.size(); ++index) {
    PoseEstimate candidate;
    if (!solve_square_pose(
        visible_layout[index]->size,
        *visible_detections[index],
        camera_info,
        candidate) ||
      !passes_pose_quality(candidate))
    {
      continue;
    }

    if (!best_tag_estimate ||
      candidate.reprojection_error_rms <
      best_tag_estimate->reprojection_error_rms)
    {
      best_tag_estimate = candidate;
      best_tag_index = index;
    }
  }

  if (!best_tag_estimate) {
    return std::nullopt;
  }

  const tf2::Transform camera_to_tag =
    pose_to_transform(best_tag_estimate->pose);
  const tf2::Transform camera_to_bundle =
    camera_to_tag * visible_layout[best_tag_index]->bundle_to_tag.inverse();

  PoseEstimate bundle_estimate;
  bundle_estimate.pose = transform_to_pose(camera_to_bundle);
  bundle_estimate.reprojection_error_rms =
    best_tag_estimate->reprojection_error_rms;
  if (!valid_pose(bundle_estimate.pose)) {
    return std::nullopt;
  }

  result.sizes.push_back(visible_layout[best_tag_index]->size);
  result.detections.detections.push_back(
    *visible_detections[best_tag_index]);
  result.reprojection_error_rms = bundle_estimate.reprojection_error_rms;
  set_pose_with_covariance(detections.header, bundle_estimate, result.pose);
  return result;
}

bool AprilTagPoseComponent::solve_square_pose(
  double size,
  const apriltag_msgs::msg::AprilTagDetection & detection,
  const sensor_msgs::msg::CameraInfo & camera_info,
  PoseEstimate & estimate)
{
  if (!finite_value(size) || size <= 0.0 || !valid_camera_info(camera_info)) {
    return false;
  }

  const double half_size = size / 2.0;
  const std::vector<cv::Point3d> object_points = {
    {-half_size, +half_size, 0.0},
    {+half_size, +half_size, 0.0},
    {+half_size, -half_size, 0.0},
    {-half_size, -half_size, 0.0},
  };

  std::vector<cv::Point2d> image_points;
  image_points.reserve(4U);
  for (const auto & corner : detection.corners) {
    if (!finite_value(corner.x) || !finite_value(corner.y)) {
      return false;
    }
    image_points.emplace_back(corner.x, corner.y);
  }

  cv::Mat rvec;
  cv::Mat tvec;
  try {
    if (!cv::solvePnP(
        object_points,
        image_points,
        camera_matrix_from_info(camera_info),
        cv::noArray(),
        rvec,
        tvec,
        false,
        cv::SOLVEPNP_IPPE_SQUARE))
    {
      return false;
    }
  } catch (const cv::Exception &) {
    return false;
  }

  if (!pose_from_rvec_tvec(rvec, tvec, estimate.pose) ||
    !valid_pose(estimate.pose))
  {
    return false;
  }

  estimate.reprojection_error_rms = calculate_reprojection_error_rms(
    object_points, image_points, rvec, tvec, camera_info);
  return finite_value(estimate.reprojection_error_rms);
}

bool AprilTagPoseComponent::solve_pose(
  const std::vector<double> & object_points_xyz,
  const std::vector<double> & image_points_xy,
  const sensor_msgs::msg::CameraInfo & camera_info,
  PoseEstimate & estimate)
{
  if (object_points_xyz.size() < 12U ||
    object_points_xyz.size() % 3U != 0U ||
    image_points_xy.size() % 2U != 0U ||
    object_points_xyz.size() / 3U != image_points_xy.size() / 2U ||
    !valid_camera_info(camera_info))
  {
    return false;
  }

  std::vector<cv::Point3d> object_points;
  object_points.reserve(object_points_xyz.size() / 3U);
  for (std::size_t index = 0;
    index < object_points_xyz.size(); index += 3U)
  {
    object_points.emplace_back(
      object_points_xyz[index],
      object_points_xyz[index + 1U],
      object_points_xyz[index + 2U]);
  }

  std::vector<cv::Point2d> image_points;
  image_points.reserve(image_points_xy.size() / 2U);
  for (std::size_t index = 0;
    index < image_points_xy.size(); index += 2U)
  {
    image_points.emplace_back(
      image_points_xy[index],
      image_points_xy[index + 1U]);
  }

  cv::Mat rvec;
  cv::Mat tvec;
  try {
    if (!cv::solvePnP(
        object_points,
        image_points,
        camera_matrix_from_info(camera_info),
        cv::noArray(),
        rvec,
        tvec,
        false,
        cv::SOLVEPNP_ITERATIVE))
    {
      return false;
    }
  } catch (const cv::Exception &) {
    return false;
  }

  if (!pose_from_rvec_tvec(rvec, tvec, estimate.pose) ||
    !valid_pose(estimate.pose))
  {
    return false;
  }

  estimate.reprojection_error_rms = calculate_reprojection_error_rms(
    object_points, image_points, rvec, tvec, camera_info);
  return finite_value(estimate.reprojection_error_rms);
}

bool AprilTagPoseComponent::passes_pose_quality(
  const PoseEstimate & estimate) const
{
  return valid_pose(estimate.pose) &&
         finite_value(estimate.reprojection_error_rms) &&
         estimate.reprojection_error_rms <= max_reprojection_error_rms_;
}

void AprilTagPoseComponent::set_pose_with_covariance(
  const std_msgs::msg::Header & header,
  const PoseEstimate & estimate,
  geometry_msgs::msg::PoseWithCovarianceStamped & output) const
{
  output.header = header;
  output.pose.pose = estimate.pose;
  output.pose.covariance.fill(0.0);

  const double distance_squared =
    estimate.pose.position.x * estimate.pose.position.x +
    estimate.pose.position.y * estimate.pose.position.y +
    estimate.pose.position.z * estimate.pose.position.z;
  const double quality_scale =
    1.0 +
    reprojection_variance_scale_ *
    estimate.reprojection_error_rms * estimate.reprojection_error_rms +
    distance_variance_scale_ * distance_squared;

  output.pose.covariance[0] = base_position_variance_ * quality_scale;
  output.pose.covariance[7] = base_position_variance_ * quality_scale;
  output.pose.covariance[14] =
    base_position_variance_ * depth_variance_multiplier_ * quality_scale;
  output.pose.covariance[21] =
    base_rotation_variance_ * tilt_variance_multiplier_ * quality_scale;
  output.pose.covariance[28] =
    base_rotation_variance_ * tilt_variance_multiplier_ * quality_scale;
  output.pose.covariance[35] =
    base_rotation_variance_ * quality_scale;
}

std::optional<std::chrono::nanoseconds>
AprilTagPoseComponent::duration_to_nanoseconds(
  const builtin_interfaces::msg::Duration & duration)
{
  if (duration.sec < 0 || duration.nanosec >= NANOSECONDS_PER_SECOND) {
    return std::nullopt;
  }

  return std::chrono::seconds(static_cast<std::int64_t>(duration.sec)) +
         std::chrono::nanoseconds(
    static_cast<std::int64_t>(duration.nanosec));
}

builtin_interfaces::msg::Duration
AprilTagPoseComponent::nanoseconds_to_duration(
  std::chrono::nanoseconds duration)
{
  builtin_interfaces::msg::Duration result;
  if (duration.count() <= 0) {
    return result;
  }

  const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(
    duration);
  const auto maximum_seconds =
    static_cast<std::int64_t>(std::numeric_limits<std::int32_t>::max());

  if (seconds.count() >= maximum_seconds) {
    result.sec = std::numeric_limits<std::int32_t>::max();
    result.nanosec = NANOSECONDS_PER_SECOND - 1U;
    return result;
  }

  result.sec = static_cast<std::int32_t>(seconds.count());
  result.nanosec = static_cast<std::uint32_t>(
    (duration - seconds).count());
  return result;
}

std::vector<std::int32_t> AprilTagPoseComponent::make_unique_ids(
  const std::vector<std::int32_t> & ids)
{
  std::vector<std::int32_t> result;
  result.reserve(ids.size());
  for (const auto id : ids) {
    if (std::find(result.begin(), result.end(), id) == result.end()) {
      result.push_back(id);
    }
  }
  return result;
}

std::vector<std::string> AprilTagPoseComponent::make_unique_names(
  const std::vector<std::string> & names)
{
  std::vector<std::string> result;
  result.reserve(names.size());
  for (const auto & name : names) {
    if (std::find(result.begin(), result.end(), name) == result.end()) {
      result.push_back(name);
    }
  }
  return result;
}

std::vector<std::int32_t> AprilTagPoseComponent::get_detected_ids(
  const apriltag_msgs::msg::AprilTagDetectionArray & detections)
{
  std::vector<std::int32_t> ids;
  ids.reserve(detections.detections.size());
  for (const auto & detection : detections.detections) {
    ids.push_back(detection.id);
  }
  return ids;
}

std::optional<apriltag_msgs::msg::AprilTagDetectionArray>
AprilTagPoseComponent::select_detection_array(
  const apriltag_msgs::msg::AprilTagDetectionArray & detections,
  const std::vector<std::int32_t> & ids)
{
  if (detections.detections.empty()) {
    return std::nullopt;
  }

  if (ids.empty()) {
    return detections;
  }

  apriltag_msgs::msg::AprilTagDetectionArray selected;
  selected.header = detections.header;

  for (const auto id : ids) {
    const auto detection = find_detection(detections, id);
    if (detection == nullptr) {
      return std::nullopt;
    }
    selected.detections.push_back(*detection);
  }

  return selected;
}

bool AprilTagPoseComponent::valid_camera_info(
  const sensor_msgs::msg::CameraInfo & message)
{
  const double fx = message.p[0];
  const double fy = message.p[5];
  const double cx = message.p[2];
  const double cy = message.p[6];

  return finite_value(fx) && finite_value(fy) &&
         finite_value(cx) && finite_value(cy) &&
         fx > 0.0 && fy > 0.0;
}

bool AprilTagPoseComponent::valid_pose(
  const geometry_msgs::msg::Pose & pose)
{
  const auto & position = pose.position;
  const auto & orientation = pose.orientation;

  return finite_value(position.x) && finite_value(position.y) &&
         finite_value(position.z) && finite_value(orientation.x) &&
         finite_value(orientation.y) && finite_value(orientation.z) &&
         finite_value(orientation.w) &&
         orientation.x * orientation.x +
         orientation.y * orientation.y +
         orientation.z * orientation.z +
         orientation.w * orientation.w > QUATERNION_EPSILON;
}

}  // namespace apriltag_pose

RCLCPP_COMPONENTS_REGISTER_NODE(
  apriltag_pose::AprilTagPoseComponent)
