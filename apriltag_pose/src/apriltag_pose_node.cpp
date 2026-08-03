// src/apriltag_pose_node.cpp

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "apriltag_pose/apriltag_pose_component.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);

  auto node = std::make_shared<
    apriltag_pose::AprilTagPoseComponent>(options);

  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions{},
    5);

  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
