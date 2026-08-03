import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription

from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description() -> LaunchDescription:
    package_name = 'apriltag_pose'
    node_name = 'apriltag_pose'

    package_share = get_package_share_directory(package_name)

    parameter_file = os.path.join(
        package_share,
        'config',
        'apriltag_pose.yaml',
    )

    component = ComposableNode(
        package=package_name,
        plugin=(
            'apriltag_pose::'
            'AprilTagPoseComponent'
        ),
        name=node_name,
        namespace='',
        parameters=[
            parameter_file,
        ],
        extra_arguments=[
            {
                'use_intra_process_comms': True,
            },
        ],
    )

    container = ComposableNodeContainer(
        package='rclcpp_components',
        executable='component_container_mt',
        name='apriltag_pose_container',
        namespace='',
        output='screen',
        emulate_tty=True,
        composable_node_descriptions=[
            component,
        ],
    )

    return LaunchDescription([
        container,
    ])
