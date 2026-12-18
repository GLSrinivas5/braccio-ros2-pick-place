import os

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import (
    get_package_share_directory
)
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    moveit_config = (
        MoveItConfigsBuilder(
            "braccio_control",
            package_name="braccio_moveit_config"
        )
        .planning_pipelines(
            pipelines=["ompl"]
        )
        .trajectory_execution(
            file_path="config/moveit_controllers.yaml",
            moveit_manage_controllers=False
        )
        .to_moveit_configs()
    )

    # MoveIt planning server
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": True,
                "allow_trajectory_execution": True
            }
        ]
    )

    # RViz with MoveIt MotionPlanning plugin
    pkg = get_package_share_directory(
        "braccio_moveit_config"
    )

    rviz_config = os.path.join(
        pkg,
        "config",
        "moveit.rviz"
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_moveit",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            moveit_config.planning_pipelines,
            {"use_sim_time": True}
        ]
    )

    return LaunchDescription([
        move_group,
        rviz
    ])
