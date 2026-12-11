"""MoveIt 2 (move_group + optional RViz) for the retail UR5e.

Re-uses the official ur_moveit_config (kinematics, planners, controllers, joint limits) and
swaps in our own SRDF. The robot description (URDF) is read from the /robot_description topic
published by robot_state_publisher, so MoveIt always plans with the exact simulated robot.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    launch_rviz = LaunchConfiguration('launch_rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')

    srdf = Path(get_package_share_directory('ur5e_retail_moveit_config')) / 'srdf' / 'ur5e_retail.srdf.xacro'
    moveit_config = (
        MoveItConfigsBuilder(robot_name='ur', package_name='ur_moveit_config')
        .robot_description_semantic(srdf, {'name': 'ur'})
        .to_moveit_configs()
    )

    wait_robot_description = Node(
        package='ur_robot_driver',
        executable='wait_for_robot_description',
        output='screen',
    )

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            {'use_sim_time': use_sim_time, 'publish_robot_description_semantic': True},
            # check collisions every 0.5% of the state space along a path (default 1%):
            # with an item in the cup, coarser checks let OMPL find paths through the shelf
            # boards that MoveIt's final check then rejected
            {'ompl.ur_manipulator.longest_valid_segment_fraction': 0.005},
        ],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_moveit',
        output='log',
        condition=IfCondition(launch_rviz),
        arguments=['-d', PathJoinSubstitution([FindPackageShare('ur_moveit_config'), 'config', 'moveit.rviz'])],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {'use_sim_time': use_sim_time},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        wait_robot_description,
        RegisterEventHandler(OnProcessExit(target_action=wait_robot_description,
                                           on_exit=[move_group, rviz])),
    ])
