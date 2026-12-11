"""Bring up the retail pick-and-place cell in simulation.

Starts: Gazebo (retail store world generated from retail_scene.yaml), the UR5e with its
suction gripper on the pedestal, ros2_control controllers, MoveIt 2 (move_group + RViz), the
MoveIt planning scene, the shelf camera + perception, the gripper driver and the orchestrator.

    ros2 launch ur5e_retail_bringup sim.launch.py
    ros2 launch ur5e_retail_bringup sim.launch.py gazebo_gui:=false launch_rviz:=false   # lighter
"""
import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from ur5e_retail_gazebo.scene import load_scene
from ur5e_retail_gazebo.world_generator import write_world


def launch_setup(context, *args, **kwargs):
    scene_file = LaunchConfiguration('scene_file').perform(context) or None
    gazebo_gui = LaunchConfiguration('gazebo_gui').perform(context).lower() == 'true'
    launch_rviz = LaunchConfiguration('launch_rviz')

    # 1) World: generated from the YAML layout (single source of truth)
    scene = load_scene(scene_file)
    world_path = write_world(os.path.join(tempfile.gettempdir(), 'ur5e_retail_world.sdf'), scene_file)

    # 2) Robot description (UR5e on the pedestal)
    controllers_file = PathJoinSubstitution(
        [FindPackageShare('ur_simulation_gz'), 'config', 'ur_controllers.yaml'])
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([FindPackageShare('ur5e_retail_description'), 'urdf', 'ur5e_retail.urdf.xacro']),
        ' name:=ur ur_type:=ur5e safety_limits:=true',
        ' base_z:=', str(scene.robot_base_z),
        ' suction_items:=', ','.join(it.name for it in scene.items),
        ' simulation_controllers:=', controllers_file,
    ])
    robot_description = {'robot_description': ParameterValue(robot_description_content, value_type=str)}

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='both',
        parameters=[{'use_sim_time': True}, robot_description])

    # 3) Gazebo + spawn the robot + /clock bridge
    gz_args = ('-r -v 3 ' if gazebo_gui else '-s -r -v 3 ') + world_path
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare('ros_gz_sim'), '/launch/gz_sim.launch.py']),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())
    spawn_robot = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'ur', '-allow_renaming', 'true'])
    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    # 4) Controllers
    def spawner(name):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[name, '--controller-manager', '/controller_manager',
                               '--controller-manager-timeout', '180'])

    # 5) MoveIt (move_group + RViz) and the collision scene
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare('ur5e_retail_moveit_config'), '/launch/moveit.launch.py']),
        launch_arguments={'launch_rviz': launch_rviz, 'use_sim_time': 'true'}.items())
    planning_scene = Node(
        package='ur5e_retail_motion', executable='planning_scene', output='screen',
        parameters=[{'scene_file': scene_file or '', 'use_sim_time': True}])

    # 6) Camera: gz -> ROS bridge, its pose as TF (from the YAML), perception node
    nodes = []
    cam = scene.camera
    if cam is not None:
        nodes.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge',
            output='screen', parameters=[{'use_sim_time': True}],
            arguments=[f'/{cam.topic}/image@sensor_msgs/msg/Image[gz.msgs.Image',
                       f'/{cam.topic}/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                       f'/{cam.topic}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']))
        x, y, z = (str(v) for v in cam.xyz)
        r, p, yw = (str(v) for v in cam.rpy)
        nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher', name='camera_link_tf',
            arguments=['--x', x, '--y', y, '--z', z, '--roll', r, '--pitch', p, '--yaw', yw,
                       '--frame-id', 'world', '--child-frame-id', 'camera_link']))
        # optical frame convention: z forward, x right, y down
        nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher', name='camera_optical_tf',
            arguments=['--roll', '-1.5707963', '--yaw', '-1.5707963',
                       '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame']))
        nodes.append(Node(
            package='ur5e_retail_perception', executable='perception_node', output='screen',
            condition=IfCondition(LaunchConfiguration('perception')),
            parameters=[{'use_sim_time': True, 'scene_file': scene_file or ''}]))

    # 7) Suction gripper: attach/detach topics ROS -> Gazebo, attach state Gazebo -> ROS
    gripper_topics = []
    for it in scene.items:
        gripper_topics += [f'/suction/{it.name}/attach@std_msgs/msg/Empty]gz.msgs.Empty',
                           f'/suction/{it.name}/detach@std_msgs/msg/Empty]gz.msgs.Empty',
                           f'/suction/{it.name}/state@std_msgs/msg/String[gz.msgs.StringMsg']
    nodes.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='gripper_bridge',
        output='screen', parameters=[{'use_sim_time': True}], arguments=gripper_topics))
    # The gripper and the orchestrator only measure waiting times, so they use the wall clock:
    # with use_sim_time they would receive /clock at every physics step (~1 kHz), a big CPU
    # cost for Python nodes on a slow PC.
    nodes.append(Node(
        package='ur5e_retail_gripper', executable='gripper_node', output='screen',
        parameters=[{'use_sim_time': False, 'scene_file': scene_file or ''}]))

    # 8) Order orchestrator (behaviour tree): listens on /order
    nodes.append(Node(
        package='ur5e_retail_orchestrator', executable='orchestrator', output='screen',
        condition=IfCondition(LaunchConfiguration('orchestrator')),
        parameters=[{'use_sim_time': False, 'scene_file': scene_file or ''}]))

    return [robot_state_publisher, gazebo, spawn_robot, clock_bridge,
            spawner('joint_state_broadcaster'), spawner('scaled_joint_trajectory_controller'),
            moveit, planning_scene] + nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene_file', default_value='',
                              description='Layout YAML (default: ur5e_retail_gazebo/config/retail_scene.yaml)'),
        DeclareLaunchArgument('gazebo_gui', default_value='true', description='Show the Gazebo window'),
        DeclareLaunchArgument('launch_rviz', default_value='true', description='Show RViz (MoveIt)'),
        DeclareLaunchArgument('perception', default_value='true', description='Start the perception node'),
        DeclareLaunchArgument('orchestrator', default_value='true',
                              description='Start the /order orchestrator'),
        OpaqueFunction(function=launch_setup),
    ])
