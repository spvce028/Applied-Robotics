"""Launch hardware clients or a complete hardware-free simulation."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from depalletizing_pick_place.integration.scene_config import load_m4_parameters
from depalletizing_pick_place.visualization.frames import (
    base_frame_arguments, base_frame_launch_arguments,
)


def launch_nodes(context):
    """Resolve mode before choosing configuration and optional dependencies."""
    simulation = LaunchConfiguration('simulation').perform(context) == 'true'
    publish_base_tf = LaunchConfiguration('publish_base_tf').perform(context) == 'true'
    if publish_base_tf:
        frame_arguments = base_frame_arguments(
            x_mm=LaunchConfiguration('base_offset_x_mm').perform(context),
            y_mm=LaunchConfiguration('base_offset_y_mm').perform(context),
            z_mm=LaunchConfiguration('base_offset_z_mm').perform(context),
            roll_deg=LaunchConfiguration('base_offset_roll_deg').perform(context),
            pitch_deg=LaunchConfiguration('base_offset_pitch_deg').perform(context),
            yaw_deg=LaunchConfiguration('base_offset_yaw_deg').perform(context),
        )
    share = get_package_share_directory('depalletizing_pick_place')
    config = LaunchConfiguration('config').perform(context)
    if not config:
        config = os.path.join(
            share, 'config', 'simulation.yaml' if simulation else 'depalletizing.yaml',
        )
    parameters = [config]
    scene_file = LaunchConfiguration('scene_file').perform(context)
    if scene_file:
        # Optional geometry wiring; legacy M2/M3 commands keep their own YAML.
        # Detected objects receive computed routes; do not prevalidate an old
        # M3 route against a different M4 scene/workspace.
        # Merge before ROS parses the files: [] in a later file cannot erase
        # an inherited nonempty array on Humble.
        parameters = [load_m4_parameters(config, scene_file)]
    nodes = []
    if simulation:
        nodes.extend([
            Node(
                package='depalletizing_pick_place', executable='fake_ptp_action_server',
                output='screen',
            ),
            Node(
                package='depalletizing_pick_place', executable='fake_gripper_service',
                output='screen',
            ),
        ])
    # One owner per child frame. Disable this publisher if another component
    # supplies the same transform. Identity defaults still require lab checking.
    if publish_base_tf:
        nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='base_link_static_tf', output='screen',
            arguments=frame_arguments,
        ))

    # Hardware mode deliberately leaves DOBOT bringup to the operator.
    nodes.append(Node(
        package='depalletizing_pick_place', executable='depalletizing_node',
        name='depalletizing_main_node', output='screen', parameters=parameters,
    ))
    if LaunchConfiguration('use_rviz').perform(context) == 'true':
        description = get_package_share_directory('dobot_description')
        # No slider GUI: in simulation the fake PTP server publishes
        # joint_states, on hardware the DOBOT state publisher does.
        display_arguments = {'DOF': '4', 'tool': 'gripper', 'gui': 'false'}
        rviz_config = LaunchConfiguration('rviz_config').perform(context)
        if rviz_config:
            display_arguments['rvizconfig'] = rviz_config
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(description, 'launch', 'display.launch.py'),
            ),
            launch_arguments=display_arguments.items(),
        ))
    return nodes


def generate_launch_description():
    """Expose explicit mode, configuration and model-visualization options."""
    return LaunchDescription([
        DeclareLaunchArgument('simulation', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('config', default_value='', description='Optional YAML override'),
        DeclareLaunchArgument('use_rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'scene_file', default_value='',
            description='Optional shared scene geometry; empty preserves the legacy configuration',
        ),
        DeclareLaunchArgument(
            'rviz_config', default_value='', description='Optional RViz display configuration',
        ),
        *base_frame_launch_arguments(),
        OpaqueFunction(function=launch_nodes),
    ])
