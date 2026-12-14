"""Launch the existing simulated workflow together with the M4 camera interface."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from depalletizing_pick_place.integration.scene_config import (
    load_scene_parameters, validate_m4_modes,
)
from depalletizing_pick_place.visualization.frames import (
    base_frame_arguments, base_frame_launch_arguments,
)


def launch_m4(context):
    """Validate shared inputs before constructing the existing launch and camera nodes."""
    simulation = LaunchConfiguration('simulation').perform(context)
    source = LaunchConfiguration('scene_source').perform(context)
    validate_m4_modes(
        simulation == 'true', LaunchConfiguration('camera').perform(context), source)
    share = Path(get_package_share_directory('depalletizing_pick_place'))
    path = LaunchConfiguration('scene_file').perform(context) or str(share / 'config/scene.yaml')
    path = str(Path(path).expanduser().resolve())
    load_scene_parameters(path)
    config = LaunchConfiguration('config').perform(context)
    if config and not Path(config).is_file():
        raise ValueError(f'config file does not exist: {config}')
    rviz_config = LaunchConfiguration('rviz_config').perform(context)
    if not rviz_config:
        rviz_config = str(share / 'config/m4.rviz')
    if not Path(rviz_config).is_file():
        raise ValueError(f'rviz_config file does not exist: {rviz_config}')
    arguments = {
        'simulation': simulation, 'config': config, 'scene_file': path,
        'use_rviz': LaunchConfiguration('use_rviz').perform(context),
        'rviz_config': rviz_config,
        'publish_base_tf': LaunchConfiguration('publish_base_tf').perform(context),
    }
    for field in ('x_mm', 'y_mm', 'z_mm', 'roll_deg', 'pitch_deg', 'yaw_deg'):
        arguments[f'base_offset_{field}'] = LaunchConfiguration(
            f'base_offset_{field}').perform(context)
    if arguments['publish_base_tf'] == 'true':
        base_frame_arguments(**{
            field: arguments[f'base_offset_{field}']
            for field in ('x_mm', 'y_mm', 'z_mm', 'roll_deg', 'pitch_deg', 'yaw_deg')
        })
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/depalletizing.launch.py')),
            launch_arguments=arguments.items(),
        ),
        Node(
            package='depalletizing_pick_place', executable='simulated_camera', output='screen',
            parameters=[{'scene_file': path, 'scene_source': source}],
        ),
        Node(
            package='depalletizing_pick_place', executable='camera_visualization', output='screen',
            parameters=[{
                'scene_file': path,
                'publish_camera_tf': LaunchConfiguration('publish_camera_tf').perform(
                    context) == 'true',
            }],
        ),
        Node(
            package='depalletizing_pick_place', executable='scene_visualization', output='screen',
            parameters=[{'scene_file': path}],
        ),
    ]


def generate_launch_description():
    """Expose independent robot/source settings and keep motion explicitly operator-started."""
    return LaunchDescription([
        DeclareLaunchArgument('simulation', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera', default_value='sim', choices=['sim', 'real']),
        DeclareLaunchArgument('scene_source', default_value='yaml', choices=['yaml', 'topic']),
        DeclareLaunchArgument('scene_file', default_value='', description='Shared M4 scene YAML'),
        DeclareLaunchArgument(
            'config', default_value='', description='Motion/control parameter YAML'),
        DeclareLaunchArgument('use_rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value='', description='RViz view override'),
        DeclareLaunchArgument(
            'publish_camera_tf', default_value='true', choices=['true', 'false'],
            description='Keep one owner for base_link -> camera_link',
        ),
        *base_frame_launch_arguments(),
        OpaqueFunction(function=launch_m4),
    ])
