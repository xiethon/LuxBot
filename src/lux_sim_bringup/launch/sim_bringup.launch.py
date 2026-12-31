import os
import shutil
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource


def generate_launch_description():
    sim_share = get_package_share_directory('lux_sim_bringup')
    desc_share = get_package_share_directory('lux_description')
    foxglove_share = get_package_share_directory('foxglove_bridge')

    world_file = os.path.join(sim_share, 'worlds', 'solar_farm.sdf')
    bridge_cfg = os.path.join(sim_share, 'config', 'gz_bridge.yaml')
    pv_cfg_file = os.path.join(sim_share, 'config', 'pv_array_params.yaml')

    with open(pv_cfg_file, 'r', encoding='utf-8') as f:
        pv_cfg = yaml.safe_load(f)
    table_z = float(pv_cfg['pv_array']['table_height_m'])

    enable_foxglove = LaunchConfiguration('foxglove', default='true')

    # 1. Headless Gazebo Harmonic with Mesa swrast/llvmpipe software rendering.
    # MESA_LOADER_DRIVER_OVERRIDE=swrast bypasses Mesa 25's Zink probe cleanly.
    gz_env = []
    if shutil.which('xvfb-run'):
        gz_cmd = [
            'xvfb-run', '-a', '-s', '-screen 0 1280x720x24 +extension GLX +render -noreset',
            'env',
            'MESA_LOADER_DRIVER_OVERRIDE=swrast',
            'GALLIUM_DRIVER=llvmpipe',
            'LIBGL_ALWAYS_SOFTWARE=1',
            'VK_DRIVER_FILES=/usr/share/vulkan/icd.d/lvp_icd.json',
            'gz', 'sim', '-r', '-s', world_file,
        ]
    else:
        gz_env = [
            SetEnvironmentVariable('DISPLAY', ''),
            SetEnvironmentVariable('MESA_LOADER_DRIVER_OVERRIDE', 'swrast'),
            SetEnvironmentVariable('GALLIUM_DRIVER', 'llvmpipe'),
            SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
            SetEnvironmentVariable('VK_DRIVER_FILES', '/usr/share/vulkan/icd.d/lvp_icd.json'),
            SetEnvironmentVariable('EGL_PLATFORM', 'surfaceless'),
        ]
        gz_cmd = ['gz', 'sim', '-r', '-s', '--headless-rendering', world_file]

    gz_sim = ExecuteProcess(
        cmd=gz_cmd,
        output='screen',
    )

    # 2. Robot description (URDF/Xacro -> /robot_description & static sensor TFs)
    robot_desc_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_share, 'launch', 'description.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    # 3. Spawn LuxBot on top of the flat PV array table (slight delay so Gazebo world is ready)
    spawn_robot = TimerAction(
        period=2.5,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                name='spawn_luxbot',
                arguments=[
                    '-name', 'luxbot',
                    '-topic', '/robot_description',
                    '-x', '0.0',
                    '-y', '0.0',
                    '-z', f'{table_z + 0.03:.3f}',
                ],
                output='screen',
            )
        ],
    )

    # 4. Static TF: map -> odom (places odom flush on top of the PV table surface)
    map_to_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_tf',
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', f'{table_z:.3f}',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'map', '--child-frame-id', 'odom',
        ],
        parameters=[{'use_sim_time': True}],
    )

    # 5. Gazebo <-> ROS 2 bridge
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='lux_gz_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen',
    )

    # 6. Synchronized PV Array 3D Markers for Foxglove
    pv_markers = Node(
        package='lux_sim_bringup',
        executable='pv_array_marker_node.py',
        name='pv_array_marker_node',
        parameters=[{'config_file': pv_cfg_file, 'use_sim_time': True}],
        output='screen',
    )

    # 7. Foxglove WebSocket Bridge (port 8765)
    foxglove_launch = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(
            os.path.join(foxglove_share, 'launch', 'foxglove_bridge_launch.xml')
        ),
        launch_arguments={'port': '8765'}.items(),
        condition=IfCondition(enable_foxglove),
    )

    return LaunchDescription([
        DeclareLaunchArgument('foxglove', default_value='true'),
        *gz_env,
        gz_sim,
        robot_desc_launch,
        map_to_odom_tf,
        gz_bridge,
        pv_markers,
        spawn_robot,
        foxglove_launch,
    ])
