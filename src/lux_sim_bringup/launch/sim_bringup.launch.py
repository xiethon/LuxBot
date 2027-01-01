"""LuxBot 光伏清洁机器人全栈仿真总启动脚本。

用法:
  ros2 launch lux_sim_bringup sim_bringup.launch.py
  ros2 launch lux_sim_bringup sim_bringup.launch.py foxglove:=false

启动编排 (完整仿真 + 自主导航闭环):
  [仿真适配层]
    1. Gazebo Harmonic 物理世界 (solar_farm.sdf)
    2. robot_state_publisher (URDF 模型与机器人内部 TF)
    3. ros_gz_bridge (Gazebo <-> ROS 2 话题双向翻译)
    4. sim_world_visualizer_node (Foxglove 3D 光伏世界 Marker)
    5. sim_safety_mcu_node (独立硬件防跌落急停安全链: /cmd_vel_nav -> /cmd_vel)
    6. sim_rtk_injector_node (双天线 RTK 协方差修复、真北航向与故障注入)
    7. spawn_luxbot (延迟 2.5s 动态空投机器人到光伏板上)
  [核心自主软件栈]
    8. lux_localization (双天线 RTK + IMU + 轮速融合，动态发布 map -> odom 与 /odometry/global)
    9. lux_map_server (RTK 打点地图管理，发布 /map/boundary 与安全内缩 /map/work_area)
   10. lux_planning_control (弓字形全覆盖航线规划 /plan/coverage_path 与安全掉头跟踪控制)
  [可视化]
   11. foxglove_bridge (8765 端口 WebSocket 服务)
"""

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
    loc_share = get_package_share_directory('lux_localization')
    plan_share = get_package_share_directory('lux_planning_control')
    foxglove_share = get_package_share_directory('foxglove_bridge')

    world_file = os.path.join(sim_share, 'worlds', 'solar_farm.sdf')
    bridge_cfg = os.path.join(sim_share, 'config', 'gz_ros_bridge.yaml')
    world_cfg_file = os.path.join(sim_share, 'config', 'sim_world.yaml')
    loc_cfg_file = os.path.join(loc_share, 'config', 'localization.yaml')
    plan_cfg_file = os.path.join(plan_share, 'config', 'planning_control.yaml')

    with open(world_cfg_file, 'r', encoding='utf-8') as f:
        world_cfg = yaml.safe_load(f)
    table_z = float(world_cfg['pv_array']['table_height_m'])
    origin_lat = float(world_cfg['world']['origin_lat'])
    origin_lon = float(world_cfg['world']['origin_lon'])
    origin_alt = float(world_cfg['world']['origin_alt'])

    enable_foxglove = LaunchConfiguration('foxglove', default='true')

    # 1. Headless Gazebo Harmonic (Mesa swrast/llvmpipe software GL via Xvfb)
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

    gz_sim = ExecuteProcess(cmd=gz_cmd, output='screen')

    # 2. Robot description (/robot_description & internal sensor TFs)
    robot_desc_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_share, 'launch', 'description.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    # 3. Gazebo <-> ROS 2 bridge
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='lux_gz_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen',
    )

    # 4. Synchronized Foxglove 3D world markers
    sim_world_visualizer = Node(
        package='lux_sim_bringup',
        executable='sim_world_visualizer_node.py',
        name='sim_world_visualizer_node',
        parameters=[{'config_file': world_cfg_file, 'use_sim_time': True}],
        output='screen',
    )

    # 5. Simulated independent hardware Safety MCU (/cmd_vel_nav -> /cmd_vel)
    sim_safety_mcu = Node(
        package='lux_sim_bringup',
        executable='sim_safety_mcu_node.py',
        name='sim_safety_mcu_node',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # 6. Dual-antenna RTK conditioner, heading solver & fault injector
    sim_rtk_injector = Node(
        package='lux_sim_bringup',
        executable='sim_rtk_injector_node.py',
        name='sim_rtk_injector_node',
        parameters=[{'use_sim_time': True, 'initial_mode': 'FIXED'}],
        output='screen',
    )

    # 7. Spawn LuxBot on top of PV array after Gazebo world initializes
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

    # 8. Dual-antenna RTK + IMU + Wheel Odom fusion (replaces temporary static map->odom TF!)
    lux_localization = Node(
        package='lux_localization',
        executable='localization_node',
        name='lux_localization_node',
        parameters=[
            loc_cfg_file,
            {
                'use_sim_time': True,
                'origin_lat': origin_lat,
                'origin_lon': origin_lon,
                'origin_alt': origin_alt,
                'table_height_m': table_z,
            },
        ],
        output='screen',
    )

    # 9. RTK Waypoint Map Server (publishes /map/boundary & /map/work_area)
    lux_map_server = Node(
        package='lux_map_server',
        executable='map_server_node',
        name='lux_map_server_node',
        parameters=[{
            'use_sim_time': True,
            'sim_world_config': world_cfg_file,
            'auto_load_sim_boundary': True,
        }],
        output='screen',
    )

    # 10. Boustrophedon Coverage Planner & Trajectory Controller
    lux_planning_control = Node(
        package='lux_planning_control',
        executable='planning_control_node',
        name='lux_planning_control_node',
        parameters=[plan_cfg_file, {'use_sim_time': True}],
        output='screen',
    )

    # 11. Foxglove WebSocket Bridge (port 8765)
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
        gz_bridge,
        sim_world_visualizer,
        sim_safety_mcu,
        sim_rtk_injector,
        lux_localization,
        lux_map_server,
        lux_planning_control,
        spawn_robot,
        foxglove_launch,
    ])
