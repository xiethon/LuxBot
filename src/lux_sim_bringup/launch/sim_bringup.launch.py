"""LuxBot 光伏清洁机器人仿真总启动脚本。

用法:
  ros2 launch lux_sim_bringup sim_bringup.launch.py
  ros2 launch lux_sim_bringup sim_bringup.launch.py foxglove:=false  # 关闭内置 Foxglove 桥接

启动编排顺序 (9 个核心组件):
  1. Gazebo Harmonic 物理世界 (solar_farm.sdf)
  2. robot_state_publisher (解析 URDF 发布 /robot_description 与静态/关节 TF)
  3. map -> odom 静态坐标变换 (将里程计原点对齐到光伏板面高度)
  4. ros_gz_bridge (Gazebo <-> ROS 2 16 路传感器与控制话题双向翻译)
  5. sim_world_visualizer_node (向 Foxglove 3D 面板同步发布与 Gazebo 0 误差对齐的光伏世界可视化)
  6. sim_safety_mcu_node (仿真独立硬件安全 MCU：拦截 /cmd_vel_nav -> 防跌落急停 -> /cmd_vel)
  7. sim_rtk_injector_node (双天线 RTK 协方差修复、真北航向解算与 /sim/set_rtk_mode 故障注入)
  8. spawn_luxbot (延迟 2.5 秒将机器人动态空投到光伏板上)
  9. foxglove_bridge (8765 端口 WebSocket 服务，供 Mac/Windows 端 Foxglove Studio 实时可视化)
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
    # ==================== 路径与共享参数读取 ====================
    # 从 ROS 2 install/share 目录动态定位各依赖包路径，避免写死本机绝对路径
    sim_share = get_package_share_directory('lux_sim_bringup')
    desc_share = get_package_share_directory('lux_description')
    foxglove_share = get_package_share_directory('foxglove_bridge')

    world_file = os.path.join(sim_share, 'worlds', 'solar_farm.sdf')       # Gazebo 物理世界关卡
    bridge_cfg = os.path.join(sim_share, 'config', 'gz_ros_bridge.yaml')   # Gazebo <-> ROS 2 话题映射表
    world_cfg_file = os.path.join(sim_share, 'config', 'sim_world.yaml')  # 仿真世界的唯一参数配置源

    # 读取光伏台面高度，确保机器人空投高度与 map->odom 坐标对齐始终与场地参数一致
    with open(world_cfg_file, 'r', encoding='utf-8') as f:
        world_cfg = yaml.safe_load(f)
    table_z = float(world_cfg['pv_array']['table_height_m'])

    # 外部可传入参数: foxglove:=true/false，控制是否随仿真一起启动 foxglove_bridge
    enable_foxglove = LaunchConfiguration('foxglove', default='true')

    # ==================== 1. 启动无界面 Gazebo 物理世界 ====================
    # OrbStack / 无物理 GPU 虚拟机中，Ubuntu 24.04 的 Mesa 25 默认会优先探测 Zink (OpenGL-over-Vulkan)
    # 导致找不到物理显卡报错；这里优先用 xvfb-run 提供虚拟 GLX 屏幕，并显式强制走 swrast/llvmpipe 软件 OpenGL。
    gz_env = []
    if shutil.which('xvfb-run'):
        gz_cmd = [
            # 开启虚拟帧缓冲 (+extension GLX 供 Ogre 创建虚拟相机渲染上下文)
            'xvfb-run', '-a', '-s', '-screen 0 1280x720x24 +extension GLX +render -noreset',
            'env',
            'MESA_LOADER_DRIVER_OVERRIDE=swrast',  # 绕过 Mesa 25 Zink 探测，直接加载 swrast_dri.so
            'GALLIUM_DRIVER=llvmpipe',             # 指定 CPU 软件光栅化驱动
            'LIBGL_ALWAYS_SOFTWARE=1',             # 强制软件渲染，避免误用虚拟 /dev/dri/card0
            'VK_DRIVER_FILES=/usr/share/vulkan/icd.d/lvp_icd.json',  # Vulkan CPU 回退兜底 (Lavapipe)
            # -r: 启动后立即运行仿真时钟; -s: 仅运行后台物理服务器 (不弹 Gazebo GUI 窗口)
            'gz', 'sim', '-r', '-s', world_file,
        ]
    else:
        # 若宿主机未安装 xvfb-run，回退到 Gazebo 原生 EGL surfaceless 无头渲染模式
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

    # ==================== 2. 发布机器人模型与静态/关节 TF 树 ====================
    # 调用 lux_description 内的 description.launch.py:
    # 解析 luxbot.urdf.xacro -> 发布 /robot_description，并持续广播 base_footprint 到各传感器/车轮的 TF
    robot_desc_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_share, 'launch', 'description.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    # ==================== 3. 动态空投机器人到光伏板上 ====================
    # 场地 (solar_farm.sdf) 与机器人 (lux_description) 解耦；
    # 延迟 2.5 秒等待 Gazebo 世界与 /robot_description 就绪后，将机器人投放到台面上方 +3cm 处平稳落地。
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

    # ==================== 4. 临时静态 TF: map -> odom ====================
    # Gazebo 差速插件发布的 odom->base_footprint 从 (0, 0, 0) 开始计数，而光伏板位于 map 系的 z=table_z 高度；
    # 此处先用静态变换将 odom 原点抬升至光伏台面，使 Foxglove 3D 中轮子精准贴合板面。
    # TODO(Step 3): 接入双天线 RTK + EKF 后，该静态节点将移除，改由 lux_localization 动态发布 map->odom。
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

    # ==================== 5. 启动 Gazebo <-> ROS 2 话题翻译桥 ====================
    # 按 config/gz_ros_bridge.yaml 将 15 路仿真传感器上行 (GZ_TO_ROS) 与 1 路控制指令下行 (ROS_TO_GZ) 桥接打通
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='lux_gz_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen',
    )

    # ==================== 6. 发布 Foxglove 3D 光伏世界可视化 ====================
    # Foxglove 不直接读取 Gazebo 的 SDF；此节点读取同一份 sim_world.yaml 发布 /sim/world_markers，
    # 保证 Foxglove 3D 画面中的光伏板与 Gazebo 物理碰撞体 0 误差对齐。
    sim_world_visualizer = Node(
        package='lux_sim_bringup',
        executable='sim_world_visualizer_node.py',
        name='sim_world_visualizer_node',
        parameters=[{'config_file': world_cfg_file, 'use_sim_time': True}],
        output='screen',
    )

    # ==================== 7. 启动仿真安全 MCU (独立防跌落急停安全链) ====================
    # 拦截上层速度指令 (/cmd_vel_nav)，结合四角防跌落探头与 IMU 倾角实时裁决后下发到底盘 (/cmd_vel)
    sim_safety_mcu = Node(
        package='lux_sim_bringup',
        executable='sim_safety_mcu_node.py',
        name='sim_safety_mcu_node',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # ==================== 8. 启动双天线 RTK 信号整形与故障注入节点 ====================
    # 修复 Gazebo NavSat 零协方差问题，用主/副两天线解算真北航向 (/gnss/heading)，支持一键故障注入
    sim_rtk_injector = Node(
        package='lux_sim_bringup',
        executable='sim_rtk_injector_node.py',
        name='sim_rtk_injector_node',
        parameters=[{'use_sim_time': True, 'initial_mode': 'FIXED'}],
        output='screen',
    )

    # ==================== 9. 启动 Foxglove WebSocket 服务 ====================
    # 监听 8765 端口，供宿主机 Foxglove Studio 通过 ws://localhost:8765 (或 pv-sim.orb.local:8765) 实时接入
    foxglove_launch = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(
            os.path.join(foxglove_share, 'launch', 'foxglove_bridge_launch.xml')
        ),
        launch_arguments={'port': '8765'}.items(),
        condition=IfCondition(enable_foxglove),
    )

    # 按依赖顺序组装并返回完整启动描述
    return LaunchDescription([
        DeclareLaunchArgument('foxglove', default_value='true'),
        *gz_env,
        gz_sim,
        robot_desc_launch,
        map_to_odom_tf,
        gz_bridge,
        sim_world_visualizer,
        sim_safety_mcu,
        sim_rtk_injector,
        spawn_robot,
        foxglove_launch,
    ])
