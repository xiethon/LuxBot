# LuxBot

基于 ROS 2 Jazzy + Gazebo Harmonic 的清洁机器人软件仓库。

## 源码目录树

```text
LuxBot/
├── .gitignore
├── Makefile                         # 常用 colcon 编译/清理快捷命令
├── README.md
├── docs/
│   ├── PRD.md                       # 项目需求文档
│   └── ARCHITECTURE.md              # 软件总体架构文档
└── src/                             # ROS 2 单仓多包源码目录
    ├── lux_interfaces/              # [公共层] 自定义消息 / 服务 / 动作接口
    ├── lux_description/             # [公共层] 机器人 3D 模型 (URDF/Xacro) 与外参
    ├── lux_mission/                 # [模块 1] 任务调度 (C++)
    ├── lux_map_server/              # [模块 2] 地图管理 (Python)
    ├── lux_planning_control/        # [模块 3] 规划与控制 (C++)
    ├── lux_localization/            # [模块 4] 融合定位 (C++)
    ├── lux_perception/              # [模块 5] 视觉感知 (Python)
    ├── lux_sim_bringup/             # [模块 6 · 仿真态] Gazebo 仿真环境与启动编排
    └── lux_hardware/                # [模块 6 · 实车态] 实车 MCU 与传感器驱动桥接 (C++)
```

## 快速编译（OrbStack Ubuntu 24.04 + ROS 2 Jazzy）

建议将源码保留在 Mac 目录，编译产物放在 Ubuntu 原生目录 `~/lux_ws`（速度最快且不污染 Git 仓库）：

```bash
# 1. 进入 Ubuntu 仿真环境
orb -m pv-sim

# 2. 首次创建工作空间并软链接 src（仅需执行一次）
mkdir -p ~/lux_ws
ln -s /mnt/mac/Users/xiethon/repo/clean/LuxBot/src ~/lux_ws/src

# 3. 编译全部功能包
cd ~/lux_ws
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

# 4. 加载编译结果并验证
source ~/lux_ws/install/setup.bash
ros2 pkg list | grep ^lux_
```
