# LuxBot

基于 ROS 2 Jazzy + Gazebo Harmonic 的清洁机器人软件仓库。

> **LuxBot** = **Lux**（光照度单位）+ **Bot**（机器人），寓意清扫积灰、释放最大受光效率。

## 总体架构

系统采用 **“上位机智能层（ROS 2）+ 底层执行与安全层（仿真 / 真机）”** 分层架构，上层核心模块与底层通过统一 ROS 2 接口解耦，实现仿真与实车代码同源复用：

```mermaid
flowchart TB
    classDef ui fill:#f1f5f9,stroke:#64748b,stroke-width:1.5px,color:#0f172a
    classDef decision fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e3a8a
    classDef algo fill:#f0fdf4,stroke:#16a34a,stroke-width:1.5px,color:#14532d
    classDef hal fill:#fefce8,stroke:#ca8a04,stroke-width:1.5px,color:#713f12
    classDef sim fill:#faf5ff,stroke:#9333ea,stroke-width:1.5px,color:#581c87
    classDef hw fill:#fff7ed,stroke:#ea580c,stroke-width:1.5px,color:#7c2d12
    classDef container fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#334155
    classDef subrow fill:#ffffff,stroke:#cbd5e1,stroke-width:1px,stroke-dasharray:4 3,color:#475569

    UI(["云端调度 & Foxglove 仿真"]):::ui

    subgraph Brain[" Ubuntu 24.04 + ROS 2 Jazzy"]
        direction TB

        subgraph TopRow["决策与地图层"]
            direction LR
            Mission["<b>任务调度</b><br/>lux_mission<br/>状态机 / 断点续扫 / 异常处理"]:::decision
            Map["<b>地图管理</b><br/>lux_map_server<br/>RTK 打点地图 / 视觉自校准"]:::decision
            Mission -.->|"查询地图与边界"| Map
        end

        subgraph AlgoRow["感知 · 定位 · 规划控制层"]
            direction LR
            Vision["<b>视觉感知</b><br/>lux_perception<br/>边框 / 板缝 / 端头 / 障碍识别"]:::algo
            Loc["<b>融合定位</b><br/>lux_localization<br/>RTK + IMU + 轮速 + 视觉约束"]:::algo
            Plan["<b>规划与控制</b><br/>lux_planning_control<br/>全覆盖航线 / 沿边纠偏 / 掉头避障"]:::algo
            Vision -->|"边界约束"| Loc
            Loc -->|"全局位姿"| Plan
        end

        TopRow <-->|"任务指令 / 地图与校准"| AlgoRow
    end

    subgraph HAL["统一 ROS 2 抽象层"]
        direction LR
        Ifc["<b>标准接口</b><br/>lux_interfaces<br/>自定义消息 / 服务 / 动作"]:::hal
        Desc["<b>模型与外参</b><br/>lux_description<br/>URDF 模型 / 传感器外参"]:::hal
        Ifc ~~~ Desc
    end

    subgraph Bottom["底层执行与安全层 · 仿真与实车二选一"]
        direction LR
        Sim["<b>仿真态 · lux_sim_bringup</b><br/>Gazebo Harmonic + 虚拟传感器"]:::sim
        Real["<b>实车态 · lux_hardware</b><br/>安全 MCU + 独立防跌落 + 真实传感器"]:::hw
        Sim ~~~ Real
    end

    UI <-->|"任务下发 / 状态上报"| Brain
    Brain <-->|"传感上行 / 控制下行"| HAL
    HAL <-->|"模式切换"| Bottom

    class Brain,HAL,Bottom container
    class TopRow,AlgoRow subrow
```

### 核心模块职责

| 模块 | 对应功能包 | 核心职责 | 主要输入 / 输出 |
| :--- | :--- | :--- | :--- |
| **任务调度** | `lux_mission` | 整机作业状态机编排，负责任务接单、断点续扫、低电返航及异常接管。 | **输入**：云端指令、定位与安全状态<br>**输出**：阶段性任务指令、清扫机构启停、进度上报 |
| **地图管理** | `lux_map_server` | 管理基于 RTK 打点构建的固定坐标系矢量地图，并在首趟作业时吸收视觉边框数据自动校准地图偏差。 | **输入**：RTK 打点边界、视觉真实边框<br>**输出**：作业区多边形边界、缝隙区、禁行区与充电桩位姿 |
| **视觉感知** | `lux_perception` | 处理前后相机画面，实时识别板面有效区、铝边框、拼缝、端头悬空及障碍物，并评估强反光/扬尘下的图像健康度。 | **输入**：前后相机图像、IMU 姿态<br>**输出**：边框距离与航向偏差、端头/板缝距离、障碍物信息 |
| **融合定位** | `lux_localization` | 融合双天线 RTK、IMU、轮速里程计与视觉边界约束，在斜坡、打滑或短时失星时输出连续稳定的全局位姿。 | **输入**：RTK、IMU、轮速、视觉边框约束<br>**输出**：全局/局部融合位姿与定位置信度 |
| **规划与控制** | `lux_planning_control` | 基于地图边界生成全覆盖弓字形航线；直行阶段融合 RTK 与视觉贴边纠偏，端头自动减速掉头并在安全边界内绕障。 | **输入**：矢量地图、实时位姿、视觉边界与障碍物、任务指令<br>**输出**：底盘目标速度与动作指令 |
| **底层执行与安全** | `lux_sim_bringup` / `lux_hardware` | 仿真态提供 Gazebo 虚拟环境与传感器桥接；实车态对接安全 MCU 与真实传感器，内置独立于上位机的硬件防跌落急停链路。 | **输入**：目标速度指令、硬件防跌落探头信号<br>**输出**：传感器数据、电量与硬件安全告警 |
| **公共抽象层** | `lux_interfaces` / `lux_description` | 定义跨包通信的 ROS 2 自定义消息/服务/动作，以及机器人统一 URDF 几何模型与传感器外参，保证仿真与实车同源复用。 | 为全系统提供统一的数据契约与 TF 坐标外参 |

### 核心交互协作时序

```mermaid
sequenceDiagram
    autonumber
    participant Op as 云端 / 运维
    participant Map as 地图管理<br/>(lux_map_server)
    participant Mission as 任务调度<br/>(lux_mission)
    participant Plan as 规划与控制<br/>(lux_planning_control)
    participant LV as 定位与视觉<br/>(localization / perception)
    participant Bottom as 底层执行与安全<br/>(sim / hardware)

    Op->>Map: 导入 RTK 打点边界地图
    Op->>Mission: 下发目标区域清扫任务
    Mission->>Plan: 请求生成全覆盖弓字形航线
    Map-->>Plan: 返回作业区多边形与禁行区
    Plan-->>Mission: 航线就绪

    loop 持续清扫与纠偏闭环
        Bottom->>LV: 实时上报 RTK / IMU / 轮速 / 相机图像
        LV->>Plan: 输出融合位姿 + 边框偏差 + 端头/障碍信息
        Plan->>Bottom: 下发纠偏速度指令 (直行 / 过缝 / 端头掉头)
        Bottom-->>Mission: 回传电量、清扫进度与安全状态
        LV-->>Map: 首趟作业回传真实边框，自动校准地图
    end

    alt 任务完成或低电量
        Mission->>Plan: 触发返航回充指令
        Plan->>Bottom: 导航对接充电桩
    else 触发硬件防跌落或严重故障
        Bottom-->>Bottom: MCU 硬件级立即急停锁死
        Bottom->>Mission: 上报急停告警并挂起任务
        Mission->>Op: 推送故障告警与黑匣子摘要
    end
```

## 源码目录树

```text
LuxBot/
├── .gitignore
├── Makefile                         # 常用 colcon 编译/清理快捷命令
├── README.md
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
