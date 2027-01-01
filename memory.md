# ZX200 挖掘机仿真项目记忆

更新于 2026-12-25（上海时间） · 工作区 `/home/ronghaoyu/Projects/codexs` · ROS 包 [grain_excavator_sim](src/grain_excavator_sim/)

**接手结论**　第一阶段四轴 ROS 2 Control 已完成并设为默认。`drive:=dtt_hydraulic` 已将 DTT 速度与流量分配接入双腔压力动力学，供键盘、固定轨迹和自主挖掘使用。2026-12-19 的扭矩反算说明仅适用于旧版。自主模式已接入四台车载雷达、OctoMap、FCL、装斗量反馈、OMPL RRTConnect 和 TOPPRA。仍缺实机标定和完整泵阀回路。

用户希望获得接近真实挖掘机的键盘驾驶体验，以日本土木研究所 PWRI 的 OPERA ZX200 为主要对照。优先复用开源代码，保持 ROS 2 Humble 兼容。保留原有启动入口、自动倒粮、手动履带、车顶相机、RViz2 和旧版回退。当前范围为仿真，未授权接入实机。

## 快速恢复

本机环境为 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11.10.2、ODE。运行前切到工作区根目录。[demo.sh](demo.sh) 会增量编译并加载工作区。每次选择一个启动命令，切换模式先退出原场景。

| 用途 | 命令 |
| --- | --- |
| 连续粮食船舱自主挖掘与四雷达 | `./demo.sh bulk rviz:=true` |
| 串联液压手动驾驶 | `./demo.sh manual drive:=dtt_hydraulic rviz:=true` |
| 串联液压自主挖掘 | `./demo.sh auto` |
| 最多 5 轮，B 区达到 0.03 m³ 提前结束 | `./demo.sh auto dig_cycles:=5 transfer_goal_m3:=0.03` |
| 四雷达与 RViz2 | `./demo.sh auto rviz:=true camera:=false` |
| 标准自动演示 | `./demo.sh` |
| 标准手动驾驶 | `./demo.sh manual` |
| 液压驾驶加车顶相机 | `./demo.sh manual drive:=hydraulic rviz:=true` |
| 液压自动演示，无窗口无相机 | `./demo.sh drive:=hydraulic gui:=false camera:=false` |
| 原 Gazebo 插件对照 | `./demo.sh drive:=legacy` |
| 旧版 ODE 离线回归 | `./demo.sh check`，仅覆盖旧控制算法 |

[README](README.md) 有完整键位和启动参数。[控制与液压文档](docs/control-and-hydraulics.md) 记录了压力单位、控制接口及验证结果。[默认任务](src/grain_excavator_sim/config/demo.yaml) 为 A 区挖取、回转 90°、B 区卸料、复位，共两轮。

## 2026-12-17 完成的工作

| 范围 | 当前实现及维护入口 |
| --- | --- |
| 机构与物料 | 将 ZX200 HD 网格按部件转换为 STL，调整各节臂比例和销轴，完善斗壁、挡板、五个斗齿、伸缩缸与四连杆显示。支持细粒 243 簇和粗粒 72 簇，碰撞体仍为等效球。[转换工具](src/grain_excavator_sim/tools/convert_zx200.py) · [场景](src/grain_excavator_sim/scripts/world.py) |
| 驾驶与视觉 | [键盘节点](src/grain_excavator_sim/scripts/excavator_keyboard.py) 支持双履带、四轴联动、三挡、失焦清零、空格急停和 Enter 解锁。车顶相机 800×480、目标 15 Hz，发布图像和内参。[RViz2 配置](src/grain_excavator_sim/config/cab_camera.rviz) |
| 第一阶段 | [Xacro](src/grain_excavator_sim/config/control.xacro) 注册四轴速度命令和位置、速度反馈。[控制器配置](src/grain_excavator_sim/config/controllers.yaml) 采用一个 controller_manager、一个状态广播器和一个运动控制器。手动走 JointGroupVelocityController，自动走 JointTrajectoryController 与 [FollowJointTrajectory 客户端](src/grain_excavator_sim/scripts/trajectory.py)。控制器激活后再发目标。 |
| 执行与保护 | [仿真硬件](src/grain_excavator_sim/src/system.cpp) 保留标准模式速度电机的力矩上限，检查摇杆和转发超时 250 ms。手动急停锁存后需六轴归零并发送按钮 [0, 1] 解锁。自动急停取消轨迹，重启场景恢复。[场景插件](src/grain_excavator_sim/src/plugin.cpp) 负责履带、转发、阶段和计数。 |
| 第二阶段 | [压力求解器](src/grain_excavator_sim/src/fluid.hpp) 模拟双大臂缸、斗杆缸、铲斗缸、回转马达、双腔压缩、阀芯滞后、共享供油、限压和静载预压。根据实际仿真速度与销轴力臂计算力矩。双泵总流量 388 L/min，供压与回转上限 34.3 MPa，缸口过载上限 39.2 MPa。 |
| 轨迹修正 | 首次液压试验在卸料后复合抬臂时铲斗误差达到 0.454 rad，超过 0.45 rad 容差并中止。[分段计时](src/grain_excavator_sim/scripts/flow_plan.py) 按每段 41 个采样点估算需油量，预留 15% 流量，配合[液压增益](src/grain_excavator_sim/config/hydraulic_gains.yaml)。默认 scoop 延至 3.24 s，raise 延至 3.58 s，保留原容差。 |

### 后续修改需保持的约定

- [启动文件](src/grain_excavator_sim/launch/demo.launch.py) 区分手动移动底盘与自动固定底盘。手动仍用 Gazebo 履带插件。四轴按 swing、boom、arm、bucket 排列，读取 ROS 状态以关节名匹配。
- SDF 装配姿态对应零读数。[机器人描述](src/grain_excavator_sim/scripts/description.py) 与轨迹共用首路点角度，液压层计算几何时加回初始角。当前大臂 3.65 m、斗杆 2.85 m。改动销轴需同步核对 world.py、flow_plan.py、fluid.hpp 和[可视油缸插件](src/grain_excavator_sim/src/hydraulics.cpp)。
- controller_manager 运行在 100 Hz，物理步长 2 ms。液压层每个物理步按相邻仿真时间差积分，独占 SetForce。标准模式使用 ODE 速度电机。避免重复写关节或重复发布 /joint_states、相机 TF。
- 关键话题包括 /grain/levers、/grain/estop、/grain/phase、/grain/counts、/grain/base_pose、/grain/cab_camera/image_raw、/grain/cab_camera/camera_info。液压遥测 /grain/hydraulics 使用 control_msgs/msg/DynamicJointState，按字段名取压强 Pa、流量 m³/s 和力矩 N·m。总泵流量在每行重复，勿累加。/joint_states 未提供实测 effort。

## 当日验证基线

最后保存的 `colcon test-result --verbose` 汇总为 23 项，零错误、零失败、零跳过。[测试目录](src/grain_excavator_sim/test/) 包含几何、描述、轨迹、键盘与液压测试。以下为独立的 Gazebo 联调与旧版离线记录。细粒场景共 243 簇，计数依次为 A 区、B 区、区外。

| 模式 | 两轮仿真时长 | 第一次 | 第二次 | 结果 |
| --- | --- | --- | --- | --- |
| Gazebo legacy | 52.2 s | 180 / 55 / 8 | 未记录 | done |
| Gazebo standard | 52.2 s | 180 / 56 / 7 | 181 / 50 / 12 | 两次 SUCCEEDED |
| Gazebo hydraulic | 56.64 s | 176 / 64 / 3 | 174 / 61 / 8 | 两次 SUCCEEDED |
| ODE 离线 check | 52.2 s | 200 / 41 / 2 | 未记录 | 峰值角误差 0.060254 rad |

手动已验证行走、转向、联动、停发摇杆、急停与中立解锁。已收到相机图像并查到 world 到 cab_camera_optical_frame 的 TF。自动急停返回 CANCELED。独立回转测试将步长从 2 ms 减至 1 ms，终角差约 0.000004 rad。接触顺序和轨迹时长影响计数，现有样本不足以证明效率提升。

本机原始日志在 `.check/` 下，主要为 `legacyfinal.log`、`full.log`、`stdfinal.log`、`fluidfull.log`、`fluidfinal.log`、`stdcancel.log`、`oldfinal.log`。该目录被忽略，换机时按上表重新验收。复跑自动化测试可执行以下命令。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select grain_excavator_sim --symlink-install --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select grain_excavator_sim
colcon test-result --verbose
```

## 未完成项与建议顺序

下列顺序是接手建议。前两项延续用户已提出的控制兼容性和液压真实性目标，其余作为后续选项。

1. **补齐整机验收。** 把临时 ROS 联调脚本整理成可重复测试，覆盖关节写入权、转发中断、暂停恢复、控制器重新激活时的旧指令、带载保持、卡斗和急停。用相同场景比较 2 ms 与 1 ms 的整机压力峰值、动作时间、角误差和实时率，保留多轮记录。
2. **完成液压标定和回路验证。** 获取可合法复用的实测数据，核对销轴、缸行程、惯量、压力与流量曲线。当前有效体积模量 600 MPa、阀芯时间常数 45 ms、余隙容积和阻尼为仿真假设。尚缺发动机功率约束、负载敏感泵调节、斗杆再生、履带液压和独立实机验证。可先用 OpenHydraulics 做单缸对照，再评估整机耦合。
3. **按 PWRI OPERA 对齐仿真接口。** [PWRI 包说明](https://github.com/pwri-opera/zx200_ros2/blob/9dde6787e02ca58870f71b9bfd06c3bddb33f2b1/README.md) 包含四轴 MoveIt 2 配置、含 bucket_end_joint 的硬件描述及多种命令接口。本地斗齿使用固定 bucket_tip_link，外部命令仅 velocity，自动轨迹为固定路点加逆运动学。尚未提供 MoveIt 2 规划、位置或力矩命令接口、OPERA 仿真器适配和兼容性测试。后续先核对坐标系、零位、限位与消息映射。实机 COM3 驱动不在当前范围。
4. **提高作业真实性。** 相机目前用于观察，尚无料堆感知和自主选点。颗粒接触、密度、摩擦与撒料仍待实验校准，簇数不能换算实机吨位。Gazebo Classic 已停止维护，若迁移新版 Gazebo，优先保持上层话题和 Action 稳定。

## 开源项目与来源台账

### 直接复用或作为主要对照

| 项目及固定来源 | 使用情况 |
| --- | --- |
| [PWRI OPERA / zx200_ros2](https://github.com/pwri-opera/zx200_ros2/tree/9dde6787e02ca58870f71b9bfd06c3bddb33f2b1) | 日本土木研究所项目，主要对照。[控制描述](https://github.com/pwri-opera/zx200_ros2/blob/9dde6787e02ca58870f71b9bfd06c3bddb33f2b1/zx200_moveit_config/config/zx200.ros2_control.xacro) 和[速度配置](https://github.com/pwri-opera/zx200_ros2/blob/9dde6787e02ca58870f71b9bfd06c3bddb33f2b1/zx200_moveit_config/config/ros2_velocity_controllers.yaml) 用于接口设计。DTT 的网格也参考了该机的尺寸和销轴。 |
| [DTT / Construction Site Simulation](https://github.com/dtt-github/construction-site-simulation/tree/201ea9fb41f25ef912b9790b6fda381473eab20d) | Apache-2.0。转换 [ZX200 HD 网格](https://github.com/dtt-github/construction-site-simulation/blob/201ea9fb41f25ef912b9790b6fda381473eab20d/assets/machinery/zx200_hd.glb)，参考 [Blender 几何](https://github.com/dtt-github/construction-site-simulation/blob/201ea9fb41f25ef912b9790b6fda381473eab20d/assets/blender/zx200_hd.py)。原样保留 [hydraulics.py](src/grain_excavator_sim/scripts/third_party/hydraulics.py)，由[构建脚本](src/grain_excavator_sim/scripts/hydraulic_parameters.py)读取参数，轨迹计时复用其 Linkage。保留[网格声明](src/grain_excavator_sim/meshes/NOTICE)、[源码声明](src/grain_excavator_sim/scripts/third_party/NOTICE)和[许可证](src/grain_excavator_sim/LICENSE)。 |
| [ros2_control](https://github.com/ros-controls/ros2_control) 2.54.4 与 [ros2_controllers](https://github.com/ros-controls/ros2_controllers) 2.54.1 | 直接使用已安装的 Humble 控制器管理器、硬件接口、关节状态广播器、速度和轨迹控制器。 |
| [gazebo_ros2_control 0.4.10](https://github.com/ros-controls/gazebo_ros2_control/tree/0.4.10) | 先运行[官方示例](https://github.com/ros-controls/gazebo_ros2_control/tree/0.4.10/gazebo_ros2_control_demos)验证速度、位置和力接口。项目直接使用桥接插件，自行实现受力约束和液压执行层。 |
| [Gazebo Classic 11](https://github.com/gazebosim/gazebo-classic/tree/gazebo11) 与 [gazebo_ros_pkgs](https://github.com/ros-simulation/gazebo_ros_pkgs) | 使用 ODE、[履带插件](https://github.com/gazebosim/gazebo-classic/blob/gazebo11/plugins/SimpleTrackedVehiclePlugin.cc)、gazebo_ros 和 gazebo_plugins 3.9.0 的相机插件。 |
| [xacro](https://github.com/ros/xacro) 2.1.1、[robot_state_publisher](https://github.com/ros/robot_state_publisher) 3.0.3、[RViz2](https://github.com/ros2/rviz) 11.2.30 | 直接使用模型描述、TF 发布和图像显示组件。 |
| [OpenHydraulics v2.0.0](https://github.com/modelica-3rdparty/OpenHydraulics/tree/v2.0.0) | BSD-3-Clause。[挖掘机液压子系统](https://github.com/modelica-3rdparty/OpenHydraulics/blob/v2.0.0/OpenHydraulics/Examples/Excavator/SubSystems/HydraulicsSubSyst.mo) 用于回路选型。本机当时缺少 OpenModelica，尚未编译、导入 FMU 或联调。 |

DTT 的液压源码引用了 [PWRI 阶跃试验论文，ISARC 2025](https://doi.org/10.22260/ISARC2025/0054)。其中部分数值由上游标为暂定。后续可据此寻找公开测量数据，当前项目尚未用原始数据独立标定。

### 最初规划时明确列出的七个参考项目

以下是前期调研中向用户列出的基准清单。原表中的星级表示当时对本项目的预估借鉴价值，并非项目质量评级、兼容性结论或集成状态。当前已复核仓库首页用途。此七项清单与后文“五个早期候选”是两次不同调研记录，不能相互替代。除已注明固定版本的项目外，原清单没有保存当时 commit SHA，链接指向仓库主页。

| 原始排序及项目 | 原先列出的核心用途 | 本项目当前关系 |
| --- | --- | --- |
| ★★★★★ [PWRI ZX200 ROS2](https://github.com/pwri-opera/zx200_ros2) | ZX200 ROS 2 包，包含实机或仿真运行所需的节点，以及 MoveIt 2、作业机描述和控制配置 | 主要对照。已借鉴四轴 ros2_control 描述和速度控制器配置。未移植其实机通信与完整 MoveIt 配置。已核对的配置快照为 `9dde6787`，见下文来源记录。 |
| ★★★★★ [PWRI OperaSim-AGX](https://github.com/pwri-opera/OperaSim-AGX) | Unity 与 AGX Dynamics 仿真，通过 ROS 消息控制挖掘机、履带运输车、推土机等，并仿真土体。部分 AGX 功能需要许可证 | 前期参考项目。当前项目仍运行 Gazebo Classic 与 ODE，未集成 AGX、Unity 或其 ROS 桥接。该仓库没有固定在当时查看的 commit。 |
| ★★★★ [PWRI OperaSim-PhysX](https://github.com/pwri-opera/OperaSim-PhysX) | Unity、NVIDIA PhysX 与 ROS 通信的 OPERA 仿真项目 | 前期参考项目。当前没有集成 Unity、PhysX 或 ROS-TCP-Connector，亦未复用其代码。该仓库没有固定在当时查看的 commit。 |
| ★★★★★ [PWRI COM3 ROS](https://github.com/pwri-opera/com3_ros) | COM3 ROS 消息与挖掘机接口实现。上游定义 `JointCmd` 和 `FluidPressureArray` 消息 | 只作为接口和压力消息格式参考。当前没有依赖 COM3 消息包，没有接入 COM3 实机链路，也没有实现消息转换。该仓库没有固定在当时查看的 commit。 |
| ★★★★ [PWRI COM3 Teleop](https://github.com/pwri-opera/com3_ros_teleop) | 面向 com3_ros 的摇杆遥操作包 | 只作人工遥操作方案参考。当前键盘面板和 `/grain/levers` 消息为本项目自编，未复用其摇杆代码，也没有 COM3 实机控制连接。该仓库没有固定在当时查看的 commit。 |
| ★★★★★ [MathWorks Autonomous Excavator](https://github.com/mathworks-robotics/autonomous-excavator) | MATLAB、Unreal、Simulink/Simscape 自主挖掘开发环境，包含 LiDAR 数据、占据图与机械臂路径规划 | 参考四雷达融合、自身回波剔除、占据图和碰撞检查的流程。用 Gazebo 和 ROS 2 C++ 实现，未复用其代码和素材。自由空间避障使用 OMPL RRTConnect。仓库许可为 BSD-3-Clause。未记录调研时的 commit。 |
| ★★★★★ [Construction Site Simulation](https://github.com/dtt-github/construction-site-simulation) | 挖掘机液压、GPU MPM 土壤及多种施工机械协同仿真 | 已复用模型素材和液压参考代码。当前集成保留了 ZX200 HD 网格来源，以及 `phase2/hydraulics.py`，用于参数生成和连杆几何；本项目仍使用 Gazebo ODE 的简化颗粒，不包含其 GPU MPM 土壤或整套多机协同仿真。固定版本 `201ea9f`，详见上文。 |

### 其他已记录的开源依赖和测试来源

这些补充条目不是用户引用的早期七项清单，独立保留以区分框架依赖和工程机械参考项目。

| 项目 | 使用情况 |
| --- | --- |
| [ros2_control](https://github.com/ros-controls/ros2_control) 2.54.4 与 [ros2_controllers](https://github.com/ros-controls/ros2_controllers) 2.54.1 | 使用本机 Humble 版本的控制器管理、硬件接口、关节状态广播、速度和轨迹控制器。 |
| [gazebo_ros2_control 0.4.10](https://github.com/ros-controls/gazebo_ros2_control/tree/0.4.10) | 直接使用 Gazebo/ROS 桥接插件，并运行过官方示例验证环境。受力限幅和液压执行层为本项目代码。 |
| [Gazebo Classic 11](https://github.com/gazebosim/gazebo-classic/tree/gazebo11) 与 [gazebo_ros_pkgs](https://github.com/ros-simulation/gazebo_ros_pkgs) | 使用 ODE、履带插件、gazebo_ros 和相机插件。 |
| [xacro](https://github.com/ros/xacro)、[robot_state_publisher](https://github.com/ros/robot_state_publisher)、[RViz2](https://github.com/ros2/rviz) | 使用 ROS 2 模型描述、TF 发布和图像查看工具。 |
| [OpenHydraulics v2.0.0](https://github.com/modelica-3rdparty/OpenHydraulics/tree/v2.0.0) | 仅用于液压回路选型。机器没有 OpenModelica，未编译或联调。 |
| [PWRI 阶跃试验论文，ISARC 2025](https://doi.org/10.22260/ISARC2025/0054) | 上游液压代码引用的试验数据来源之一。当前项目没有用原始实测曲线完成独立标定。 |

### 额外初筛的仓库

以下五个仓库另有当时的目录树记录。未确认引入其代码或资产。

- [KennyVilella/excavator_simulator_mujoco](https://github.com/KennyVilella/excavator_simulator_mujoco/tree/4251c862e0b4e6aec25069d48894d5bd9939813d) · MuJoCo 模型和插件。
- [mathworks-robotics/autonomous-excavator](https://github.com/mathworks-robotics/autonomous-excavator/tree/aa35f433319895b3dbea0352a5c9495a23ef4c8e) · 与最初七项清单中的 MathWorks 项目为同一仓库，目录树初筛快照为 `aa35f43`。没有复用其代码。
- [mizolotu/smart_excavator](https://github.com/mizolotu/smart_excavator/tree/c9c5a509bbbba5ad9d3616f26c9c32e91be28408) · 仿真环境和策略。
- [lancepharand11/newton_excavator](https://github.com/lancepharand11/newton_excavator/tree/766446dcb605f0a6ff64a4c4d43a4aee2bc9f061) · Newton 仿真候选。
- [zggg1p/ROS-based-autonomous-navigation-and-excavation-control-for-excavators](https://github.com/zggg1p/ROS-based-autonomous-navigation-and-excavation-control-for-excavators/tree/fe9748b044e4f6ddb93ea62788902b36c82d8dfa) · catkin 工作区、导航与挖掘控制候选。

## 2026-12-19 · 液压参考模型澄清

复核 DTT 固定版本的 `phase2/hydraulics.py` 和 `phase2/excavator_server.py` 后，确认上游液压方法不是双腔压力动态积分。上游按阀开度、各方向流量和共享泵得到速度参考，以主溢流压力、面积和机构力臂计算力矩界限，通过受限 PD 力矩让刚体关节跟踪速度。受载压力从力矩和力臂反算。可选加入 PWRI 实测命令延迟和阀滞后。上游土体用 Newton/MuJoCo 刚体与 MPM 土体双向耦合。

本项目直接复用上游 `hydraulics.py` 的参数和 Linkage 几何；`flow_plan.py` 用流量限制延长部分轨迹。`fluid.hpp` 的油腔容积、有效体积模量、压力状态积分和压力差力矩为本项目另行编写的简化模型。它并非上游模型的 C++ 移植。当前双腔压力更新仍使用共享的简化流量失配量，尚未实现两腔独立的阀口流量方程。整机液压精度仍未标定。

详细比较见 [控制与液压文档](docs/control-and-hydraulics.md)。

## 后续更新方式

下次继续时先读本文和控制文档，核对源码后再开工。每次完成一个阶段，按日期追加改动、测试条件与结果、遗留问题、采用的上游版本和授权记录。勿把选型候选写成已集成组件。

## 2026-12-19 · DTT 负载受限执行器移植

### 完成内容

- 新增 src/dtt_hydraulics.hpp 与 drive:=dtt_hydraulic。复用 DTT 固定提交 201ea9f 的速度、方向阀流量、双泵共享、主溢流力矩上限、扭矩到压力反算思想。NOTICE 记录 C++ 改写出处和许可证。
- 保留 standard 默认模式、原 hydraulic 双腔动态模型以及 ROS 2 Control 四轴 velocity 接口。手动摇杆、轨迹客户端、控制器和急停入口兼容。dtt_relief 默认 1，可在 (0,1] 内降低工作溢流压力。该参数不调低口保护压力。
- DTT 不积分双腔压力，载荷压力从实际受限执行器扭矩和当前缸力臂反算。新增 DynamicJointState 字段提供速度参考、实测速度、执行扭矩和当前扭矩上下限。履带仍由 Gazebo 插件驱动。
- DTT 与原 hydraulic 均按泵/阀流量约束自动轨迹时长。默认路径单轮 56.64 秒。

### 验证

- DTT 模式粗粒 72 簇一轮和细粒 243 簇两轮轨迹均到达 Action SUCCEEDED。细粒第二轮完成时 A/B/其他为 145/69/29，颗粒结果受接触顺序影响。
- 细粒双轮的四轴最大采样跟踪误差约为 0.009/0.022/0.026/0.034 rad。
- 手动以 dtt_relief:=0.4 下放大臂到地面接触，空载速度约 0.18 rad/s，接触后速度降到接近零，压力达到 13.72 MPa；反向命令后能释放受阻。底盘接触工况最多抬升约 0.10 m，属于粗略停转演示，不是刚性固定机架上的力值标定。
- 新增 DTT 的流量共享、斗杆再生、急停、中立保持、溢流力矩边界、参数描述测试。修复初次运行发现的测试用例错误后，执行 colcon test --packages-select grain_excavator_sim 与完整结果检查。

### 边界和后续

- 没有移植 DTT Newton/MuJoCo、MPM、阀动态延迟、发动机功率限制或完整泵阀回路。压力字段为扭矩反算。模型使用 Gazebo ODE 和本地缩放销轴几何。
- dtt_relief 是仿真调参接口，不构成实机调压或安全保证。上游与本地几何、质量、泵阀值均未通过本机实测液压压力独立标定。
- 仍需完成整机接触工况步长收敛与不同持续载荷下的测试。底盘发生抬升时不能将读数当成挖掘力。
- 启动命令 ./demo.sh manual drive:=dtt_hydraulic rviz:=true。自动测试 ./demo.sh drive:=dtt_hydraulic。数值可用 ros2 topic echo /grain/hydraulics 检查。

## 2026-12-19 · 自主挖掘第一阶段

- 新增 C++ excavation.hpp 与 autonomous_excavation.cpp。Gazebo Classic Ray LiDAR 在固定俯视位置发布 PointCloud2。ROS 2 Humble/C++ 节点以世界坐标生成 10 cm A 区高度网格、检查覆盖率和关节限位、选择离散切削带，按 DTT 阀流量/泵流量约束单段轨迹时长。
- launch 新增 autonomy:=true、dig_cycles 与 demo.sh auto 入口。只允许固定底盘的 dtt_hydraulic 模式。默认标准轨迹入口和手动模式不变。自主只在启动时加载额外 Ray Sensor。
- 状态流程为等待、抬至清场位、扫描、预挖、插入、收斗、提升、回转、卸料、返回和重扫。订阅 DTT DynamicJointState，只有低速度、压力临近溢流、扭矩顶限且持续满足设定时间才识别受阻。取消当前 Action、按当前姿态抬升后退、重新扫描并逐次减小目标切入深度。超过重试次数转入 stopped。
- 输出 /grain/phase、/grain/site_points、/autonomy/terrain_height、/autonomy/dig_target。Gazebo 插件继续发布 /grain/counts，并订阅 /autonomy/cycle。
- 配置位于 config/autonomy.yaml。最大重试 3 次，受阻持续阈值 0.30 s，初始目标切入深度 0.32 m。扫描覆盖率低于网格的 80% 时不选择目标，以避免机械臂遮挡造成误规划。
- 当前仍无 MoveIt 碰撞规划、铲斗装载率估计、真实雷达、移动底盘、地面拟合或 MPM 土壤。固定俯视雷达是仿真观测来源，RGB 车顶摄像头只用于查看。

### 第一阶段验证

- Humble 构建通过，36 项测试通过。新增 IK、轨迹流量重定时、高度图和可达切削带、DTT 停滞判定、SDF LiDAR 测试。
- 粗粒 72 簇两轮仿真全流程成功。第一轮检测到 DTT 受阻两次，取消并后退、重扫、减小切入深度后完成，第二轮直接完成。最终区域统计 A/B/区外为 21/10/41。最终扫描覆盖 503/504 网格。
- 默认细粒 243 簇单轮完成全部动作且无需受阻重试。
- 上述结果仅为 Gazebo ODE 和当前物料代理球验证。区外颗粒可能为在斗内、空中或撒落，B 区增加不等同于可靠称重。
- 启动 ./demo.sh auto。建议从 dig_cycles:=1 开始观察 /grain/phase、/autonomy/dig_target、/grain/hydraulics 与 /grain/counts。详见 docs/autonomous-excavation.md。

## 2026-12-19 · 自主拉斗接入 PM-ESC

- 参考用户提供的 18-1073_01_MS.pdf，Sotiropoulos 与 Asada 的 [A Model-Free Extremum-Seeking Approach to Autonomous Excavator Control Based on Output Power Maximization](https://doi.org/10.1109/LRA.2019.2893690)，重点为图 2、图 5 和式 (22)–(29)。
- excavation.hpp 中的 PowerSeeker 已接入 autonomous_excavation.cpp。程序的 scoop 对应论文 drag。按斗杆正向执行功率与实测斗齿深度估计局部梯度，采用带遗忘的 RLS、增量 PI 和正弦扰动。仅修正动臂，沿用原有斗杆和铲斗参考路径。使用位置轨迹接口，与论文实验台的速度控制存在差异。
- config/autonomy.yaml 默认 pm_esc 为 true，首次切入按可行深度上限的 90% 初始化，后续继承名义深度。约每 100 ms 更新剩余拉斗轨迹，保留受阻计时，区分主动替换和受阻取消。关闭 pm_esc 可恢复单终点拉斗。
- 43 项测试通过。粗粒和细粒场景均完成双轮任务。粗粒低压 0.45 场景完成一次受阻退避和重试，拉斗中急停验证通过。具体记录见 docs/autonomous-excavation.md。DTT 功率是代理信号，实测深度可能跟不上指令，仍需独立验证作业效率与土壤功率。


## 2026-12-20 · DTT 与双腔压力串联

- `src/dtt_hydraulics.hpp` 将关节速度映射到目标阀芯，按稳态需求推进三重限幅参考。参考用于监督，原 PD 力矩与扭矩反算压力已移除。每步先更新阀芯，再按实际开度分配供油，保留换向残余流量。斗杆没有显式再生油路，全部流量计入 388 L/min 预算。
- `src/fluid.hpp` 在 2 ms 物理步中更新四轴几何、预载、阀芯滞后、压缩性、限压、泄放及力矩。串联模式回转还考虑 DTT 摩擦。控制器切换和急停关阀保压，仿真时间回退重新预载。`src/system.cpp` 每轴只调用一次 SetForce。
- `/grain/hydraulics` 追加 spool_target、supply_target_m3_s、metered_rad_s、reference_rad。spool 现按油缸方向编码，动臂伸出为正且关节角速度为负。actuator_nm 是压力产生的液压力矩，torque_nm 已扣阻尼和适用的摩擦。
- 自主回转计时纳入限压下的可用转速。切削阶段在计划减速区间暂停停滞检测，若轨迹到期还在收敛，则重新累计持续受阻时间。保留原有压力、速度、力矩门限和轨迹容差。
- Humble 编译及 50 项测试通过。仿真记录见[控制与液压](docs/control-and-hydraulics.md)和[自主挖掘](docs/autonomous-excavation.md)。

## 2026-12-21 · 四雷达与三维碰撞检查（接入重规划前）

- 参考 MathWorks [场景提取](https://www.mathworks.com/help/robotics/ug/extract-scene-from-lidar-data.html)和[轨迹避碰](https://www.mathworks.com/help/robotics/ug/plan-collision-free-path-for-excavator-arm-in-matlab-with-lidar-data.html)。保留 Gazebo Classic 和 ODE。仅自主模式加载前、左、后、右四台回转平台雷达，替代 12 月 19 日的固定俯视扫描器。
- world.py 和 description.py 共用安装外参与碰撞盒，C++ lidar_fusion.cpp 按 /joint_states 插值，自身过滤后将 /grain/site_points 改为 world 坐标。lidar_scene.cpp 使用 OctoMap 生成 10 cm 体素，FCL 检查自碰撞、地面和观测到的障碍物。地图随同步帧重建，未知区域不作安全保证。
- autonomous_excavation.cpp 对切削姿态、轨迹发送、PM-ESC 替换和剩余轨迹做检查。风险及地图超时会停止任务，/autonomy/collision_status 给出原因。作业中允许铲斗接触 A 区低层物料，尚无物料语义识别、自动绕障和底盘移动定位。启用前请阅读[使用与测试记录](docs/autonomous-excavation.md)。
- `colcon test-result` 汇总 57 项零失败。细粒、粗粒两轮均进入 done，分别向 B 区送入 36、3 簇。启动前立柱、回转途中插入立柱、地图超时、拉斗急停均通过。RViz2 截图见 [lidar-rviz.png](docs/lidar-rviz.png)。后续需优化粗粒装载效率，区分可挖物料和低障碍物。

## 2026-12-21 · 单机任务、装斗反馈和自由空间重规划

- 保留 Gazebo Classic / ODE、ROS 2 Control、FollowJointTrajectory、PM-ESC 和双层液压。自主模式由单机 A → B 状态机分配接触作业与自由运动。轮数仍是上限，transfer_goal_m3 大于零时检查 B 区已卸载的等效颗粒体积。/autonomy/planner_status 可查看规划或结束原因。
- [DTT excavator_server.py](https://github.com/dtt-github/construction-site-simulation/blob/201ea9fb41f25ef912b9790b6fda381473eab20d/phase2/excavator_server.py) 的 _plan_face 和 bucket_profile_fill_kernel 用作方法参考。excavation.hpp 对切削面以上体积评分，按回收率估计装斗量并对低产位置降权。bucket.hpp 和 plugin.cpp 用 Gazebo 颗粒中心与斗截面测量实际等效球体积。收斗间隙包含一颗物料的直径。没有移植 MPM。
- [OMPL RRTConnect](https://ompl.kavrakilab.org/classompl_1_1geometric_1_1RRTConnect.html) 由 ros-humble-ompl 提供。free_motion.cpp 在四维关节空间中搜索，限制带载铲斗俯仰和销轴高度。未来路径受阻时先取消、等待确认和新地图，异步搜索后再次检查。无精确解、已碰撞、急停、地图失效都禁止继续。max_replans:=0 可恢复遇障停机。
- [TOPPRA](https://github.com/hungpham2511/toppra/tree/b8ffb2b637095ac836ae170d97a625ffb88f94a1/cpp/src) 的 MIT C++ 源码子集在 third_party/toppra。timing.cpp 使用 Seidel 求解器，对分段直线关节路径做速度、加速度和液压供油约束。接触运动保留原曲线，TOPPRA 时长仅作为附加下限。验证、订阅话题和限制见[自主挖掘](docs/autonomous-excavation.md)。
- 构建及 colcon 汇总 61 项通过（56 个独立用例和 5 个套件）。细粒、粗粒均有双轮通过记录，B 区分别为 36 和 6 簇。静态绕行、目标被占用时拒发、回转中插入立柱后取消并绕行、体积目标提前结束均验证过。近距离突发障碍仍可能引起跟踪误差超限或无解。粗粒斗口上方的物料可能漏计，不能仅据抬升时读数为零判定空斗。

## 2026-12-21 · 四向三维雷达显示与实测

- `./demo.sh lidar` 用后台 Gazebo Classic 和 RViz2 检查四向靶板，保持初始姿态，跳过自主任务。加 `gui:=true` 查看 Gazebo。正常自主场景用 `./demo.sh auto rviz:=true camera:=false`，不会加入测试靶板。运行 [校验脚本](src/grain_excavator_sim/tools/check_lidar.py) 可检查 10 组同步数据。见[实测截图与说明](docs/autonomous-excavation.md#四向雷达测试)。
- lidar_fusion 按订阅发布平地、非地面、分方向非地面和离地体素。分层基于已知水平地面，完整 site_points 与 occupied_voxels 仍用于规划。RViz2 用橙绿蓝粉显示前左后右的非地面回波。默认 122 × 57，可选 `lidar_profile:=dense` 为 182 × 85，密集档较慢且吃内存。
- 两档均通过四靶板检验。直接替换为 gpu_ray 时出现负高度回波并未通过右侧靶板检查，当时暂时保留了 ODE 射线雷达，次日完成 GPU 校正与切换。标准档单轮自主挖掘完成，colcon 汇总 64 项通过。

## 2026-12-22 · Intel Xe 核显四雷达

- 在本机 Gazebo Classic 11.10.2 上确认 OGRE 使用 Mesa Intel Xe Graphics (TGL GT2) 和 OpenGL 4.6。`./demo.sh lidar` 和 `./demo.sh auto` 统一使用四台 `gpu_ray`。即使 `gui:=false`，也需要可用的 OpenGL 渲染环境。
- 原视场超过 GPU 垂直上限，并在本机出现第二遍投影偏移一行。GPU 视场改为水平 ±60°、垂直 −55° 至 33°，后雷达移到配重上方。gpu_ray_alignment.cpp 在 OGRE 采样像素中心校正，依赖 Classic 11 的纹理命名。融合节点使用 65535 强度标记补充几何自过滤，按斜距千分之一校正已知零高平面量化误差。GPU 观测依赖可见网格，障碍物需要同时提供可见面和碰撞几何。
- 66 项测试通过。GPU 标准与高密度档、CPU 标准档各通过 10 组同步靶板校验。GPU 标准档开启和关闭相机各完成一轮自主作业，禁用重规划时能检测到立柱并停止。参见[实测结果、源码参考与限制](docs/autonomous-excavation.md#gpu-雷达配置与校验)和[高密度截图](docs/lidar-gpu.png)。

## 2026-12-22 · 简化为四台 GPU 雷达

- 已删除 CPU 雷达生成、后端切换和融合条件分支，保留标准与高密度两档。Gazebo Classic 的 GPU 雷达仍通过 SDF 的 `<ray>` 配置扫描参数，使用 `libgazebo_ros_ray_sensor.so` 发布点云。ODE 物理仿真保持原样。
- 两档测试和正常自主场景的世界文件及 URDF 与精简前的 GPU 配置逐字节一致。66 项测试全部通过，两档各通过 10 组同步四靶板校验，标准档单轮自主挖掘完成且无重试。

## 2026-12-23 · 连续粮食船舱实验

- [ship_bulk.yaml](src/grain_excavator_sim/config/ship_bulk.yaml) 和 `./demo.sh bulk` 启用新场景。原有 `ship_hold.yaml` 保留 390 个等效刚体球和三层静态货堆。新场景从统一网格计算货堆，两座粮堆均可变形，固定底盘及 A 区规划范围只覆盖前方作业堆。
- [C++ 物料模块](src/grain_excavator_sim/src/bulk/) 独立实现二维局部惯性料床、μ(I) 摩擦、斗内三维填充通量、卸料抛落和载荷耦合。理论参考 [Jop 等](https://arxiv.org/abs/cond-mat/0612110)，亦借鉴 DTT 质量管理思路。未引入外部 CFD、DEM 或 MPM 库。切削阻力为近似分条积分，未实现全三维应力求解。干粮参数待实测标定。
- 排查过卸料流导致的误停。落地料面回波为 1000，斗内和下落粮流为 1001。四雷达原始点保留，融合后建图跳过 1001。标记仅用于仿真，实机物料识别仍待开发。连续模式将卸料高度调为 1.90 m。原球体场景仍使用 1.32 m。
- [模型说明、复验命令和验证曲线](docs/bulk-flow.md) 收录了数值和 Gazebo 测试，新增 [check_bulk.py](src/grain_excavator_sim/tools/check_bulk.py) 可旁路检查整轮仿真。后续需要处理高料堆、移动清舱、真实流变与切削标定。
- 最终构建后 `colcon test-result` 汇总 79 项通过（含套件条目）。`./demo.sh bulk gui:=false dig_cycles:=8` 达到 8/8 正常结束。B 区净增加约 0.66659 m³，约 499.94 kg。[实测记录](docs/bulk-passes.csv) 中的抬升总量高于 B 区净增量，需进一步优化卸料位置与粮流落点。

## 2026-12-24 · 连续粮食安息角

- 按用户指定的 25° 设置 `continuum.angle_of_repose_deg`，等效静摩擦系数约 0.46631。料床阻尼 8 s⁻¹ 来自数值接料试验，高速摩擦上限 0.78 和惯性数尺度 0.30 沿用原值。堆底半径与限高不变，初始总质量约 19.067 吨。
- [接料试验和 Gazebo 验证](docs/bulk-flow.md) 记录了四组稳定坡角 25.04°～25.11°。81 项测试结果全部通过，船舱自主挖卸 2/2，零重试。流速和切削力仍待实粮标定。
- 随后对连续粮食场景启用 `progressive_scoop`。铲斗从 −62° 斜切至 −40°，收杆时卷到 −9°，最后收至 47° 并提料。[首轮反馈图](docs/bulk-scoop.png) 来自 Gazebo 关节状态。82 项测试通过，两轮无重试，B 区净增约 0.3207 m³。

## 2026-12-25 · 连续粮食模型改造和受控验证

- 按[调研第 5.2 节](docs/bulk-model-research.md)推进 P0、P1，保留 Gazebo Classic 和 ODE。料床采用同一时刻的双向面速度、低速坡降投影和流动时的矢量摩擦混合，速度与通量同步限幅。斗腔按截面生成并同步交换体积，淹没的斗口不产生空中粮流。斗齿四格加权计算接触和取料。
- [验证记录](docs/bulk-validation.md)包含 `bulk_benchmark`、`bulk_bucket` 和参考数据比较命令。72 组倒料坡角 24.87°～25.24°，圆盘偏心个例停料后需 50.5 s 才稳定。规定轨迹稳态拉斗段的相邻水平力最大跳变从约 247 N 降至 13 N。增设接触力、销轴力矩、离斗流率、落地动能四路 ROS 话题。
- `colcon test-result` 汇总 91 项通过（含套件条目）。[Gazebo 八轮](docs/bulk-gazebo-20261225.csv)零重试，B 区净增量合计约 0.5935 m³，抬升总体积约 0.7561 m³，需跟踪目标区外的粮食去向。
- P2 已有同轨迹 CSV 比较接口，尚缺匹配粮种、斗型和轨迹的实测或已标定 MPM/DEM 数据。仍需验证动量与能量、静态埋置反力、蠕变、壁面摩擦、卸料流率和载荷，未引入完整二维应力闭合或非局部模型。

## 2026-12-25 · 深挖至满斗或液压限压

- 连续粮食场景默认 `deep_scoop`。沿已选切削带渐进加深，斗内满容量或动臂、斗杆、铲斗任一同向供油腔持续到达 DTT 泄压值时取消切削，从确认后的实测姿态收斗。保留 `max_depth`、地面、障碍和行程边界作为第三种正常停止条件。
- 满斗容量取 Cavity 体素的离散几何容量，默认系数 1.0。原 `bucket_capacity_m3=0.22` 仅保留给旧装载估算器。新增 `scoop_full_fraction`、`scoop_relief_fraction`、`scoop_stop_seconds`。`deep_scoop:=false` 恢复 PM-ESC。
- 高料堆验证 `tall_pile:=true max_depth:=0.63` 达到几何容量约 0.5844 m³，约 438 kg，顺利收斗、抬升和卸料。加重料堆、DTT relief fraction=0.35 的压力用例在动臂供油腔约 12.005 MPa 触发，并成功收斗。极端高阻配置曾碰撞停止，或因关节未减速而安全超时，不计入成功。
- 已覆盖容量、输入阀芯方向、泄压去抖、渐进加深和从实测停点收斗的 C++ 测试。95 项全套测试通过。详见[自主挖掘文档](docs/autonomous-excavation.md#连续粮食的深挖停止策略)。
