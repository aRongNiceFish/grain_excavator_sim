# ZX200 仿真控制与液压系统

2026-12-20 · Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11。仅供本项目仿真。

## 运行和检查

在工作区运行 `./demo.sh manual drive:=hydraulic rviz:=true` 可驾驶并查看车顶相机。自动演示运行 `./demo.sh drive:=hydraulic`。省略 drive 参数使用标准速度驱动。旧模式可用 `drive:=legacy`。手动底盘可行走，自动底盘固定，切换需要重启场景。键位见 [README](../README.md)。

另开终端查看控制接口。控制器激活后，四个 velocity 接口都应显示 claimed。暂停启动时请先在 Gazebo 点击播放，控制器需要物理步进才能完成激活。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo --once /joint_states
ros2 run tf2_ros tf2_echo world cab_camera_optical_frame
```

## 第一阶段 · ROS 2 Control

本机已联调 ros2_control 2.54.4、ros2_controllers 2.54.1 和 gazebo_ros2_control 0.4.10。沿用 [PWRI 控制描述](https://github.com/pwri-opera/zx200_ros2/blob/9dde6787e02ca58870f71b9bfd06c3bddb33f2b1/zx200_moveit_config/config/zx200.ros2_control.xacro) 和[速度控制配置](https://github.com/pwri-opera/zx200_ros2/blob/9dde6787e02ca58870f71b9bfd06c3bddb33f2b1/zx200_moveit_config/config/ros2_velocity_controllers.yaml) 的接口组织方式。PWRI 的设备驱动没有加载。Gazebo Classic 已停止维护，版本限制见 [Humble 桥接插件说明](https://control.ros.org/humble/doc/gazebo_ros2_control/doc/index.html)。

- [场景生成器](../src/grain_excavator_sim/scripts/world.py) 与 [URDF 生成器](../src/grain_excavator_sim/scripts/description.py) 共用 SDF 装配姿态。首路点是相对角度零位。四轴依次为 swing_joint、boom_joint、arm_joint、bucket_joint。斗齿参考系 bucket_tip_link 固定在斗体上。
- [控制配置](../src/grain_excavator_sim/config/controllers.yaml) 通过 gazebo_ros2_control 载入一个 controller_manager，更新率 100 Hz。JointStateBroadcaster 发布位置和速度，读取时按 name 匹配，effort 未提供测量值。Gazebo 发布 world 到 base_link，robot_state_publisher 发布其余 TF。
- 手动输入 /grain/levers 由插件转换为 /manual_controller/commands，交给 [JointGroupVelocityController](https://control.ros.org/humble/doc/ros2_controllers/velocity_controllers/doc/userdoc.html)。执行端要求有效同向摇杆输入，摇杆或转发心跳超时 250 ms 会撤销速度需求。履带由 SimpleTrackedVehiclePlugin 控制。
- 自动模式由[轨迹客户端](../src/grain_excavator_sim/scripts/trajectory.py) 在控制器激活后向 /upper_arm_controller/follow_joint_trajectory 发送路点。[JointTrajectoryController](https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html) 插值并反馈，/grain/phase 跟踪动作阶段。每次启动只激活一种运动控制器。
- [仿真硬件](../src/grain_excavator_sim/src/system.cpp) 继承 GazeboSystemInterface，保留原 ODE 电机的力矩限制，避免[直接设置速度](https://github.com/ros-controls/gazebo_ros2_control/blob/0.4.10/gazebo_ros2_control/src/gazebo_system.cpp#L857-L866)。液压模式只调用 SetForce。两种模式均由这一层独占关节写入。
- 运行中向 /grain/estop 发布 std_msgs/Bool 的 true 可锁存急停。手动模式空格也可急停，Enter 发送中立解锁帧，随后需重新按动作键。自动模式取消 Action 并保持锁定，重启场景恢复。液压关阀后仍有惯性与弹性响应。新增 `dtt_hydraulic` 执行同一个四轴 ROS 2 Control velocity 接口，沿用速度控制器、手动摇杆、自动轨迹和急停入口。

## 第二阶段 · 四轴液压动力学

[固定版本的上游源码](https://github.com/dtt-github/construction-site-simulation/blob/201ea9fb41f25ef912b9790b6fda381473eab20d/phase2/hydraulics.py) 随包提供，见[版权说明](../src/grain_excavator_sim/scripts/third_party/NOTICE)。[构建脚本](../src/grain_excavator_sim/scripts/hydraulic_parameters.py) 直接读取双大臂缸、斗杆缸、铲斗缸面积、方向流量、马达排量和限压参数。构建和运行均可离线进行。

[轨迹计时](../src/grain_excavator_sim/scripts/flow_plan.py) 使用上游 Linkage 和项目缩放后的销轴位置，对每段三次曲线取 41 个样点，按各阀及总泵的流量上限预留 15% 余量。默认 scoop 延至 3.24 秒，raise 延至 3.58 秒。其余时长不变。原先复合抬臂时出现过跟踪超差，现保留相同轨迹容差并使用[液压增益](../src/grain_excavator_sim/config/hydraulic_gains.yaml)。

### 与 DTT 上游液压模型的区别

上游 [hydraulics.py](https://github.com/dtt-github/construction-site-simulation/blob/201ea9fb41f25ef912b9790b6fda381473eab20d/phase2/hydraulics.py) 是参数与运动学/执行器计算模块，不含逐步积分的油腔压力状态。其 `speeds()` 将阀芯开度换成油缸速度，并按双泵流量上限等比例缩减复合动作；`torque_limits()` 按限压、活塞面积和当前力臂给出正反向力矩边界；`pressures()` 则从实际力矩反算受载腔压力。DTT 的 [excavator_server.py](https://github.com/dtt-github/construction-site-simulation/blob/201ea9fb41f25ef912b9790b6fda381473eab20d/phase2/excavator_server.py) 用受限的 PD 关节力矩跟踪流量决定的速度参考，达到压力对应力矩上限时会减速或停转，并将刚体关节与 MPM 土壤双向耦合。它可选使用 PWRI 阶跃测试中的命令延迟和阀响应参数。

### 双层串联驱动

运行 `./demo.sh manual drive:=dtt_hydraulic` 或 `./demo.sh auto`。四轴仍由 ROS 2 Control 提供速度命令，Gazebo ODE 提供实际位置和速度。独立的 `drive:=hydraulic` 使用原来的速度映射，与串联模式共用压力求解器。两种模式都按 2 ms 物理步长推进。来源见 [NOTICE](../src/grain_excavator_sim/scripts/third_party/NOTICE)。

1. [DttHydraulics::step](../src/grain_excavator_sim/src/dtt_hydraulics.hpp) 读取当前绝对关节角、角速度和速度命令。根据销轴距离导数 `J = dL/dq` 的符号判断伸缩方向。用对应方向阀流量除以有效面积和平滑后的力臂绝对值得到最大角速度。命令除以该上限并限幅到 ±1，再通过 J 的符号转换到油缸坐标。回转按马达排量计算。已经触及机械限位时抑制继续向外的开阀目标。
2. 上层按目标开度估算稳态流量和速度参考。[Hydraulics::update_valves](../src/grain_excavator_sim/src/fluid.hpp) 以 45 ms 时间常数逼近目标。上层再按**实际阀芯**分配本步流量，所有支路同比缩减到双泵合计 388 L/min 以内。换向时旧方向的残余开度仍然耗油。目标流量只供参考，实际计量只应用一次分配比例。斗杆伸出阀额定 495 L/min，由于尚未建立杆腔回油再生通路，全部计量流量都计入泵预算。
3. `Hydraulics::apply_flow` 用伸出时的 `Q/A_head` 或缩回时的 `-Q/A_rod` 得到带符号的计量速度。令 `e = metered - J·qd`，每步分别累加 `Δpa = bulk·dt·A_head·e/Va` 和 `Δpb = -bulk·dt·A_rod·e/Vb`。容积随缸长变化，回转使用固定容积。表压下限为零，供油腔及回转限压为 34.3 MPa 乘以 `dtt_relief`，其他缸口保护为 39.2 MPa。开阀时对两腔泄放等量的对向作用力，保留净推力。
4. 执行器力矩为 `(pa·A_head − pb·A_rod)·J`，这里用真实的有符号力臂。扣除黏性阻尼，串联模式还扣除回转摩擦。[system.cpp](../src/grain_excavator_sim/src/system.cpp) 每步每轴只调用一次 `SetForce`，ODE 的接触和负载通过下一步实际速度影响压力。
5. 初始化或进入急停时，参考位置重置到 `q + gravity_hold/kp`。每步按目标分流后的参考速度推进，先限制到关节范围，再限制到当前压力允许的力矩折算出的位置区间，最后重限关节范围。这个有界位置用于监督和记录，不叠加 PD 力矩，也不反馈修正阀芯。轨迹跟踪仍由外层 ROS 控制器负责。

装配时按重力矩预加载腔压。急停立即关闭阀芯并切断供油，保留腔压及惯性响应。控制器切换也保留腔压。仿真时间回退会清空压力状态并重新预载。普通松杆仍有阀芯滞后。

### 读取液压数据

```bash
ros2 topic echo /grain/hydraulics --once
```

消息为 control_msgs/msg/DynamicJointState，约每 20 ms 仿真时间发布。按 joint_names 和 interface_names 读取。

| 字段 | 含义 |
| --- | --- |
| pressure_a_pa、pressure_b_pa | 无杆腔、有杆腔或马达两侧表压，Pa |
| supply_m3_s、total_pump_m3_s | 支路分配流量、全系统分配总量，m³/s。总量在各行重复，乘 60000 得 L/min |
| spool | 实际归一化阀芯开度。串联模式从旧版关节方向改为缸方向，正值表示伸出，动臂 J 为负。回转沿关节正方向 |
| pin_span_m、piston_m_s | 两销轴距离和活塞速度，伸出为正 |
| angle_rad、speed_rad_s | 回转角和角速度 |
| torque_nm | 液压力矩扣除阻尼和适用的回转摩擦后施加到关节的力矩，N·m |
| reference_rad_s、actual_rad_s | DTT 模式下流量决定的速度参考及 Gazebo 实际关节速度 |
| actuator_nm、min_torque_nm、max_torque_nm | DTT 模式下双腔压力产生的液压力矩及由当前限压换算的理论范围，均未扣阻尼和摩擦 |
| spool_target、supply_target_m3_s | DTT 目标开度及对应的稳态分流量，方向约定与 spool 一致，流量取非负数 |
| metered_rad_s | DTT 实际计量流量以真实力臂折算的理想关节速度，力臂接近零时记零 |
| reference_rad | DTT 三次限幅后的参考位置，采用含初始装配偏置的绝对角度 |

### 建模边界

本机缺少 OpenModelica，未接入 [OpenHydraulics 挖掘机回路](https://github.com/modelica-3rdparty/OpenHydraulics/blob/v2.0.0/OpenHydraulics/Examples/Excavator/SubSystems/HydraulicsSubSyst.mo)。当前 C++ 模型采用理想压力补偿计量、匹配回油、补油及限压近似，省略发动机功率限制、负载敏感泵调节、斗杆再生和履带油路。600 MPa 有效模量、45 ms 阀芯时间常数、余隙容积及阻尼均为仿真假设。臂长、质量和销轴位置对应本项目模型，显示插件仍可能缩放油缸网格。更改几何时需同步检查 world.py、flow_plan.py、fluid.hpp 和 hydraulics.cpp。没有独立实机压力曲线或带载标定数据，不能用于实机控制或预测安全载荷。

## 本机验证

以默认细粒场景、243 个颗粒簇、两轮作业、关闭相机和 GUI 运行。每行给出各次运行结束时的计数。接触顺序会改变结果，参考轨迹时长也有差异，这些记录只用于验证功能。

| 模式 | 仿真轨迹时长 | A 区 | B 区 | 区外 |
| --- | --- | --- | --- | --- |
| legacy | 52.2 s | 180 | 55 | 8 |
| standard | 52.2 s | 180 / 181 | 56 / 50 | 7 / 12 |
| hydraulic | 56.64 s | 176 / 174 | 64 / 61 | 3 / 8 |

两种 ROS 2 Control 模式均返回 SUCCEEDED。最后一次运行中，按 /upper_arm_controller/controller_state 采样的四轴最大绝对位置误差分别为标准模式 0.0002、0.0229、0.0602、0.0042 rad，液压模式 0.0143、0.0250、0.0165、0.0463 rad。采样值不代表每个物理步的峰值。

手动联调覆盖直行、转向、四轴联动、锁存急停、中立解锁、停发摇杆、相机图像和光学 TF。自动急停返回 CANCELED。运行 `colcon test --packages-select grain_excavator_sim` 和 `colcon test-result --verbose` 可检查描述、轨迹、键盘和液压单元测试。[步长测试](../src/grain_excavator_sim/test/test_fluid.cpp) 仅覆盖独立回转惯量，2 ms 和 1 ms 的终角相差约 0.000004 rad。整机接触工况的步长收敛仍需单独验证。`./demo.sh check` 仅回归旧版 ODE 算法。

### 串联模式验证（2026-12-20）

- [液压回归](../src/grain_excavator_sim/test/test_dtt.cpp) 检查动臂负力臂、阶跃开阀、泵流量守恒、换向、堵转限压、保压及复位、力矩分解和独立回转惯量的 2 ms / 1 ms 步长对比。
- 细粒 243 簇固定轨迹两轮返回 SUCCEEDED。四轴采样最大绝对位置误差依次为 0.0228、0.0253、0.0171、0.0572 rad。独立 hydraulic 模式粗粒单轮也返回 SUCCEEDED。
- 粗粒手动模式设 `dtt_relief:=0.4`，动臂下放速度指令 0.176 rad/s。接触前实测约 0.18 rad/s，持续接触后有杆腔达到 13.72 MPa，角速度降至接近零，换向后恢复运动。该测试中底盘有抬升，结果只用于检查仿真响应。
- 自主模式和低压重试见[自主挖掘记录](autonomous-excavation.md)。
