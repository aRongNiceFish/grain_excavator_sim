# ZX200 挖掘机仿真 · 键盘驾驶与自动倒粮

[整机预览](docs/zx200.jpg) · [铲斗近景](docs/bucket.jpg) · [卸料预览](docs/dump.jpg) · [修改默认参数](src/grain_excavator_sim/config/demo.yaml)

手动模式支持行走、转向、回转和挖掘。自动模式下，固定底盘的反铲挖掘机从绿色 A 区挖取颗粒，回转 90°，在蓝色 B 区卸料，返回初始姿态。默认运行两轮，约 52.2 秒仿真时间。两轮之间保留颗粒的实际位置。铲斗靠分段弧形斗壁、两侧挡板、五个斗齿和重力搬运颗粒。

![Gazebo 仿真相机拍摄的 ZX200 挖取阶段](docs/zx200.jpg)

## 启动

环境为 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11、gazebo_ros、gazebo_dev、libgazebo-dev、libsdformat9-dev、colcon、PyYAML、rclpy 和 python3-pyqt5。当前工作区所在机器已经安装。网格随项目安装，运行时无需下载素材。

新增依赖包括 ros2_control、ros2_controllers、gazebo_ros2_control、xacro、robot_state_publisher、python3-numpy、urdf、Eigen3、libfcl-dev、liboctomap-dev 和 ros-humble-ompl。TOPPRA 的 C++ 核心随项目构建。新工作区可先运行 `rosdep install --from-paths src --ignore-src -r -y`。

### 控制与液压模式

| 用途 | 从工作区根目录启动 |
| --- | --- |
| 标准控制器自动作业，默认两轮 | `./demo.sh` |
| 液压驱动，键盘驾驶并查看车顶相机 | `./demo.sh manual drive:=hydraulic rviz:=true` |
| 液压驱动，自动作业 | `./demo.sh drive:=hydraulic` |
| DTT 与双腔液压串联，键盘驾驶 | `./demo.sh manual drive:=dtt_hydraulic rviz:=true` |
| DTT 与双腔液压串联，固定轨迹作业 | `./demo.sh drive:=dtt_hydraulic` |
| 旧版 Gazebo 插件对照 | `./demo.sh drive:=legacy` |

默认 `drive:=standard` 使用 ROS 2 Control 和有力矩上限的速度电机。`hydraulic` 沿用这套控制器，由双腔压力和回转马达驱动四轴。`dtt_hydraulic` 保留相同的 ROS 2 Control 速度接口，上层按 DTT 参数将速度映射到阀开度并分配泵流量，下层计算阀芯滞后、双腔压力和驱动力矩。固定轨迹按可用流量延长部分动作，默认两轮约 56.64 秒仿真时间。履带继续使用 Gazebo 接触驱动。更换驱动或切换手动与自动时请重启场景。

DTT 模式可用 `dtt_relief` 在 (0, 1] 范围内调整主溢流和回转限压比例，默认 1。例子 `./demo.sh manual drive:=dtt_hydraulic dtt_relief:=0.4`。这会把油缸主溢流压力设为 13.72 MPa，便于观察受阻时的降速和停转。中立口保护保持原设定。话题 `/grain/hydraulics` 保留已有压力、流量和力矩字段，可通过 `spool_target` 和 `spool` 对比阀芯指令与响应。DTT 模式的阀芯正号现表示油缸伸出，动臂伸缸时关节角减小。达到压力限值且外载更大时，机构会停转或在接触下让步。

### 船舱连续粮食仿真

运行 `./demo.sh bulk rviz:=true` 同时查看 Gazebo 和四路雷达。只开仿真服务端时可运行 `./demo.sh bulk gui:=false dig_cycles:=2`。两种方式都需要 OpenGL。该实验场景采用二维料床、斗内三维填充网格和等效切削反力，原有球形颗粒场景仍可独立运行。

[配置文件](src/grain_excavator_sim/config/ship_bulk.yaml) · [模型、验证方法与适用范围](docs/bulk-flow.md) · [实时检查脚本](src/grain_excavator_sim/tools/check_bulk.py)

### 四雷达自主挖掘

四台雷达统一使用 Gazebo Classic 的 `gpu_ray`，已在本机 Intel Xe 核显上验证。仿真仍由 ODE 计算。运行 `./demo.sh lidar lidar_profile:=dense` 可查看[高密度 GPU 点云实测截图](docs/lidar-gpu.png)对应的场景。即使关闭 Gazebo 窗口，GPU 雷达也需要可用的 OpenGL 图形环境。

想先确认四台雷达的三维效果，可运行 `./demo.sh lidar`。挖掘机保持初始姿态，Gazebo 在前、左、后、右放置 2、3、4、5 m 高的靶板。RViz2 默认用橙、绿、蓝、粉显示四路离地回波，同时显示淡色地面和半透明 10 cm 占据体素。[实测截图与校验方法](docs/autonomous-excavation.md#四向雷达测试)

要观察自主挖掘，运行 `./demo.sh auto rviz:=true camera:=false`。这时场地中没有测试靶板。测试模式默认只显示 RViz2，添加 `gui:=true` 可同时打开 Gazebo 窗口。两种模式都可用 `lidar_profile:=dense` 增加采样密度。

底盘保持固定。启动默认场景可运行 `./demo.sh auto`，它使用 DTT 执行层自动感知料堆、选取可达切削带，遇到限矩时取消当前动作、抬斗后退、重新扫描并降低切削深度，再继续挖掘和卸料。拉斗阶段默认启用 PM-ESC，根据斗杆正向输出功率和实测斗齿深度在线修正动臂轨迹。默认轮数沿用 `demo.yaml` 的 cycles。快速验证可加 `dig_cycles:=1 gui:=false camera:=false`。

船舱散货场景可运行 `./demo.sh auto config:=src/grain_excavator_sim/config/ship_hold.yaml`。该场景包含 24 × 24 m 正方形船舱、向内倾斜的舱壁、加强筋、三层静态散货模块，以及工作区域内约 390 个可参与 ODE 接触的细颗粒。用静态模块近似大部分货堆，可避免全舱布置数千个动态碰撞体。船舱配置独立存在，不会改变默认料场，并降低了雷达采样密度和量程以保持地图更新。船舱配置把规划网格最低扫描覆盖率设为 30%，每条候选切削带仍要求实际表面观测且轨迹继续经过碰撞检查。首次启动需要 Gazebo GPU 雷达所需的可用 OpenGL 环境。可以加 `gui:=true rviz:=true` 同时查看 Gazebo 船舱和融合点云。

可通过 `./demo.sh auto dig_cycles:=5 transfer_goal_m3:=0.03` 设定 B 区目标体积，达到目标或轮数上限后结束。只希望检测后停车，可用 `./demo.sh auto max_replans:=0`。详见[绕障场景复现](docs/autonomous-excavation.md#复现碰撞检测)。

可在另一个终端观察运行状态和选定目标。

```bash
ros2 topic echo /grain/phase
ros2 topic echo /autonomy/dig_target
ros2 topic echo /autonomy/planner_status --qos-durability transient_local
ros2 topic echo /autonomy/bucket_load_m3
ros2 topic echo /autonomy/delivered_m3
ros2 topic hz /grain/site_points
ros2 topic echo /autonomy/collision_status --qos-durability transient_local
ros2 topic echo /grain/hydraulics
```

完整状态、配置和当前限制见[自主挖掘说明](docs/autonomous-excavation.md)。四台雷达随上车回转。融合节点剔除机体并建立局部三维 OctoMap。自主节点按可挖体积和装斗反馈选择切削带，自由空间遇障时尝试 OMPL RRTConnect 重规划。TOPPRA 对各段绕行轨迹进行液压约束下的时间参数化。接触段保留功率反馈和受阻退避。驾驶室相机可独立启用。

两种液压驱动都根据计量流量与实际活塞速度的差异积分腔压。当前采用简化的油液压缩性与匹配回油模型，尚未实现斗杆再生、完整泵阀回路或颗粒土壤 MPM，也未经实机压力及力传感器标定。默认仍为 `standard`。

另开终端查看接口。最后一行仅适用于液压模式。详见[控制架构、压力单位和测试记录](docs/control-and-hydraulics.md)。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /grain/hydraulics --once
```

标准和液压模式运行中可用 `ros2 topic pub --once /grain/estop std_msgs/msg/Bool "{data: true}"` 锁定仿真控制。手动模式在面板按 Enter 解锁后重新按动作键。自动模式会取消轨迹，需重启场景。急停会切断运动指令，惯性、接触和压力仍会影响运动。

### 驾驶室顶摄像头与 RViz2

摄像头默认启用，固定在驾驶室前沿两盏工作灯之间，随底盘行走和上车回转。相机外壳约 7 × 5.8 × 5 cm。镜头向下 22°，向铲斗一侧偏转 12°，水平视场 94°。在工作区根目录选择一种启动方式。

| 用途 | 命令 |
| --- | --- |
| 手动驾驶，同时看 Gazebo 和 RViz2 | `./demo.sh manual rviz:=true` |
| 手动驾驶，只开驾驶面板和 RViz2 | `./demo.sh manual gui:=false keyboard:=true rviz:=true` |
| 自动运行并观察车顶视角 | `./demo.sh rviz:=true` |
| 关闭相机和光学坐标系，减少渲染开销 | `./demo.sh manual camera:=false` |

![从驾驶室顶观察铲斗和绿色料区](docs/cab_camera.png)

[查看回转后的卸料视角](docs/cab_dump.png) · [RViz2 配置](src/grain_excavator_sim/config/cab_camera.rviz)

已有仿真在运行时，可另开终端单独启动 RViz2。若仿真在安装相机前启动，需要先重新启动仿真，以加载新场景。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d "$(ros2 pkg prefix --share grain_excavator_sim)/config/cab_camera.rviz" --ros-args -p use_sim_time:=true
```

手动配置时，在 RViz2 中选择 **Add → Image**，将 **Topic** 设为 `/grain/cab_camera/image_raw`，**Reliability Policy** 选择 **Best Effort**。固定坐标系可用 `world`。图像在右侧 Cab Camera 面板，左侧坐标轴显示相机位置和方向。调整视图后请点击驾驶面板恢复键盘操作。

| 接口 | 用途 |
| --- | --- |
| `/grain/cab_camera_driver` | Gazebo 相机插件提供的 ROS 2 节点 |
| `/grain/cab_camera/image_raw` | `sensor_msgs/msg/Image`，800 × 480，RGB8 |
| `/grain/cab_camera/camera_info` | `sensor_msgs/msg/CameraInfo`，相机内参 |
| `/tf` | `world` 到 `cab_camera_optical_frame` 的实时变换，光轴为 +Z |

相机使用 `gazebo_plugins` 中的 `libgazebo_ros_camera.so`，预设视图需要 `rviz2` 和 `rviz_default_plugins`。目标更新频率为 15 Hz，实际帧率取决于仿真速度与渲染负载。可用 `ros2 topic hz /grain/cab_camera/image_raw` 检查。暂停时图像不会更新。关闭 Gazebo 客户端后，服务端仍需可用的图形渲染环境。相机位姿及参数在 [world.py](src/grain_excavator_sim/scripts/world.py) 的 `cab_camera()` 中。

### 手动驾驶

在工作区根目录运行以下命令。

```bash
./demo.sh manual
```

等 Gazebo 加载好，点击 **ZX200 · 仿真驾驶** 小窗口。显示绿色“控制中”后按住动作键，允许同时操作多个关节。调整 Gazebo 视角后请重新点击小窗口。若使用 `paused:=true`，先在 Gazebo 中点击播放。关闭驾驶窗口或按终端 Ctrl+C 退出。

![驾驶面板显示收臂和收斗组合操作](docs/keyboard.png)

| 功能 | 按键 |
| --- | --- |
| 前进、后退、左转、右转 | ↑、↓、←、→ |
| 左履带向前、向后 | Q、Z |
| 右履带向前、向后 | E、C |
| 上车左转、右转 | A、D |
| 小臂伸出、收回 | W、S |
| 大臂下降、提升 | I、K |
| 铲斗收斗、卸料 | J、L |
| 微调、标准、快速 | 1、2、3，分别为 22%、55%、100% 速度，默认 2 挡 |
| 急停、解锁 | 空格、Enter |

箭头按底盘朝向行驶。左右箭头单独按下可原地转向，同时按前进和转向可走弧线。按住任意独立履带键时，方向键暂时无效。上车回转方向独立于履带。快速回转时底盘可能受反作用力偏转，请同时观察底盘航向和相对回转角。

第一次练习可先保持底盘不动。用 1 挡按 I 下放，配合 L 调整斗齿贴近绿色区料堆。按 S 收小臂，配合 K 微抬大臂，接着按 J 收斗。抬高铲斗越过挡边，按 A 左转至蓝色区上方，最后按 L 卸料。持键时注意观察，避免铲斗持续顶地造成车身翘起。

松键或切出窗口会清空对应指令，重新聚焦后需重新按键。键盘发布中断超过 250 ms，插件会把指令归零。惯性、碰撞和地面打滑仍会影响停车距离。履带采用 Gazebo 的 [SimpleTrackedVehiclePlugin](https://github.com/gazebosim/gazebo-classic/blob/gazebo11/plugins/SimpleTrackedVehiclePlugin.cc) 接触驱动，履带板网格不逐片滚动。仅供仿真，未接入实机控制接口。

### 单独运行 ROS 2 键盘节点

`./demo.sh manual` 已自动启动键盘节点。如需分开运行，先启动 `./demo.sh manual keyboard:=false`，另开终端在工作区执行以下命令。无图形界面时 `gui:=false` 默认同时关闭驾驶窗口。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run grain_excavator_sim excavator_keyboard
```

[键盘节点](src/grain_excavator_sim/scripts/excavator_keyboard.py) 约以 30 Hz 发布 `/grain/levers`（`sensor_msgs/msg/Joy`）。六轴依次为左履带、右履带、回转、大臂、小臂和铲斗，范围为 [-1, 1]，正向依次是前进、前进、左转、下降、收臂和收斗。第一个按钮非零时指令归零，执行端锁存急停。解锁需要六轴回零且按钮数组为 `[0, 1]`。请只运行一个指令源。手动模式发布 `/grain/base_pose`（`geometry_msgs/msg/PoseStamped`），`/grain/phase` 为 `manual`，`/grain/counts` 轮次为 0。自动模式不订阅驾驶指令。

### 自动演示

在工作区根目录运行以下命令。启动脚本会先增量编译并加载工作区。

```bash
./demo.sh paused:=true
```

Gazebo 窗口就绪后点击左下角播放。直接运行 `./demo.sh` 会自动开始，`./demo.sh gui:=false` 只启动服务端。终端显示每个动作开始时两区的计数。到达 `done` 后保持初始姿态，按 Ctrl+C 退出。再次运行可恢复初始场景。

只修改 YAML 后可跳过编译，直接启动。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch grain_excavator_sim demo.launch.py
```

## 模型和物料

挖掘机采用 [Construction Site Simulation 的 ZX200 HD](https://github.com/dtt-github/construction-site-simulation/blob/201ea9fb41f25ef912b9790b6fda381473eab20d/assets/machinery/zx200_hd.glb)，按本项目的臂长和铲斗宽度重新缩放。模型以 PWRI OPERA 的 ZX200 为尺寸参考，许可和转换记录见 [NOTICE](src/grain_excavator_sim/meshes/NOTICE)。模型使用分色 STL，未保留原 GLB 纹理。需要重新转换时，下载上述固定版本，在有 NumPy、SciPy 的环境中运行 `python3 src/grain_excavator_sim/tools/convert_zx200.py /path/to/zx200_hd.glb`。

自动模式下履带固定。回转、大臂、小臂和铲斗由四个原有关节驱动。油缸和连杆按销轴位置更新外观。液压模式另按销轴几何计算力矩。机身和臂架用简化碰撞体，铲斗用多段带角度的薄板和独立斗齿。自定义轨迹超出油缸行程时，显示插件会缩放网格以保持两端连接。

在 [demo.yaml](src/grain_excavator_sim/config/demo.yaml) 修改 `grain_mode`。下表使用默认的 `layers: 2`，两种模式的仿真总质量均为 72 kg。细粒模式的计算量较高。原有配置省略该字段时使用 `coarse`。

| 模式 | 等效球直径 | 排布 | 独立碰撞体 |
| --- | --- | --- | --- |
| `fine`（默认） | 14 cm | 9 × 9 × 3，逐层错开 | 243 |
| `coarse` | 21 cm | 6 × 6 × 2 | 72 |

每个碰撞体显示为一簇 38 颗粮粒。话题、日志和 CSV 均以簇为单位。跨模式比较请用 B 区簇数除以总簇数。旧版 [ODE 回放](grain_transfer.mp4) 保留作对照，画面使用原始方块模型。

## 如何优化第一铲

1. 运行 `./demo.sh check`，记录第一轮 `return` 时的 B 区颗粒数和 `other`。细粒模式的一次离线测试中，第一轮 B 为 22，两轮结束后 A 为 200、B 为 41、两区外 2 个。接触求解顺序变化会影响计数。
2. 复制配置文件，只改 `scoop` 行的销轴半径，例如从 4.10 改为 4.00 米。半径减小会让铲斗往车身方向多收一点。对比两区外颗粒数、B 区累计数和关节最大跟踪误差。用较少的撒料换取稳定的搬运量。
3. 把选中的配置放回 Gazebo，观察入料时是否刮地、回转时是否撒料和复位时是否碰到挡边。

```bash
cp src/grain_excavator_sim/config/demo.yaml trial.yaml
# 编辑 trial.yaml 后依次运行
./demo.sh check trial.yaml
./demo.sh config:="$PWD/trial.yaml" paused:=true
```

每个路点顺序为 `[阶段名, 时长, 销轴水平半径, 销轴高度, 铲斗对地俯仰角, A或B]`。单位分别为秒、米、米、度。收斗为正角。首尾姿态须一致。回转角 `dump_yaw_deg` 同时改变 B 区位置，`time_scale` 越大越慢。轨迹按仿真时间切换阶段，关节以角度误差和前馈速度跟踪。参数只做基本检查，极端轨迹可能穿模或发生碰撞。

## 观察数据与离线测试

另开终端，在工作区下运行以下命令。可将最后一行换成 `ros2 topic echo /grain/phase` 或 `ros2 topic echo /joint_states`。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /grain/counts --once
```

`/grain/counts` 依次给出当前轮次、A 区、B 区和其他位置的颗粒数。统计使用仿真真值，颗粒中心须在区域内且离地高度小于 0.75 米。其他位置包括铲斗中、空中以及撒落的颗粒。应在回程或结束后比较。关节角相对于模型装配姿态，单位为弧度。

`./demo.sh check` 读取相同的 SDF 场景，直接调用 Gazebo 附带的 ODE 库，运行旧版控制算法，仅作为离线基线，不加载 ROS 2 Control 或液压求解器，无需网络或图形界面。离线程序只支持本例的几何体和关节布局。B 区最终至少有一颗粒且峰值角度误差小于 0.15 弧度才返回成功。可选的 CSV 每 0.04 秒记录时间、轮次、阶段、A/B 计数，随后依次为回转体、大臂、小臂、铲斗的质心坐标与 wxyz 四元数，最后是各颗粒的 xyz 坐标。文件无表头。

```bash
./demo.sh check src/grain_excavator_sim/config/demo.yaml poses.csv
colcon test --packages-select grain_excavator_sim
colcon test-result --verbose
```

## 代码入口和边界

| 文件 | 可修改的内容 |
| --- | --- |
| [world.py](src/grain_excavator_sim/scripts/world.py) | 机构尺寸、逆运动学、碰撞形状、颗粒、料区和相机 |
| [cycle.hpp](src/grain_excavator_sim/src/cycle.hpp) | 轨迹插值、关节速度反馈、计数范围 |
| [controllers.yaml](src/grain_excavator_sim/config/controllers.yaml) | 控制器、轨迹增益和容差 |
| [system.cpp](src/grain_excavator_sim/src/system.cpp) | ROS 2 Control 仿真硬件、超时和执行方式 |
| [fluid.hpp](src/grain_excavator_sim/src/fluid.hpp) | 液压压力、流量和关节力矩 |
| [dtt_hydraulics.hpp](src/grain_excavator_sim/src/dtt_hydraulics.hpp) | DTT 阀开度、共享供油、受限参考与双腔求解器接口 |
| [flow_plan.py](src/grain_excavator_sim/scripts/flow_plan.py) | 液压轨迹分段计时 |
| [gpu_ray_alignment.cpp](src/grain_excavator_sim/src/gpu_ray_alignment.cpp) | 校正 Gazebo Classic 11 GPU 雷达的采样像素位置 |
| [lidar_fusion.cpp](src/grain_excavator_sim/src/lidar_fusion.cpp) | 四路仿真雷达同步、位姿插值和点云发布 |
| [lidar_scene.cpp](src/grain_excavator_sim/src/lidar_scene.cpp) | 机体过滤、OctoMap 建图和 FCL 轨迹碰撞检测 |
| [free_motion.cpp](src/grain_excavator_sim/src/free_motion.cpp) | OMPL RRTConnect、带载姿态约束与路径简化 |
| [timing.cpp](src/grain_excavator_sim/src/timing.cpp) | TOPPRA、关节加速度与双泵流量约束 |
| [bucket.hpp](src/grain_excavator_sim/src/bucket.hpp) | Gazebo 铲斗截面与斗内颗粒判定 |
| [excavation.hpp](src/grain_excavator_sim/src/excavation.hpp) | C++ 高度图、挖掘带选择、逆运动学、流量重定时和 PM-ESC |
| [autonomous_excavation.cpp](src/grain_excavator_sim/src/autonomous_excavation.cpp) | C++ 自主挖掘任务状态、Action 执行、负载恢复 |
| [hydraulics.cpp](src/grain_excavator_sim/src/hydraulics.cpp) | 油缸伸缩与铲斗连杆显示 |
| [plugin.cpp](src/grain_excavator_sim/src/plugin.cpp) | Gazebo 关节驱动和 ROS 2 话题 |
| [check_cycle.cpp](src/grain_excavator_sim/src/check_cycle.cpp) | 离线物理测试和轨迹记录 |

固定轨迹模式使用预设路点，自主挖掘模式根据料堆表面选点。物料采用球形等效颗粒，挡边用于限制滚动。实机几何、粮食流动和液压系统尚未标定。计数只适合比较仿真策略，无法换算实机吨位。不要接入实机。
