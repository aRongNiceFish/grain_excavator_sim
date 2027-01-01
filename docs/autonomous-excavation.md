# 四雷达自主挖掘

## 启动

从工作区根目录启动固定底盘的自主挖掘：

~~~bash
./demo.sh auto
~~~

快速单轮调试可运行 ./demo.sh auto dig_cycles:=1 gui:=false camera:=false。也可以显式调用 launch：

~~~bash
ros2 launch grain_excavator_sim demo.launch.py autonomy:=true drive:=dtt_hydraulic
~~~

autonomy:=true 需要 drive:=dtt_hydraulic，与手动模式不兼容。底盘固定在 world 原点，保留原有固定轨迹和手动模式。运行 `./demo.sh auto rviz:=true camera:=false` 可同时查看 Gazebo 和 RViz2。省略 `camera:=false` 时驾驶室相机仍发布图像，自动模式下 RViz2 默认打开 [lidar.rviz](../src/grain_excavator_sim/config/lidar.rviz)。

## 四向雷达测试

在工作区根目录运行 `./demo.sh lidar`。Gazebo 在后台运行，RViz2 显示点云。测试模式启动液压控制器与融合节点，保持初始姿态，跳过自主任务节点。加 `gui:=true` 可同时查看 Gazebo 场景。测试靶板有可见几何和 ODE 碰撞几何。融合节点只能从传感器获取靶板回波。关闭测试后再运行 `./demo.sh auto rviz:=true camera:=false` 即可恢复[正常挖掘场景](lidar-work.png)。

四台雷达均使用 `gpu_ray`。默认使用标准档，运行 `./demo.sh lidar lidar_profile:=dense` 切换到高密度档。自主挖掘同样支持 `lidar_profile:=dense`。

![Intel Xe 核显上的四台 GPU 雷达在 RViz2 中观测不同高度的靶板](lidar-gpu.png)

| RViz2 图层 | 靶板高度 | GPU 标准档单帧最高回波 | GPU 高密度档单帧最高回波 |
|---|---:|---:|---:|
| Front LiDAR 3D 橙色 | 2 m | 1.978 m | 1.978 m |
| Left LiDAR 3D 绿色 | 3 m | 2.912 m | 2.998 m |
| Rear LiDAR 3D 蓝色 | 4 m | 4.002 m | 3.999 m |
| Right LiDAR 3D 粉色 | 5 m | 4.999 m | 4.989 m |

以初始姿态下的上车为准，颜色跟随传感器转动。最高回波取自靶板内侧表面，离散射线可能从顶边下方穿过。普通场景里，某台雷达只扫到平地时，对应的彩色图层会为空。关闭 **Ground** 可隐藏地面扫描线，关闭 **3D voxels** 可单看实测点。若要按高度着色，关闭四路彩色图层并勾选 **Fused by height**。用 **Before self filter** 检查机体回波，**All voxels** 查看包含地面的完整占据图。

保持测试场景运行，在另一个终端从工作区根目录执行以下命令，校验 10 组时间戳一致的点云。

~~~bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 src/grain_excavator_sim/tools/check_lidar.py
~~~

脚本核对分层点云与完整地图的一致性，并在单路、融合和体素三种数据中检查四块靶板的高度及纵向覆盖。只验证四个方位的可见目标。机械臂遮挡、近场盲区和未观测空间仍需单独评估。

### GPU 雷达配置与校验

本机运行 Gazebo Classic 11.10.2，`glxinfo -B` 显示硬件加速已启用，`~/.gazebo/ogre.log` 中的渲染器为 Mesa Intel Xe Graphics (TGL GT2)，OpenGL 4.6。即使 `gui:=false`，GPU 传感器仍需要可用的图形环境。

在默认四靶板场地关闭 Gazebo 窗口、相机与 RViz2，接收 10 组同步数据。每台雷达目标更新频率为 3 Hz 仿真时间。下表的接收频率按墙钟计算，受机器负载、订阅情况影响。

| 采样档位 | 每台采样 | 四靶板内侧单帧总回波 | 实际接收频率 |
|---|---|---:|---:|
| GPU 标准 | 122 × 57 | 2,389 | 1.73 Hz |
| GPU 高密度 | 182 × 85 | 5,268 | 1.64 Hz |

- [Gazebo 11.10.2 的 GpuRaySensor](https://github.com/gazebosim/gazebo-classic/blob/gazebo11_11.10.2/gazebo/sensors/GpuRaySensor.cc#L224-L278) 会将垂直视场限制到 90°。GPU 配置采用水平 ±60°、垂直 −55° 至 33°，相邻方向角度重叠 30°。后雷达向后上方移动，减少配重遮挡。
- [GpuLaser 的第二遍采样](https://github.com/gazebosim/gazebo-classic/blob/gazebo11_11.10.2/gazebo/rendering/GpuLaser.cc#L574-L712) 将点置于像素边界。在本机复现了约一行的俯仰错位。[校正插件](../src/grain_excavator_sim/src/gpu_ray_alignment.cpp) 在渲染时将采样点移到像素中心，并避免第一帧扫到其他雷达的采样网格。插件依赖 Classic 11 的 OGRE 纹理名称和投影布局，升级 Gazebo 后应重新运行四靶板校验。校验脚本也检查原始融合云的高度范围，防止地面分层掩盖错位。
- GPU 基于可见网格测距。机体和履带可见面使用仿真专用的 `laser_retro=65535` 标记，原始点云仍保留遮挡和机体回波。融合时在几何过滤之外剔除该标记。外部障碍物需具备可见面，且应避免复用这一保留值。只在 ODE 中设置碰撞盒的障碍物不会被 GPU 雷达看到。
- 当前场地为已知水平面。GPU 环境点的绝对高度小于斜距的 0.1% 时按零处理，以消除深度纹理量化产生的假障碍，12 m 处容差约 12 mm。原始点保留实测值。分层显示沿用 5 mm 地面阈值，离地体素中心高度大于零。换成坡地时需重新处理地面估计。高度图和 OctoMap 使用完整环境数据。

## 四雷达感知与轨迹检查

参考 MathWorks 的[点云场景提取](https://www.mathworks.com/help/robotics/ug/extract-scene-from-lidar-data.html)和[挖掘机避碰规划](https://www.mathworks.com/help/robotics/ug/plan-collision-free-path-for-excavator-arm-in-matlab-with-lidar-data.html)示例。这里由 Gazebo Classic 11 和 ODE 提供仿真，用 ROS 2 Humble、C++、OctoMap 和 FCL 完成感知和碰撞检测，无 MATLAB 或 Unreal 运行依赖。

~~~text
Gazebo 四台 gpu_ray 雷达 + /joint_states
        ↓ lidar_fusion 按时间戳插值并转换到 world
原始融合点云 → 去除机身、履带、臂架、铲斗和斗内回波
        ├─ 5 cm 降采样 → A 区 10 cm 高度图 → 切削带选择
        └─ 四个独立射线原点 → 10 cm 三维 OctoMap
                            ↓
候选姿态和 JTC 轨迹检查 → FollowJointTrajectory
                            ↓
ROS 2 Control → DTT 阀控与双腔液压 → Gazebo
        ↑ 关节、压力、速度、限矩反馈和更新后的三维地图
~~~

[world.py](../src/grain_excavator_sim/scripts/world.py) 在上车体安装四台雷达，默认各自以 3 Hz 仿真频率扫描 122 × 57 条射线，量程 0.1 至 12 m。安装点和碰撞盒从 SDF 同步生成到 URDF，避免维护两套外参。

| 方向 | 相对 swing 的位置（m） | 偏航 |
|---|---|---|
| front | (1.14, 0.82, 1.04) | 0° |
| left | (0.38, 1.02, 1.04) | 90° |
| rear | (−1.95, 0, 0.88) | 180° |
| right | (0.55, −1.02, 1.04) | −90° |

1. [lidar_fusion.cpp](../src/grain_excavator_sim/src/lidar_fusion.cpp) 等四路到齐，最大时间差 40 ms。按各自时刻插值关节角，插值区间超过 80 ms 或缺少有效回波时放弃该批。原始点云与地图统一使用最新一帧的时间戳。
2. [lidar_scene.cpp](../src/grain_excavator_sim/src/lidar_scene.cpp) 从 URDF 计算各节位姿。按带 5.5 cm 余量的有向碰撞盒剔除自身，另屏蔽斗内和斗口附近随斗移动的物料。四路分别从各自原点向环境回波投射射线，自身回波不参与清空。占据优先于空闲，未观测到的位置保持未知。地图按同步批次重建，避免旧料堆残留。
3. [autonomous_excavation.cpp](../src/grain_excavator_sim/src/autonomous_excavation.cpp) 在让位和返回时采集多个角度，仅用最近 3.5 秒内至多 12 帧填补最新高度图中的缺测单元。每轮重新采集。A 区覆盖率达到配置阈值（504 格中默认要求 80%，船舱连续粮食场景要求 30%），并且三维地图与最新点云时间戳一致后才选点。
4. [excavation.hpp](../src/grain_excavator_sim/src/excavation.hpp) 在 9 个方向、27 个入口和 1.15～2.26 m 的 8 种行程中选取切削带。船舱连续粮食深挖模式默认允许齿尖触底，其他模式保持原有 5.5 cm 齿尖中心线离地余量。收斗时按销轴内缩、斗齿扫掠半径、切削角和一颗物料的直径预留近端挡边间隙。[候选碰撞检查](../src/grain_excavator_sim/src/motion.hpp)单独检查开斗预备姿态。渐进挖掘时齿尖会越过入口 0.55 m，因此在预备姿态对占据体素额外预留一格（10 cm）余量，物料也参与检查。若该姿态受阻，继续比较其他候选。最大切深下的入料、拉斗末端和收斗姿态再按接触规则检查。发出每段轨迹及 PM-ESC 更新前，按 JTC 三次 Hermite 插值采样。每次地图更新复查实测姿态和剩余轨迹。检查包括非相邻构件自碰撞、地面和占据体素。Gazebo 物料视觉回波使用专用强度标记，融合时给占据体素保留物料标签。接触阶段只豁免铲斗与物料标签体素之间的接触，普通障碍仍参与碰撞检查。自由空间段仍使用全部障碍检查并可重规划。除深挖时的齿尖触底外，非物料碰撞或无法规划时进入 `stopped`。运行中超过约 0.9 秒没有新地图也会停止。

## 任务分配和装斗反馈

任务管理器只调度本机 A → B 搬运。每次扫描后检查 B 区目标与最大轮数，再给接触作业和自由空间规划器分配动作。按轮数运行沿用 `./demo.sh auto`。例如 `./demo.sh auto dig_cycles:=5 transfer_goal_m3:=0.03` 最多作业五轮，每轮返回后若 B 区已有 0.03 m³ 颗粒则提前结束。日志 `task ended` 区分达到体积、轮数用尽或没有可挖目标。体积目标默认为零，表示只按轮数及物料可用性结束。

- 参考 DTT 的 [excavator_server.py](https://github.com/dtt-github/construction-site-simulation/blob/201ea9fb41f25ef912b9790b6fda381473eab20d/phase2/excavator_server.py) 中的 `_plan_face` 和 `bucket_profile_fill_kernel`。本项目用雷达高度图选择工作面，Gazebo 插件用颗粒位置测量斗内和 B 区存量。
- 切削带采用非零料面第 90 百分位估计表面。沿拉斗轨迹采样 24 段，逐格插值得到斗齿经过的最低切削面，每个已观测网格只计一次。深挖模式按配置的初始切深比例开始，再逐步加深。每格贡献为 `max(0, 高度 − 切削面高度) × 0.01 m²`。选点计入横向偏心、行程、超过装斗目标的余量和上轮低装载位置的扣分。发布值按选定的初始切深和加深模式重新积分。
- 预计装斗量为可挖体积乘回收系数，并受有效容量约束。初值 0.40，抬升结束后用本轮装斗体积和预估切削体积的比值更新，新观测权重 0.30。装斗不足预测的 35% 时，下一轮相近切削带评分乘 0.8。
- [plugin.cpp](../src/grain_excavator_sim/src/plugin.cpp) 将颗粒中心转换到铲斗销轴坐标系，[bucket.hpp](../src/grain_excavator_sim/src/bucket.hpp) 按斗内宽度和斗口闭合截面判定。每个等效球按 `4πr³/3` 计量。B 区排除仍在斗内的颗粒。斗口以上堆起的颗粒和横跨斗口而中心在外的颗粒可能漏计。即使抬升时测到零，铲斗仍可能携带物料，因此保留卸料步骤。两者都是仿真几何测量，无法直接换算真实松散物料体积。原 /grain/counts 保持区域计数语义。

## 自由空间规划和时间参数化

- `clear / pre_dig / swing / approach / raise / return` 先验证直达轨迹。预计轨迹碰撞时，拒发新目标或取消在途目标，等待控制器确认、近静止和新地图，再在后台运行 [OMPL RRTConnect](https://ompl.kavrakilab.org/classompl_1_1geometric_1_1RRTConnect.html)。当前姿态已经碰撞、取消未确认、数据超时、搜索无精确解或重规划次数耗尽均停止。急停不触发自动恢复。
- [free_motion.cpp](../src/grain_excavator_sim/src/free_motion.cpp) 使用回转角、动臂角、斗杆角和铲斗对地俯仰角，在采样后还原腕关节并检查限位与 FCL 碰撞。带载回转与接近卸料点时，斗姿保持在 37°～57°，销轴高度至少 1.10 m。运行时按新地图复查实测姿态和剩余路径。
- 搜索合并触发时和重新起步时的占据体素，加 16 cm 检查余量。高度超过 0.8 m 的回波沿底盘径向向后补 60 cm，缓解立柱背面遮挡。仅搜索使用这些保守几何体，不改写 OctoMap。起点或目标过近可能没有解。RRTConnect 随机采样，限时失败不代表数学上无解。
- [timing.cpp](../src/grain_excavator_sim/src/timing.cpp) 直接使用 [TOPPRA C++](https://github.com/hungpham2511/toppra/tree/b8ffb2b637095ac836ae170d97a625ffb88f94a1/cpp/src) 和 Seidel 求解器。每条直线关节路径分 40 个区间，按当前位置的油缸速度臂、伸缩面积、阀流量、共享双泵和回转限速设置路径速度上限，流量预算取 85%。四轴加速度上限依次为 0.85、1.0、1.25、1.6 rad/s²，属于仿真调参值。折点速度归零，按恒定路径加速度生成 JTC 的位置和速度，区间内再次抽样校验流量。保留动作最短时间，因此不保证整轮全局最短。
- `insert / scoop / curl / lift / retreat` 保留接触动作、PM-ESC 时钟和 DTT 受阻退避逻辑。TOPPRA 端点运动时长作为额外下限，拉斗按不同深度的实际几何路径校验流量。不会在切土途中随机绕行。卸料翻斗和等待也按指定动作执行。

## 复现碰撞检测

将下面的立柱加入临时场景。立柱只在 Gazebo 中创建，规划器通过四路雷达获取观测。

~~~bash
cp src/grain_excavator_sim/config/demo.yaml /tmp/grain-pillar.yaml
sed -i 's/^grain_mode:.*/grain_mode: coarse/' /tmp/grain-pillar.yaml
echo 'obstacles: [{center: [4.35, 1.48, 1.0], size: [0.45, 0.45, 2.0]}]' >> /tmp/grain-pillar.yaml
./demo.sh auto config:=/tmp/grain-pillar.yaml dig_cycles:=1 rviz:=true camera:=false
~~~

日志中的 `replan`、`RRTConnect solution edges` 和 `TOPPRA edges` 分别表示发现路径受阻、得到绕行解、时间参数化完成。另开终端查看 `ros2 topic echo /autonomy/planner_status --qos-durability transient_local`。参数 `max_replans:=0` 可恢复遇障停车。把上述立柱换成 `center: [3.30, 2.70, 1.60], size: [0.65, 0.65, 3.20]` 可验证目标被占用时拒发。进入 stopped 后需重启任务。

## 状态流程

~~~text
waiting → clear → scan → pre_dig → insert → scoop → curl → lift
        → swing → approach → dump → settle → raise → return
        → scan → 下一循环
~~~

船舱深挖时，若在 `insert` 或 `scoop` 阶段触底且仍有拉斗空间，就在 `curl` 前加入 `floor_trim → floor_pull`。

每次挖掘前重建局部高度网格。算法在 A 区范围内检查一组相邻切削带，汇总带内观测到的料堆高度，并检查带端姿态能否通过现有关节限位。轨迹时间按当前销轴力臂、油缸面积、阀方向流量和双泵总流量保守重算。自主节点还根据回转限压、马达排量、黏性阻尼和摩擦计算空载稳态转速上限，按三次曲线的峰值速度预留 15% 余量。降低溢流比例会延长部分回转动作。该修正仅用于自主路径计时。

## 拉斗阶段的功率极值搜索

本项目在原有规划器上加入 Sotiropoulos 与 Asada 的 [A Model-Free Extremum-Seeking Approach to Autonomous Excavator Control Based on Output Power Maximization](https://doi.org/10.1109/LRA.2019.2893690)（2019）。论文图 2 的 penetrate、drag、scoop 分别对应程序中的 `insert`、`scoop`、`curl`。为保留原有话题和状态名，程序只在 `scoop` 阶段开启功率反馈。雷达选点、回转、卸料和受阻恢复沿用项目中的任务规划器。

1. **测量功率和深度**。依据论文式 (1) 及第 IV 节，使用斗杆双腔压力产生的液压力矩（未扣阻尼）与实际角速度的乘积估算正向机械输出功率。斗杆反转、制动时计零，不累计动臂和铲斗的功率。用实测关节角和模型中斗齿端点的几何位置计算深度，深度基准是该切削带扫描得到的最高表面。两路反馈时间戳相差超过 50 ms 时跳过该次更新。
2. **估计局部梯度**。按式 (22)–(24) 对每个约 100 ms 窗口的平均功率与深度做带遗忘因子的递推最小二乘估计。只在有效窗口达到 5 个、实测深度变化充分时调整名义深度。每次拉斗重置估计器，下一轮继承上轮名义深度并限幅。
3. **修正动臂**。按式 (25)–(29) 使用归一化梯度、增量 PI、梯形积分和正弦扰动。程序用斗齿深度表示动臂修正量，几何反解只改变动臂关节。斗杆与铲斗继续按参考路径运动，补偿绝对俯仰。论文实验台采用动臂速度控制，本实现适配现有 ROS 2 位置轨迹接口。
4. **更新剩余轨迹**。按可行深度上下界采样检查阀与泵的流量需求。约每 100 ms 通过同一个 FollowJointTrajectory Action 替换剩余拉斗路径，末段 0.25 s 保留已发目标。中间点保留速度，终点速度为零。旧目标的取消回调不会推进任务，也不会重置停滞计时。收斗目标随最后一次下发的深度更新。

运行 `./demo.sh auto dig_cycles:=1 gui:=false camera:=false` 可直接查看 `PM-ESC` 日志。字段 `power` 是瞬时斗杆正向功率（W），`measured`、`nominal`、`command` 分别表示实测、名义和含扰动的指令深度（m）。`gradient` 是相对功率梯度（1/m），`updates` 是当次拉斗的有效 PI 更新数。受阻或液压滞后时，实测值可能显著偏离指令。该功率包含机构运动和负载的影响，不能直接等同于土壤吸收的功率或装斗量。

## 受阻恢复

DTT 反馈同时满足以下条件时才判作受阻：

- 当前关节速度参考显著非零
- 实际速度低于参考速度的四分之一
- 当前压力达到主溢流值附近
- 执行扭矩达到方向对应的力矩限值
- 以上情况持续达到 stall_seconds

轨迹末尾 0.35 s 的计划减速期暂停判定。切削阶段到达计划终点后，如果 Action 仍在等待关节收敛，则重新计时，检测持续限压。受阻后取消当前轨迹，按当前姿态安排抬升和后退，再做新一轮扫描。受阻后名义深度乘以 0.85，新扫描的可行深度上限按重试次数乘以 0.75 的相应次幂，同时受上一次退让上限约束。超过重试上限后进入 stopped。/grain/estop 可取消当前动作并进入停止状态。

## 话题

| 话题 | 消息 | 用途 |
|---|---|---|
| /grain/lidar/{front,left,rear,right} | sensor_msgs/msg/PointCloud2 | 四路原始回波，各自使用 lidar_方向_link 坐标系 |
| /autonomy/fused_raw | sensor_msgs/msg/PointCloud2 | world 坐标的有效回波，剔除前，按需发布 |
| /autonomy/lidar_points/{front,left,rear,right} | sensor_msgs/msg/PointCloud2 | 转到 world 的四路有效回波，保留自身，按需发布 |
| /autonomy/non_ground_points/{front,left,rear,right} | sensor_msgs/msg/PointCloud2 | 四路剔除机体和平地后的全分辨率回波，按需发布 |
| /autonomy/ground_points 与 /autonomy/non_ground_points | sensor_msgs/msg/PointCloud2 | 按平地阈值拆分的两部分 site_points，按需发布 |
| /autonomy/above_ground_voxels | sensor_msgs/msg/PointCloud2 | 地面以上占据单元中心，按需发布 |
| /grain/site_points | sensor_msgs/msg/PointCloud2 | 剔除自身并降采样的环境点云，坐标系已改为 world |
| /autonomy/occupied_voxels | sensor_msgs/msg/PointCloud2 | 三维占据单元中心，`intensity=1` 表示看见物料颗粒，`0` 表示普通环境占据单元 |
| /autonomy/free_voxels | sensor_msgs/msg/PointCloud2 | 三维空闲单元中心，数据量大，仅在订阅时发布 |
| /autonomy/planner_status | std_msgs/msg/String | 自由空间阶段、搜索和时间参数化日志 |
| /autonomy/planned_trajectory | trajectory_msgs/msg/JointTrajectory | 检查通过并准备下发的相对关节轨迹 |
| /autonomy/cuttable_volume_m3 | std_msgs/msg/Float64 | 选定切削带初始可挖体积 |
| /autonomy/expected_load_m3 | std_msgs/msg/Float64 | 预计装斗体积 |
| /autonomy/bucket_load_m3 | std_msgs/msg/Float64 | 当前斗内等效球总体积 |
| /autonomy/delivered_m3 | std_msgs/msg/Float64 | 当前 B 区已卸载的等效球总体积 |
| /autonomy/collision_status | std_msgs/msg/String | clear 或 blocked 及原因，保留最近结果。仅接触阶段的铲斗可穿过物料标记体素，其他碰撞仍拦截 |
| /autonomy/terrain_height | sensor_msgs/msg/PointCloud2 | 汇总网格，world 坐标，z 为网格测得表面高度 |
| /autonomy/dig_target | geometry_msgs/msg/PointStamped | 本轮初始切入的斗齿目标，拉斗中的深度变化见 PM-ESC 日志 |
| /grain/phase | std_msgs/msg/String | 当前状态，例如 insert、dump、stopped、done |
| /grain/counts | std_msgs/msg/Int32MultiArray | 循环号、A 区、B 区和区外颗粒簇数 |
| /grain/hydraulics | control_msgs/msg/DynamicJointState | 受载压力、参考/实际速度和执行扭矩限值 |

## 可调参数

[config/autonomy.yaml](../src/grain_excavator_sim/config/autonomy.yaml) 控制每轮停滞重试次数、停滞持续时间和最大切入深度。下列参数随节点启动加载。

| 参数 | 默认值 | 含义 |
|---|---|---|
| max_replans | 2 | 每个自由运动阶段的重规划次数上限 |
| planning_seconds | 1.0 | OMPL 单次搜索墙钟时间预算，单位秒 |
| bucket_capacity_m3 | 0.22 | 估算装斗时的等效球体积上限，单位 m³ |
| transfer_goal_m3 | 0.0 | B 区目标体积，正值启用，单位 m³ |
| pm_esc | true | 设为 false 可使用原有单终点拉斗模式 |
| max_depth | 0.32 | 最大切入深度（m），另受离底间隙和重试限制 |
| seek_initial_fraction | 0.90 | 首轮取可行上限的 90%，预留向下调整空间 |
| seek_lambda | 0.85 | 每个估计窗口的遗忘因子 |
| seek_kp / seek_gain | 0.00015 / 0.0005 | 比例增益、每窗口积分增益 |
| seek_step_max | 0.002 | 每个窗口名义深度的最大变化（m） |
| seek_dither / seek_dither_period | 0.010 / 1.0 | 探测扰动的幅度（m）和仿真周期（s） |

这些是本仿真使用的参数，论文没有给出本机的标定值。dig_cycles launch 参数可以覆盖 demo.yaml 的 cycles。LiDAR 位姿和装配初始关节角由场景生成后传给节点，保持模型几何与感知坐标一致。

## 当前边界

- 三维图只表示当前四路视野。外部通过两组 PointCloud2 读取占据和空闲中心。未知、被遮挡和超出量程的空间没有可通行保证。轨迹检查使用半径 10 m 内的占据单元，地面按已知平面检查。
- 切入、拉斗、收斗、抬升和退避期间，只有带物料回波标签的占据体素允许铲斗接触。其他障碍和机体其他部分仍参与碰撞检查。点云标签的识别依赖 Gazebo GPU 雷达能看到物料视觉网格，完全遮挡或未观测到的颗粒无法分类。斗内遮罩也可能滤掉紧贴斗口的物体。
- 使用简化碰撞盒和离散轨迹采样。控制器跟踪误差、制动距离、地图延迟和移动物体都可能导致漏检。没有移动障碍预测、实机载荷传感器或移动底盘定位。
- 受阻判断使用双腔积分压力和由同一组压力计算的液压力矩。两者相互关联，不能当作独立传感器读数。液压参数、地形接触和土体阻力没有实机标定。
- Gazebo 仿真中的一次或多次成功不能证明真实机器上的安全性。禁止将本节点接入真实挖掘机控制链。

## 任务与重规划验证（2026-12-21）

构建通过。`colcon test-result --all` 汇总 61 项记录，含 5 个 CTest 套件和 56 个独立用例，零失败、零跳过。Humble 下使用无 GUI、关闭相机的 Gazebo 实例验证。各场景独立运行，结果来自不同测试轮次，RRT 采样、雷达帧相位和颗粒接触均会影响行为。

| 场景 | 结果 |
|---|---|
| 细粒 243 簇，更新颗粒间隙前 | 完成两轮，A/B/区外为 204/36/3 簇 |
| 粗粒 72 簇，按颗粒直径修正收斗间隙后 | 两轮完成，第二轮切入时退避一次。A/B/区外为 61/6/5 簇。第一轮抬升计量为零，卸料后 B 区仍有 2 簇 |
| 可绕行立柱，中心 (4.35, 1.48, 1.0) | 让位、进入挖掘区、带载回转均搜索到绕行路径，完成一轮 |
| 占用目标，中心 (3.30, 2.70, 1.60) | 返回 RRTConnect no exact path，没有下发首段轨迹 |
| 回转开始后通过 /spawn_entity 加入立柱，中心 (1.55, 3.8, 1.2)，尺寸 (0.45, 0.45, 2.4) | 控制器确认取消。带载回转和卸料后返回均找到三段路径，完成一轮。此前切削受阻退避两次 |
| 细粒，最多两轮，目标 0.01 m³ | 一轮后以 transfer goal reached 结束，B 区为 26 簇 |
| 带载绕行及计时 C++ 测试 | 连续 10 次通过，检查关节速度、加速度、液压流量、折点停车、路径碰撞和不可达目标 |

曾在初始让位近距离突然插入障碍物时观察到控制器因跟踪误差中止，另一次因起点余量不足停止。实际接触或无解时仍需重新布置场景并重启。规划器不预测运动障碍物，也不能消除雷达采样和液压制动的延迟。

## 四雷达验证（接入 RRTConnect 前）

Humble 构建通过，`colcon test-result --all` 汇总 57 项零失败，含 5 项 CTest 套件记录和 52 个测试用例。RViz2 实测订阅 /grain/site_points，截图见页首。下表记录关闭 Gazebo GUI 和相机的实际运行结果。

| 测试 | 观察结果 |
|---|---|
| 默认细粒 243 簇 | 两轮完成，初次和末次覆盖 464、487 格，最终 A/B/区外为 199/36/8 簇 |
| 粗粒 72 簇 | 第二轮切入受阻退避一次，重扫后完成两轮。初次和末次覆盖 431、473 格，最终 63/3/6 簇 |
| 启动前放置立柱 | 首段轨迹检查命中铲斗与立柱，控制器没有收到动作目标 |
| 首段回转开始后插入相同立柱 | 四路原始话题、融合前后、占据和空闲点云均有数据。检测到铲斗路径被占用，控制器确认取消 |
| 回转中暂停融合节点 | 报告 `blocked clear 3D map stale`，取消轨迹 |
| 拉斗中发送急停 | 进入 stopped，供油和阀芯归零，油腔仍有压力 |

两轮完成只表示动作流程走完。粗粒试验中 B 区仅收到 3 簇，受阻退避、较短行程和离地余量都会影响装载量。各次接触条件不同，结果不用于推断产量提升。

## 双层液压验证（2026-12-20）

ROS 2 Humble 构建通过，包内 50 项测试全部通过。以下为关闭 GUI 和相机后各次 Gazebo 验证的结束状态。颗粒碰撞顺序会影响装载量和重试次数。

| 场景 | 结果 | A / B / 区外颗粒簇数 |
|---|---|---|
| 细粒 243 簇，额定压力 | 完成两轮 | 135 / 53 / 55 |
| 粗粒 72 簇，额定压力 | 完成两轮 | 29 / 21 / 22 |
| 粗粒，`dtt_relief:=0.45` | 完成一轮，本次未触发重试 | 65 / 2 / 5 |
| 粗粒，拉斗中急停 | Action 取消，状态为 stopped，未进入 curl | 未统计 |

低压测试采集了 2,130 帧液压消息。逐帧核对四支路供油量之和与总泵流量一致、总量不超过 388 L/min、液压力矩位于当步限值内，以及扣除阻尼与回转摩擦后的关节力矩。急停测试中总供油量由约 240 L/min 下降至零，目标与实际阀芯全部归零，油腔仍有压力。控制链、参数和遥测定义见[液压说明](control-and-hydraulics.md)。

## PM-ESC 验证记录（接入双层液压前）

ROS 2 Humble 构建通过，43 项测试全部通过，包括 13 项自主挖掘测试。合成测试给执行器加入一阶滞后，依次把功率峰值设在 0.21、0.11、0.20 m。每段持续 30 s，三个阶段末的名义深度误差均小于 10 mm。实际一段拉斗通常只有几秒，这个误差指标只适用于合成测试。

| Gazebo 场景 | 执行结果 | 结束时 A / B / 区外颗粒簇数 |
|---|---|---|
| 细粒 243 簇，额定溢流压力 | 两轮完成，均在拉斗中更新轨迹 | 115 / 84 / 44 |
| 粗粒 72 簇，额定溢流压力 | 两轮完成，均在拉斗中更新轨迹 | 28 / 20 / 24 |
| 粗粒 72 簇，溢流比例 0.45 | 第一次拉斗受阻，取消、退避、重扫后重试完成一轮 | 64 / 2 / 6 |
| 粗粒 72 簇，拉斗中发急停 | 控制器确认取消，任务停在 stopped，未进入 curl | 未统计 |

粗粒测试用 `demo.yaml` 的副本，将 `grain_mode` 设为 `coarse`。低压测试另传 `dtt_relief:=0.45 dig_cycles:=1`。表中是各次独立运行的观测值。接触初始条件会影响结果，不能据此断言产量提高或实际土壤功率达到最大值。

## 第一阶段原始验证记录（接入 PM-ESC 前）

构建及回归测试通过，36 项测试零失败。测试含 IK、液压流量重定时、高度图切削带选择、限矩停滞判定及 LiDAR SDF 描述。

粗粒 72 簇双轮仿真中，最终扫描覆盖 503/504 个网格单元。第一轮检测到 DTT 受阻两次，节点取消动作并后退、重扫和减小切入深度后完成；第二轮直接完成。最终区域统计为 A 区 21、B 区 10、区外 41 簇。默认细粒 243 簇单轮也成功完成，无重试。不同初始颗粒接触与排序会改变回波、目标和重试次数。

## 连续粮食的深挖停止策略

连续介质场景默认启用 `deep_scoop`。每轮先用四雷达高度图选一条经过碰撞检查的切削带，再斜切到计划深度，沿带向内拉斗时继续逐渐下压。此模式暂停 PM-ESC 深度寻优，使用 TOPPRA 和液压流量约束给各段轨迹定时，触底后再按实测姿态生成后续轨迹。

切削阶段每 20 ms 读取液压状态，并与 20 Hz 的斗内体积回读配对。斗齿接触由 ODE 单独报告。先到达的满斗、限压或行程终点决定本次收斗原因。

1. 斗内体积达到 `scoop_full_fraction × /autonomy/bucket_capacity_m3` 时请求停止拉斗。默认系数为 1.0，容量来自真实的 Cavity 体素数和单元体积，不使用规划器的 `bucket_capacity_m3=0.22` 估值。
2. 挖掘油缸（动臂、斗杆、铲斗）的实际阀芯和目标方向一致时，只检查该方向的供油腔压力。任一相关油缸压力连续达到 `scoop_relief_fraction × dtt_relief × P_RELIEF` 时请求停止。默认系数为 1.0。中位或反向时不拿另一侧的困油压力作为挖掘阻力。
3. 行程末端仍未满斗时，从当前切削段转入完整收斗。舱壁、斗背、其他构件、非物料障碍、关节限位、最大切深、停滞退避和急停保护保持有效。

### 船舱薄料触底

船舱连续粮食场景默认开启 `floor_contact:=true`。入料或拉斗时，斗齿触底会切换作业姿态。完整收斗仍由装斗量、液压限压或剩余行程决定。

~~~text
insert 或 scoop → 斗齿触底 → 取消剩余下压轨迹 → 等待实测关节稳定
    → floor_trim  小幅卷斗，保持齿尖水平位置
    → floor_pull  贴底向内拉斗，逐步减小斗底对地夹角
    → curl        从当前销轴位置完整收斗
    → lift → swing → approach → dump
~~~

1. [切削规划器](../src/grain_excavator_sim/src/excavation.hpp)根据齿板的 6 mm 轴向延伸量和 25 mm 半厚计算齿尖下缘。预计能触底时，尽量把最后 12 mm 下降留给拉斗阶段，在约 60% 的水平行程处降速，保留其余行程用于贴底取料。名义下探量按 −9° 末端俯仰角预留 1.5 mm 的 ODE 接触容差，仍受原有 5 mm 穿透保护。若没有收到实际接触事件，继续原轨迹。
2. [Bulk 插件](../src/grain_excavator_sim/src/bulk/model.cpp)在每个 ODE 物理步检测五个 `toothN_collision` 与 `yard::base::floor_collision` 的接触。新接触通过 `/bulk/tooth_floor_contact` 发布世界坐标和仿真时间。单个物理步的接触也有效。
3. [自主节点](../src/grain_excavator_sim/src/autonomous_excavation.cpp)收到本段有效接触后，取消当前轨迹，等待控制器确认、新的关节和液压反馈以及低关节速度。从实测齿尖半径减去原切削带的终点半径得到剩余行程。入料阶段提前触底时，贴底拉斗会替换原先排队的常规拉斗。
4. `floor_trim` 以齿尖为支点，在保持水平半径的同时小幅卷斗，目标增量至多 12°。随后 `floor_pull` 重新读取姿态，协调动臂、斗杆和铲斗，向原切削带终点拉斗。规划目标是把铲斗俯仰角逐渐调整到 −6°，并使齿板下缘与底板留约 2 mm 名义间隙。俯仰角已经更平缓时不会反向开斗。这里的角度是铲斗坐标系相对水平面的俯仰角，曲面斗底各处的实际对地夹角不同。
5. 两段动作都经过逆运动学、液压流量约束和碰撞检查。同一斗再次触底不会重复进入微收斗。若触底停稳后剩余行程不超过 5 cm，或已达到装斗目标、持续泄压，则直接从实测位置收斗。微收斗或贴底拉斗中也可因满斗或持续泄压提前结束，跳过剩余动作。完整收斗的目标仍为 47°。

运行时可在不同终端查看动作切换和触底位置。

```bash
ros2 topic echo /grain/phase
ros2 topic echo /bulk/tooth_floor_contact
ros2 topic echo /autonomy/planner_status --qos-durability transient_local
```

日志中 `touchdown pitch` 记录触底停稳后的俯仰角、剩余拉斗距离和斗内量。`floor_trim measured` 与 `floor_pull measured` 记录各段结束时的实测俯仰角、相对触底停稳时的累计拉斗距离及斗内量增量。`lifted` 是抬升后的留存量。

`./demo.sh bulk floor_contact:=false` 可恢复保留 5.5 cm 离地余量的深挖方式。普通颗粒场景和 `deep_scoop:=false` 的 PM-ESC 方式均不启用触底后的贴底拉斗。

**2026-12-29 仿真对照**。用 `ship_bulk.yaml` 副本调整前堆高度上限。表中数值为首轮抬升留存体积，单位为 m³。

| 场景 | 预留 5.5 cm | 触底直接收斗 | 触底微收后继续拉斗 |
| --- | ---: | ---: | ---: |
| 0.12 m 前堆，保留远堆 | 0.1004 | 0.1314 | 0.1492 |
| 0.06 m 前堆，移除远堆 | 无可用切削带 | 0.0394 | 0.0514 |

在 0.12 m 前堆试验中，选取 [world.py](../src/grain_excavator_sim/scripts/world.py) 的 `BUCKET_PROFILE` 中从 (−0.455, −0.545) 到 (−0.13, −0.56) 的斗底外板作为参考。该段相对铲斗坐标系的倾角约为 −2.64°。按项目绕 Y 轴的旋转约定，取该倾角减去实测铲斗俯仰角的绝对值，即可估算这段外板与水平舱底的夹角。

| 动作结束点 | 实测铲斗俯仰角 | 斗底外板对地夹角 | 斗内体积 |
| --- | ---: | ---: | ---: |
| 触底停稳 | −21.96° | 19.32° | 0.0844 m³ |
| 微收斗 | −9.37° | 6.73° | 0.0851 m³ |
| 贴底内拉 0.765 m | −5.84° | 3.20° | 0.1479 m³ |

各组为单次仿真，雷达采样、选带与触底位置存在波动。贴底拉斗的执行终点由原切削带确定，遇满斗或持续泄压可提前结束。斗内增量用于复核效果，无法保证每个位置都有更多料可取。料面低于高度图 3.5 cm 过滤阈值时仍可能无可用目标。

### 高料堆满斗对照

可在船舱场景中启用验证用高料堆。下列命令把前方料堆替换为高 0.69 m 的配置，并将切深上限设为 0.55 m。原示例的 0.63 m 与扩展后的长行程组合时，开启和关闭触底功能均复现过斗杆与料面体素冲突，触发保护停机。

```bash
./demo.sh bulk tall_pile:=true max_depth:=0.55 dig_cycles:=1
```

高料堆满斗测试中，斗腔几何体素容量为 0.5844 m³，满斗后正常取消拉斗、收斗、抬升并卸料，抬升时质量约 438 kg。普通 0.40 m 料堆受地面余量和切削行程限制，单斗不能保证达到几何满容量。若调 `max_depth`，须按料面、船舱底面和斗壳扫掠间距逐步验证。体素容量只是当前斗壳离散的几何估计，不能当作实斗的安全额定载荷。

通过 `deep_scoop:=false` 可恢复原有 PM-ESC 模式。`scoop_full_fraction`、`scoop_relief_fraction`、`scoop_stop_seconds` 和 `max_depth` 可以在 launch 命令中覆盖。压力停挖集成测试使用加重粮堆配置验证触发。标准干粮参数下未观察到泄压停挖，满斗或切削行程通常先到达。Gazebo 内验证不构成实机安全验证。

## 候选轨迹与动态扫掠排序（2026-12-29）

按 [装斗规划调研](bucket-fill-planning-research.md) 第 5 节，对 `Terrain::select()` 和 `Cut` 做了三点修改。

1. **按实际轨迹计算扫掠体积**。新增 `Terrain::swept(cut, depth, deepen)`：沿 `Cut::sample()` 的真实齿尖路径（含渐进俯仰和深挖加深分支）采样，按 0.68 m 半斗宽投影到高度图，每格只取其被经过的最深切底面一次，未观测格不计。静态 `available()` 保留用于对照和旧日志解释。
2. **扩大候选范围**。入口销轴半径由 5.16～5.56 m 扩至 5.16～6.20 m，行程由 1.15/1.30/1.46 m 扩至 1.15～2.26 m 共 8 档，方向仍为 −0.04～+0.04 rad。`select()` 增加 `deepen` 参数，自适应和深挖模式按初始深度与加深曲线评分。`autonomous_excavation` 的 `planned_volume` 改用 `swept()`。
3. **避免满斗截断造成并列**。评分改为：达到满斗目标（`capacity/recovery`）前按扫掠量排序；超过目标后计超挖惩罚 `5e-3 × 超额 m³` 和行程惩罚 `1e-3 × (行程−1.15) m`，同体积时优先更短、更省时的轨迹。实际可行性仍由 IK、限位、`curl_clearance` 和碰撞回调筛选，且只在分数超过当前最优时才调用碰撞回调。

验证：`autonomy` 单元测试 21 项全部通过（新增扫掠单调性/观测掩码、长行程优先、满斗目标下短行程优先三组用例）。−O2 下 `select()` 对 28×18 高度图约 37 ms/次。`autonomous_excavation` 目标已显式加 `-O2`。几何扫掠仍忽略撒漏、回流和负载，下一阶段仍需用 Bulk 试挖或闭环结果校准 `LoadHistory.recovery` 并验证实际抬升量。
