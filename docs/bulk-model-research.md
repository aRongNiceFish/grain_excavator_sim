# 连续介质粮食模型：理论来源、不足与改进调研

本文针对 [bulk-flow.md](bulk-flow.md) 描述的连续介质粮食仿真模块，梳理当前理论来源、模型不足，并在“粮食料堆、缓慢流动、无冲击、无飞溅”的条件下收窄适用文献范围，给出分阶段的修改建议。代码位置为 [src/grain_excavator_sim/src/bulk](../src/grain_excavator_sim/src/bulk)。

本文按 2026-12-25 追加的评审意见修订：当前程序定位为**实时性优先、用于控制与方案验证的定制化 2.5D 连续粮食近似模型**，不称为经过验证的粮食 μ(I) 连续介质模型。文中把文献原模型、当前离散算法、工程拟合参数和待验证假设分开陈述；未经推导或数据比对的内容标为模型假设或待验证项。

> **实现进度（2026-12-25）**　第 1～4 节和评审意见描述改造前的代码。第 5.2 节方案对应的最新方程、斗腔与接触改动、实测数值和待标定项见[连续粮食模型验证](bulk-validation.md)。

## 1. 当前模型的理论来源

### 1.1 文档明确引用的来源

[bulk-flow.md](bulk-flow.md) 第 55 行明确写明摩擦关系参考：

- **P. Jop, Y. Forterre, O. Pouliquen, "A constitutive law for dense granular flows", *Nature* 441, 727–730 (2006)**，arXiv 预印本 [cond-mat/0612110](https://arxiv.org/abs/cond-mat/0612110)。

代码中的 μ(I) 关系（[layer.hpp](../src/grain_excavator_sim/src/bulk/layer.hpp)、[bulk-flow.md](bulk-flow.md)）与该论文一致：

```text
I  = diameter × |shear_rate| / sqrt(pressure / solid)
μ  = μ_static + (μ_fast − μ_static) × I / (i0 + I)
```

[memory.md](../memory.md) 也记录：“理论参考 Jop 等，亦借鉴 DTT 质量管理思路。未引入外部 CFD、DEM 或 MPM 库。”

### 1.2 文档未引用、但代码实际采用的内容

Jop 等 2006 只给出 μ(I) 本构关系，不包含求解器本身。当前模块是多种近似的组合：

- 受浅层颗粒流与局部惯性思想启发的**自定义深度平均高度—面速度格式**：保存高度和 x/y 网格面速度，按自由表面坡度对面速度施加局部重力和摩擦更新，再以限幅通量更新高度。代码没有求解通常意义上的深度积分矢量动量守恒方程，也没有实现 Savage–Hutter 或文献局部惯性模型的完整通量、压力项及边界条件；不应直接称为 Savage–Hutter 模型或标准局部惯性模型；
- 面速度标量更新、库仑回退映射、`±0.25` 通量限制、`bed_damping` 经验阻尼，为项目自行设计；
- 斗内三维体素填充与体积交换为项目自行实现，[bucket.hpp](../src/grain_excavator_sim/src/bucket.hpp) 与 [memory.md](../memory.md) 提到参考了 DTT 的 `bucket_profile_fill_kernel` 思路（工程代码，不是论文）；
- [plate.hpp](../src/grain_excavator_sim/src/bulk/plate.hpp) 中的 `(sqrt(1+μ²)+μ)²` 是经典 Rankine 被动土压力系数，文档没有给出出处；
- 卸料颗粒的抛体运动、视觉网格和点云编码均为项目自有实现。

另外，代码中 μ(I) 的公式形式与 Jop 等人相同，但当前实现中的 `I` 是工程替代量：剪切率用单个面速度除以相邻较大料深估算，压力用堆积密度乘重力加速度与料深近似。Jop 等的三维局部本构与 Gray–Edwards、Baker 等的深度平均闭合不是同一层次；本实现只能称为**借用 μ(I) 标量曲线的深度平均近似**，不能称为已实现论文中的二维深度平均 μ(I) 本构。配置中 `solid=1300 kg/m³` 是颗粒实体密度，`density=750 kg/m³` 是堆积密度，两者在压力、惯性数和质量换算中不应混用。

因此，更准确的定位是：**受浅层颗粒流及局部惯性思想启发的自定义高度—面速度格式 + 借用 μ(I) 标量曲线的近似摩擦 + 经验性铲斗体素模型**，理论引用只有 μ(I) 本构一篇。

## 2. 当前模型的主要不足

### 2.1 料床本构与方程（`layer.hpp`）

1. **深度平均导致剪切率粗化**：μ(I) 用面平均速度 `|speed|/depth` 代替局部剪切率，无法描述沿深度的速度剖面；底部、内部和壁面摩擦共用同一组参数，没有独立的壁面摩擦角。
2. **忽略动量对流需要单独验证**：模型求解的是 `du/dt = g·slope − 摩擦` 型方程，缺少 `u·∇u` 与横向动量耦合。弗劳德数衡量惯性与重力的相对尺度，不能单独证明对流项可删；局部加速度与对流加速度的比值还涉及速度、特征长度和非稳态时间尺度。应报告 Fr = U/sqrt(gH) 以及速度、深度和变化时间尺度，并针对目标输出（静止堆形、慢流速度或铲斗载荷）验证忽略项造成的误差。
3. **摩擦投影可能造成方向依赖**：`projection = |slope|/hypot(slope, transverse)` 和横向差分限幅属于经验处理。该设计需要推导和验证，但仅看公式尚不足以证明其必然造成网格方向误差，应作为待量化风险；需用同一径向坡面绕中心旋转 0°、22.5°、45° 的测试比较停止轮廓、质量和角度，现有 DiagonalYield 测试只检验一个对角起滑情形，不能代替方向收敛测试。
4. **只有平底、封闭边界**：不支持船舱倾壁、料斗、闸门、倾斜舱底；单值高度场（2.5D）无法表达悬垂、掏空、竖直切面、拱洞和结构物下方流动。
5. **`bed_damping` 是标定数值阻尼**：配置注释写明它针对本网格和本场景拟合，包含了一阶迎风格式的数值耗散；改变网格分辨率或步长后铺展半径、停止时间会变化，不具备网格收敛性。
6. **质量守恒但动量不守恒**：通量限制 `±0.25 × 供体存量` 只保证质量不越界，截断时面速度不修正，速度场与质量输运脱耦；子步长仅按重力波速选取，不包含实际面速度。

### 2.2 铲斗与料床交互（`transfer.hpp`、`plate.hpp`）

1. **只通过齿尖 28 条带作用**：斗壳、侧板、背面穿过料堆时不推挤颗粒；铲斗回退或侧向运动不能推料；料床网格不知道铲斗占用区域，空间上可与斗内物料重叠。
2. **静止时没有被动土压力**：`plate_drag` 在 `speed == 0` 时返回 0，静止埋在料堆中的铲斗没有静态侧压力。
3. **切削物理高度简化**：采用竖直挡板被动土压力加经验速度平方项，忽略铲斗倾角、有限料堆、前缘堆积楔体、斗齿和齿隙；装斗条件 `pin.linear()(2,0) < .65` 是经验阈值；单步移除量受网格尺寸限制。
4. **没有动量反作用**：`admit` 填入物料时颗粒没有初速度，加速颗粒的动量没有反作用力/力矩；卸料颗粒也没有反冲；斗内载荷仅以瞬时质心重力施加，没有物料惯性张量和晃动模型。

### 2.3 斗腔模型（`Cavity`）

1. **无压力求解**：只按重力在斗坐标轴的分量和相邻填充率差交换体积，无法表达拱塞、架桥、压实、堵塞和非局部力链。文档已承认未求解完整三维压力场和剪切应力积分。
2. **驱动力系数人为设定**：横向面纯靠 `0.75 × Δfill > mu_static` 起滑。`jump` 是相邻体素的填充率差，不是带长度单位归一化的自由表面坡度；`drive` 还包含重力在斗体坐标轴上的投影，且 `0.75` 是经验系数，因此不能把 `mu_static / 0.75 ≈ 0.62` 直接换算成约 32° 的自由表面临界坡角。应通过不同斗姿、网格、填充率场和面顺序的受控测试，测量斗内料面停止形态。
3. **装斗入口不物理**：`inlet_` 把通道内全部体素按高度排序，`admit` 从最低体素向上填充，物料被直接填入斗内最低可用体素而不是从斗口弦线进入；料面呈水平层状，没有安息角坡面，质心偏低。
4. **卸料速度是经验公式**：只使用静态重力在斗坐标轴上的投影，没有把铲斗加速度和回转离心加速度并入等效重力；快速回转、突然制动时的抛洒方向与流量会偏离实际。
5. **网格硬编码且粗糙**：`grid[24][14][lanes]` 和偏移针对当前 ZX200 斗型写死；体素各向异性（`dx=5 cm`、`dy≈9.8 cm`）；斗型是二维轮廓均匀拉伸，没有五个斗齿间隙、斗唇曲率和侧板收缩。
6. **面循环顺序相关**：就地更新的 Gauss–Seidel 遍历使结果依赖 `faces_` 顺序，不严格对称。

### 2.4 离散落料（`transfer.hpp`）

- 空中物料是质心点，按纯重力抛体运动，没有空气阻力、颗粒碰撞、与运动铲斗的碰撞检测。
- 落地时只比较 `z <= bed.h[k]`，把体积一次性加到单个料床网格，不传递动量，也没有冲击飞溅或局部压实；质量守恒但动量和能量不守恒。
- 对“缓慢流动、无冲击、无飞溅”的工况，这部分可以大幅简化；若卸料仍自由下落，保留纯重力点粒子即可。

### 2.5 参数辨识与验证

- 可测材料参数主要只有堆积密度和安息角；`mu_fast=0.78`、`i0=0.30` 是固定假设，`bed_damping=8` 针对单一卸料试验和固定网格拟合，可辨识性弱。
- 25° 只能作为当前模型的静止坡角目标，不能单独辨识其余流变参数。当前以 `mu_static = tan(25°)` 建立库仑起滑阈值，并通过特定网格接料试验将阻尼调到 8 s⁻¹；它复现了特定计算流程中的目标坡角，不等于测得真实粮食的材料摩擦系数或动态流动参数。参数还会受粮种、粒形、含水率、堆积方法、边界和试验尺度影响；建议将 25° 和 8 s⁻¹ 分别标为输入目标和数值拟合值，并记录试验方法及离散误差。
- 现有验证主要是料柱塌落（[column.cpp](../src/grain_excavator_sim/src/bulk/column.cpp)）和整机作业脚本，缺少对切削阻力、每斗质量、料堆轮廓、卸料流率的实验对比。安息角、质量守恒和整机作业测试通过，只覆盖有限的静态阈值、质量账目和系统集成属性，未验证真实流速、应力、切削力或物料轮廓。

## 3. 适用条件收窄：粮食料堆、缓慢流动、无冲击、无飞溅

### 3.1 物理区间

- 缓慢流动对应低弗劳德数、低惯性数：\(I = \dot\gamma d / \sqrt{p/\rho_s} \ll 1\)，大致处于 \(10^{-3} \sim 10^{-1}\) 的准静态—密集慢流区间。低 Fr 只是必要线索，不能单独证明对流项可删；应报告 Fr、速度、深度和变化时间尺度，并针对目标输出验证忽略项造成的误差。
- 无冲击、无飞溅意味着可以忽略颗粒碰撞和落地冲击对后续运动的反馈，不需要稀疏/气态颗粒流、动理学理论、高速碰撞、溅射模型、跨全相态的高速 MPM，以及复杂抛体碰撞检测。但当前 `transfer.hpp` 仍让离斗物料在重力下落后落地，只是没有解析碰撞、冲量、压实和飞溅；因此卸料并非没有自由落体或落地冲击，而是采用“质点重力轨迹 + 落地体积沉积”的未验证简化。
- 在该区间内，局部 μ(I) 的主要问题不是惯性项，而是 \(I \to 0\) 时局部模型预测无蠕变、无拱塞、无尺寸效应；可能需要的补充是准静态本构、非局部效应、摩擦起滑阈值和停积滞回，是否需要以及效果需用本项目验证确认。
- 若卸料时颗粒仍从斗口自由落下，只需保留简单重力下落；若完全不涉及自由落体，可直接使用准静态转移模型。

### 3.2 可以排除的方向

| 方向 | 排除原因 |
| --- | --- |
| 高速深度平均 μ(I)、浅水流冲击/水跃模型 | 无冲击、低 Froude，对流项和高速效应不是主要矛盾 |
| 全相态 MPM（Dunatunga & Kamrin 2015） | 覆盖气态、冲击和飞溅，计算代价大 |
| 动理学理论、颗粒气体模型 | 只适用于稀疏高速流 |
| 高速弹道、飞溅、碰撞模型 | 条件明确排除 |
| 全尺寸 FE-DEM（Svanberg 2021） | 仅适合作为离线实验对标，不适合在线模型 |

## 4. 缩小范围后的文献综述

### 4.1 准静态与慢速本构：非局部颗粒流度

局部 μ(I) 在 \(I \ll 1\) 时无法描述蠕变、剪切带宽度和尺寸效应；非局部颗粒流度（Nonlocal Granular Fluidity, NGF）引入“颗粒流度”场和梯度项，是有相关证据的候选补充，但不能被承诺为能解决拱塞。静态拱塞、力链、斗齿间隙和壁面架桥还需要适当的边界及静态应力处理；粮食颗粒形状与非单分散性也超出简单颗粒标定可直接外推的范围。

| 文献 | 内容与适用性 |
| --- | --- |
| [Henann & Kamrin, *PNAS* 110 (2013)](https://pmc.ncbi.nlm.nih.gov/articles/PMC3637726/) | 原始尺寸相关连续介质模型，描述准静态到惯性流态过渡、壁面边界层 |
| [Kamrin, *Frontiers in Physics* 7 (2019)](https://www.frontiersin.org/journals/physics/articles/10.3389/fphy.2019.00116/full) | 非局部现象与模型综述 |
| [Kamrin & Henann, *Annu. Rev. Fluid Mech.* (2024)](https://www.annualreviews.org/content/journals/10.1146/annurev-fluid-121021-022045) | 密集颗粒介质建模进展综述，讨论 μ(I) 适用范围 |
| [Continuum modeling of mechanically-induced creep in dense granular materials (arXiv:1408.3884)](https://arxiv.org/html/1408.3884v1) | 针对准静态蠕变，描述低惯性数下局部模型失效的流动 |
| [Nonlocal continuum modelling of steady dense granular heap flows (JFM)](https://www.cambridge.org/core/journals/journal-of-fluid-mechanics/article/nonlocal-continuum-modelling-of-steady-dense-granular-heap-flows/58405DF1A57E7F664D94E4396FABE761) | 直接对应料堆自由表面慢流 |
| [Nonlocal continuum modeling of dense granular flow in a split-bottom cell (PRE 2020)](https://link.aps.org/doi/10.1103/PhysRevE.102.022908) | 非局部模型的剪切带与尺寸效应验证 |
| [A second-order non-local model for granular flows (Frontiers 2023)](https://www.frontiersin.org/journals/physics/articles/10.3389/fphy.2023.1092233/full) | 二阶非局部模型，覆盖准静态到惯性区间 |

适用性：NGF 对慢流蠕变、剪切带和粒径尺度效应有相关证据，但静态拱塞、力链、斗齿间隙和壁面架桥还需要适当的边界及静态应力处理，能否改善本项目堵塞现象需验证。粮食颗粒形状与非单分散性也超出简单颗粒标定可直接外推的范围；NGF 属于三维隐式 PDE，适合作为离线高精度模型或为二维模型提供闭合关系。

### 4.2 深度平均慢流：阈值、压力修正与滞回

若保留当前二维高度—面速度架构和实时性，需要先确认目标输出（静止堆形、慢流速度或铲斗载荷）及忽略对流项、摩擦投影等近似带来的误差；低 Fr 不能单独作为接受这些近似的依据。主要缺口是摩擦闭合、起滑阈值和停积滞回，且摩擦滞回与床压修正是不同问题，不能混为一项。

| 文献 | 内容与适用性 |
| --- | --- |
| [Gray & Edwards, *J. Fluid Mech.* 755 (2014)](https://www.researchgate.net/publication/266110958_A_depth-averaged_mI-rheology_for_shallow_granular_free-surface_flows) | 从 μ(I) 严格推导一维深度平均方程，给出基底摩擦闭合与正则化粘性项 |
| [Baker, Barker & Gray, *J. Fluid Mech.* 787 (2016)](https://www.cambridge.org/core/journals/journal-of-fluid-mechanics/article/twodimensional-depthaveraged-itmui-rheology-for-dense-granular-avalanches/97ED3AE755CD5B9F7BD941872E50868E) | 二维深度平均 μ(I)，张量形式深度积分粘性应力，处理跨坡动量与各向异性 |
| [Bouchut, Delgado-Sánchez, Fernández-Nieto, Mangeney & Narbona-Reina, *Applied Mathematical Modelling* (2022)](https://doi.org/10.1016/j.apm.2022.01.034) | 针对特定深度平均模型的起停阈值问题提出床压修正，并讨论其适用局限；远离起动和停止阶段并非精确 |
| [Frictional hysteresis and particle deposition in granular free-surface flows (JFM)](https://www.cambridge.org/core/journals/journal-of-fluid-mechanics/article/frictional-hysteresis-and-particle-deposition-in-granular-freesurface-flows/48758AE4E4BE2C41458F240451158274) | 慢流停积、摩擦滞回和堆积厚度，直接关系粮堆静止坡面 |
| [Hassine 综述 (arXiv:1303.2838)](https://arxiv.org/pdf/1303.2838) | Savage–Hutter 与 μ(I) 深度平均模型的假设对比 |

适用性：深度平均 μ(I) 模型不是可直接替换 `layer.hpp` 中 `projection` 一行的系数。Gray–Edwards、Baker 等模型依赖深度平均动量方程、压力与速度剖面假设，以及满足客观性的二维深度积分黏性应力；若采用，需要改变状态量和方程、构造二维应力散度项、给出边界条件、稳定时间积分并做验证。`h_stop` 与起动/停积关系来自特定粗糙倾斜槽流动条件，不等于水平船舱自由料堆的通用开关规则；床压修正也有其适用局限。应先在本项目的水平面静止、加料、停料及微扰实验中确认具体误差，再选择模型。

### 4.3 准静态铲斗—粮堆相互作用

| 文献 | 内容与适用性 |
| --- | --- |
| [Coetzee, Basson & Vermeer, *Journal of Terramechanics* 44(2), 177–186 (2007)](https://www.sciencedirect.com/science/article/abs/pii/S0022489806000565) | 二维平面应变玉米颗粒铲斗填充的 MPM、DEM 与试验对比；非极性 MPM 在该设置下对铲斗力预测较好。可作为二维铲斗载荷验证方法和参考数据来源，但需核对原文几何、材料和单位，不能直接外推至本项目三维 ZX200 船舱粮食，也不提供可直接转用的切削系数 |
| [Klár et al., *ACM Trans. Graph.* (2016), Drucker-Prager Elastoplasticity for Sand Animation](https://math.ucdavis.edu/~jteran/papers/KGPSJT16.pdf) | MPM + Drucker–Prager 弹塑性，适合准静态颗粒堆积、接触和大变形 |
| [A Semi-Implicit Material Point Method for continuum granular flow](https://gdaviet.fr/files/mpm/mpmGranular.pdf) | 半隐式 MPM，稳定性好，适合自由表面慢流 |
| [Formulation and Application of a Quasi-Static Material Point Method](https://www.researchgate.net/publication/279381970_Formulation_and_Application_of_a_Quasi-Static_Material_Point_Method) | 准静态 MPM 公式，适合缓慢加载和贯入 |
| [A critical state μ(I)-rheology model for cohesive granular flows (ETH)](https://www.research-collection.ethz.ch/server/api/core/bitstreams/c6500d76-2e43-4d95-8977-8155ded1d3e9/content) | 含水率或黏聚显著时的临界状态 μ(I) 扩展 |
| [Nonlocal Drucker–Prager plasticity in a coupled Eulerian formulation](https://www.sciencedirect.com/science/article/pii/S0045782526008819) | 非局部 Drucker–Prager，处理准静态剪切带 |

## 5. 修改建议

### 5.1 总体策略

1. **暂缓直接引入 NGF、深度平均张量应力或 MPM**：先补齐低成本且能判断误差来源的验证基线，再决定是否需要更复杂的闭合。
2. **确认目标输出后再决定是否保留当前二维架构**：在确认目标输出为慢流堆形、速度或铲斗载荷且经基准验证后，可保留二维高度—面速度架构；低 Fr 不能单独作为删除对流项或接受近似摩擦的依据，也不能仅凭低 Fr 就断定不需要全三维。
3. **先定义目标控制方程，再选择闭合**：Baker et al. (2016) 的二维深度平均 μ(I) 是候选，但不能直接替换当前 `projection` 一行；若采用，需要改变状态量和方程、构造二维应力散度项、给出边界条件、稳定时间积分并做验证。
4. **分别处理起滑阈值、床压修正和摩擦滞回**：它们不是同一个问题。先用本项目的水平面静止、加料、停料及微扰实验确认具体误差，再选择模型；`h_stop` 等关系来自特定倾斜槽条件，不能直接当成本项目通用开关规则。
5. **NGF 只作为候选补充**：对慢流蠕变、剪切带和粒径尺度效应有相关证据，但静态拱塞、力链、斗齿间隙和壁面架桥需要额外边界与静态应力处理；能否改善本项目堵塞需验证。
6. **斗内和铲斗相互作用**：Coetzee et al. (2007) 的结果限定在其二维平面应变玉米颗粒试验设置，可作为二维铲斗载荷验证方法和参考数据来源；不能直接外推至本项目三维 ZX200 船舱粮食，也不提供可直接转用的切削系数。若提升物理保真度，改用经标定的准静态 Drucker–Prager MPM 或准静态 FEM/MPM，而不是高速 DEM/FE-DEM。
7. **去掉或降级**：气态/动理学模型、冲击飞溅模型、全相态 MPM、复杂弹道碰撞；卸料若仍自由下落，保留纯重力点粒子即可，但应明确这是忽略碰撞/冲击反馈的未验证简化。
8. **粮食专用标定**：粮食是非球形颗粒，μ(I) 的摩擦参数应通过实测安息角、壁面摩擦角、堆积密度、卸料流率标定；若含水率明显，考虑临界状态 μ(I) 或黏聚修正。

### 5.2 建议的代码改造顺序

| 优先级 | 阶段 | 改动 | 涉及文件与验证 |
| --- | --- | --- | --- |
| P0 | 1 | 写清当前控制方程、每个离散项、守恒量和参数含义；建立网格、时间步与方向敏感性基准（网格间距和 dt 至少各三档；圆锥/方柱旋转 0°、22.5°、45°） | `layer.hpp`、`test_bulk.cpp`；记录质量、坡角、铺展半径和停止时间 |
| P0 | 2 | 量化 25° 参数可复现范围：重复倒料，改变加料时长、初始方式和分辨率，报告均值、方差和拟合区间；区分输入目标与数值拟合值 | 配置 YAML、测试；补充 `mu_fast`、`i0` 来源说明 |
| P1 | 3 | 单独验证 `Cavity`：斗体静置、不同姿态、缓慢卷斗与倾倒，比较料面轮廓、质心、装斗质量和体积守恒；测试打乱面遍历顺序 | `transfer.hpp`；受控测试 |
| P1 | 4 | 单独验证 bucket–bed 接触：规定轨迹切入已知粮堆，比较力、力矩、料堆变化和装斗量；先澄清静止反力是否为需求 | `transfer.hpp`、`plate.hpp`；测力/力矩验证 |
| P1 | 5 | 根据 P0/P1 基准决定是否实现矢量深度平均方程或二维深度平均 μ(I) 闭合；先做离线小算例与现有方法对照 | `layer.hpp`；对照测试 |
| P2 | 6 | 以经标定的 MPM 或 DEM 做离线小规模参考（同一粮种、二维斗型和运动轨迹），再决定实时模型是否需要增加复杂度 | 离线参考模块或工具 |
| P2 | 7 | 建立验证用例：安息角、料柱塌落、粮堆蠕变、铲斗装填力与每斗质量、卸料流率；与 Coetzee et al. (2007) 和实测数据对比 | 测试与 `docs` |

### 5.3 需要补充的验证与标定

- 实测粮食堆积密度、安息角、壁面摩擦角、卸料流率、每斗质量；记录试验方法、边界和尺度；
- 料柱塌落和慢速粮堆蠕变曲线，用于校准非局部/滞回参数；
- 铲斗装填阻力与装斗质量，对照 Coetzee et al. (2007) 的二维连续介质结果，并核对原文几何、材料和单位；
- 对 `plate.hpp` 的 Rankine 近似单独验证净力、力矩和单位装斗量；`speed==0` 返回零只说明当前代码没有静态埋置压力模型，不能由此推导动态挖掘时 Rankine 项正确；
- 质量守恒之外的动量/能量收支记录，用于发现当前通量限制和抛体落料造成的非物理能量变化；
- 明确 `tools/check_bulk.py` 是系统级质量及作业检查，不能代替材料标定。

## 6. 参考文献

1. P. Jop, Y. Forterre, O. Pouliquen, "A constitutive law for dense granular flows", *Nature* 441, 727–730 (2006). [arXiv:cond-mat/0612110](https://arxiv.org/abs/cond-mat/0612110)
2. D. R. Gray, A. N. Edwards, "A depth-averaged μ(I)-rheology for shallow granular free-surface flows", *J. Fluid Mech.* 755, 503–534 (2014).
3. J. L. Baker, T. Barker, J. M. N. T. Gray, "A two-dimensional depth-averaged μ(I)-rheology for dense granular avalanches", *J. Fluid Mech.* 787, 367–395 (2016).
4. D. Henann, K. Kamrin, "A predictive, size-dependent continuum model for dense granular flows", *PNAS* 110, 6730–6735 (2013).
5. K. Kamrin, "Non-locality in Granular Flow: Phenomenology and Modelling Approaches", *Frontiers in Physics* 7, 116 (2019).
6. K. Kamrin, D. Henann, "Advances in Modeling Dense Granular Media", *Annu. Rev. Fluid Mech.* (2024).
7. S. Dunatunga, K. Kamrin, "Continuum modelling and simulation of granular flows through their many phases", *J. Fluid Mech.* 779, 483–513 (2015). [arXiv:1411.5447](https://arxiv.org/abs/1411.5447)
8. C. J. Coetzee, A. H. Basson, P. A. Vermeer, "Discrete and continuum modelling of excavator bucket filling", *Journal of Terramechanics* 44(2), 177–186 (2007).
9. A. Svanberg et al., "Full-scale simulation and validation of bucket filling for a mining rope shovel by using a combined rigid FE-DEM granular material model", *Computational Particle Mechanics* (2021).
10. F. Hassine, "A review of depth-averaged models for dry granular flows: Savage-Hutter and μ(I)-rheology", arXiv:1303.2838.
11. J. Kim, J. Seo, D. Um, D. Lee, "2D soil-bucket simulation using material point method for efficient earthwork modeling", *International Journal of Sustainable Building Technology and Urban Development* 12(3), 251–259 (2021).
12. G. Klár et al., "Drucker-Prager Elastoplasticity for Sand Animation", *ACM Trans. Graph.* (2016).
13. J. Kammholz, L. Blatny, Y. Zhao, T. Pauze, J. Gaume, "A Highly Efficient Depth-Averaged Material Point Method for Geophysical Mass Flows", arXiv:2610.32907 (2026).
14. F. Bouchut, J. M. Delgado-Sánchez, E. D. Fernández-Nieto, A. Mangeney, G. Narbona-Reina, "A bed pressure correction of the friction term for depth-averaged granular flow models", *Applied Mathematical Modelling* (2022). [DOI:10.1016/j.apm.2022.01.034](https://doi.org/10.1016/j.apm.2022.01.034)

## 7. 评审意见采纳记录（2026-12-25）

经逐条核对代码、文档和文献，第 8 节 12 条评审意见均可采纳；已按以下方式修订正文：

| 评审条目 | 结论 | 正文处理 |
| --- | --- | --- |
| 1 不直接称 Savage–Hutter/标准局部惯性模型 | 采纳 | 1.2 节改称自定义高度—面速度格式，并说明缺少完整矢量动量方程 |
| 2 低 Fr 不能单独证明可删对流项 | 采纳 | 2.1、3.1、5.1 节改为带条件的待验证假设，要求报告 Fr 和时间尺度 |
| 3 μ(I) 中 I 是工程替代量 | 采纳 | 1.2 节补充剪切率、压力近似及 `solid`/`density` 区分 |
| 4 25° 不能单独辨识流变参数 | 采纳 | 2.5 节明确 25° 为目标值、8 s⁻¹ 为数值拟合值，并记录试验方法 |
| 5 Baker 等模型不能直接替换 `projection` | 采纳 | 4.2、5.1 节改为先定义控制方程，再选闭合和离散格式 |
| 6 摩擦投影各向异性是待量化风险 | 采纳 | 2.1 节改为待量化风险，并加入 0°/22.5°/45° 旋转测试 |
| 7 斗内 0.62 不能直接换算 32° | 采纳 | 2.3 节删除角度换算，改为受控测试测量料面形态 |
| 8 NGF 不应承诺解决拱塞 | 采纳 | 4.1、5.1 节改为候选补充，明确需额外边界和静态应力处理 |
| 9 滞回与床压修正是不同问题 | 采纳 | 4.2、5.1 节区分两者，并引用 Bouchut et al. (2022) 的适用局限 |
| 10 无冲击与卸料自由落体需区分 | 采纳 | 3.1 节明确卸料仍是质点重力轨迹 + 落地体积沉积的简化 |
| 11 Coetzee 等结果限定其试验 | 采纳 | 4.3、5.1、5.3 节限定为二维平面应变玉米颗粒验证参考 |
| 12 Rankine 公式不等于切削力已验证 | 采纳 | 5.3 节增加净力、力矩和单位装斗量的单独验证要求 |

第 8 节评审原文保留作为记录。

---

## 8. Codex 的建议（2026-12-25）

### 8.1 总体判断

本文找到了当前模型的主要风险，文献选择大体相关，但若干结论写得过于确定。当前程序适合定位为**实时性优先、用于控制与方案验证的定制化 2.5D 连续粮食近似模型**。它尚不能因为采用了 μ(I) 曲线和 25° 安息角，就被称为经过验证的粮食 μ(I) 连续介质模型。安息角、质量守恒和整机作业测试通过，只覆盖有限的静态阈值、质量账目和系统集成属性，未验证真实流速、应力、切削力或物料轮廓。

建议保留“研究方法批判与分阶段改进”的主线，但把**文献原模型、当前离散算法、工程拟合参数、待验证假设**分开陈述。未经推导或数据比对的部分应标为模型假设或待验证项，避免写成所引用论文的结论。

### 8.2 需要修正的理论表述

1. **不要把当前算法直接称为 Savage–Hutter 或标准局部惯性模型。** layer.hpp 保存高度和 x/y 网格面速度，按自由表面坡度对面速度施加局部重力和摩擦更新，再以限幅通量更新高度。代码没有求解通常意义上的深度积分矢量动量守恒方程，也没有实现 Savage–Hutter 或文献局部惯性模型的完整通量、压力项及边界条件。建议称为“受浅层颗粒流及局部惯性思想启发的自定义深度平均高度—面速度格式”。若要使用 Savage–Hutter、局部惯性或深度平均 μ(I) 模型的名称，应先列出所实现的控制方程、闭合和离散对应关系。

2. **低弗劳德数不能单独证明对流项可删。** 弗劳德数衡量惯性与重力的相对尺度，局部加速度与对流加速度的比值还涉及速度、特征长度和非稳态时间尺度。应报告 Fr=U/sqrt(gH) 以及速度、深度和变化时间尺度。即使观察到低 Fr，也应说明目标输出是静止堆形、慢流速度还是铲斗载荷，并针对该输出验证忽略项造成的误差。将“低 Fr，因此对流项和高速效应不重要”改成带条件的假设。

3. **μ(I) 公式形式与 Jop 等人的关系相同，但当前代码中的 I 是工程替代量。** layer.hpp 以单一面速度除以相邻较大料深估算剪切率，并用静水压力近似计算压力。Jop 等的三维局部本构与 Gray–Edwards、Baker 等的深度平均闭合不是同一层次。深度平均文献使用压力、速度剖面和深度积分应力等推导闭合项。建议把当前实现称为“借用 μ(I) 标量曲线的深度平均近似”，不要称为已实现论文中的二维深度平均 μ(I) 本构。还需明确 solid=1300 kg/m³ 是颗粒实体密度，density=750 kg/m³ 是堆积密度，避免混用固相与堆积密度。

4. **25° 只能作为当前模型的静止坡角目标，不能单独辨识其余流变参数。** 当前以 mu_static=tan(25°) 建立库仑起滑阈值，并通过特定网格接料试验将阻尼调到 8 s⁻¹。它复现了特定计算流程中的目标坡角，不等于测得真实粮食的材料摩擦系数或动态流动参数。参数还会受粮种、粒形、含水率、堆积方法、边界和试验尺度影响。建议将 25° 和 8 s⁻¹ 分别标为输入目标和数值拟合值，并记录试验方法及离散误差。

5. **Baker 等二维深度平均 μ(I) 不能直接替换 projection 一行。** 该工作引入满足客观性的二维深度积分黏性应力，依赖深度平均动量方程和特定压力、速度剖面假设。它不是可直接代替当前 face() 摩擦投影的系数。若采用该模型，需要改变状态量及方程、构造二维应力散度项、给出边界条件、稳定时间积分和验证算例。建议将 5.2 阶段 1 改为“先定义目标控制方程，再选取与该方程匹配的闭合和离散格式”。可先实现离线小算例与现有方法对照，避免将论文模型与工程格式拼接后仍称为文献模型。

6. **摩擦投影导致网格各向异性应作为待量化风险，而不是已证实缺陷。** 当前 x/y 面分量分别更新，投影尝试把总坡度摩擦投影到相应方向。该设计需要推导和验证，但仅看公式尚不足以证明其必然造成网格方向误差。建议建立同一径向坡面绕中心旋转 0°、22.5°、45° 的测试，比较停止轮廓、质量和角度，再决定是否重写为矢量屈服更新。现有 DiagonalYield 测试只检验一个对角起滑情形，不能代替方向收敛测试。

7. **斗内阈值 mu_static/0.75≈0.62 不能直接换算成约 32° 的自由表面临界坡角。** transfer.hpp 中 jump 是相邻体素的填充率差，不是带长度单位归一化的自由表面坡度；drive 还包含重力在斗体坐标轴上的投影，且 0.75 是经验系数。因此该比值不是一个经推导的临界坡角。建议删除这项角度结论，改为通过不同斗姿、网格、填充率场和面顺序的受控测试，测量斗内料面停止形态。

8. **非局部颗粒流度模型不应被承诺为能解决拱塞。** NGF 对慢流蠕变、剪切带和粒径尺度效应有相关证据，但静态拱塞、力链、斗齿间隙和壁面架桥还需要适当的边界及静态应力处理。建议把“描述拱塞”改为“可能改善局部模型无法描述的蠕变、剪切带和尺寸效应；能否改善本项目堵塞现象需验证”。粮食颗粒形状与非单分散性也超出简单颗粒标定可直接外推的范围。

9. **摩擦滞回与床压修正是不同问题，且都需谨慎移植。** h_stop 与起动/停积关系来自特定粗糙倾斜槽流动条件，不等于水平船舱自由料堆的通用开关规则。床压修正文献针对特定深度平均模型中起动阈值与自由表面坡度不一致的问题，论文也指出其远离起动和停止阶段并非精确。应先用本项目的水平面静止、加料、停料及微扰实验确认具体误差，再选择模型。

10. **“无冲击、无飞溅”与当前卸料下落模型需要区分。** transfer.hpp 仍让离斗物料在重力下落后落地，只是没有解析碰撞、冲量、压实和飞溅。因此可以忽略冲击细节，但卸料并非没有自由落体或落地冲击。建议把适用范围写成“忽略颗粒碰撞和落地冲击对后续运动的反馈，以质点重力轨迹和落地体积沉积近似卸料”，并明确这是未经冲击试验验证的简化。

11. **Coetzee 等的结果应限定到其试验。** 该研究进行二维平面应变玉米颗粒铲斗填充对比，连续体 MPM、DEM 和试验材料参数有专门标定。非极性 MPM 在该设置下对铲斗力预测较好，不代表它已证明适合本项目三维 ZX200 船舱粮食，也不提供可直接转用的切削系数。建议将其作为二维铲斗载荷验证方法和参考数据来源，核对原文几何、材料和单位后再转用数值。

12. **Rankine 被动土压力公式不等于当前切削力模型已验证。** plate.hpp 使用经典被动系数形式作为近似，并乘速度正则项和惯性项。Rankine 解有墙面、土体和运动状态假设，且被动压力需要边界产生足够位移才能动员。speed==0 返回零只说明当前代码没有静态埋置压力模型，不能由此推导动态挖掘时 Rankine 项正确。应以测力或匹配的 MPM/DEM 工况对比净力、力矩和单位装斗量。

### 8.3 对改进顺序的建议

建议暂缓直接引入 NGF、深度平均张量应力或 MPM，先补齐低成本且能判断误差来源的验证基线。

| 优先级 | 建议工作 | 最低可交付验证 |
| --- | --- | --- |
| P0 | 写清当前控制方程、每个离散项、守恒量和参数含义 | 对照代码逐项列式；明确 speed、坡度、压力、剪切率和通量限幅的单位 |
| P0 | 建立网格、时间步与方向敏感性基准 | 网格间距和 dt 至少各三档；圆锥/方柱旋转测试；记录质量、坡角、铺展半径和停止时间 |
| P0 | 量化 25° 参数可复现范围 | 重复倒料多次，改变加料时长、初始方式和分辨率，报告均值、方差和拟合区间 |
| P1 | 单独验证 Cavity | 斗体静置、不同姿态、缓慢卷斗与倾倒，比较料面轮廓、质心、装斗质量和体积守恒；测试打乱面遍历顺序 |
| P1 | 单独验证 bucket–bed 接触 | 规定轨迹切入已知粮堆，比较力、力矩、料堆变化和装斗量；先澄清静止反力是否为需求 |
| P1 | 决定是否需要更完整深度平均方程 | 若关键指标是二维铺展/横向速度且现有方向误差明显，再实现可验证的矢量深度平均基准 |
| P2 | 以经标定的 MPM 或 DEM 做离线小规模参考 | 对同一粮种、二维斗型和运动轨迹对比，再决定实时模型是否需要增加复杂度 |

文件对应关系如下。

- layer.hpp 定义面速度、重力、屈服、μ(I) 近似、阻尼和守恒通量。
- transfer.hpp 定义入口装料、斗腔交换、空中物料和落地沉积。
- plate.hpp 定义铲板阻力，优先加入独立的速度、切深和材料测试。
- test/test_bulk.cpp 应补网格方向、时间步、网格收敛和斗腔面顺序测试。
- tools/check_bulk.py 是系统级质量及作业检查，不能代替材料标定。
- config/ship_bulk.yaml 中参数应注明来源类别，包括实测、文献、几何或数值拟合。

### 8.4 文献与结论核对入口

- Jop 等原文研究密集干颗粒流的局部三维 μ(I) 本构，给出的是本构而非本项目高度场求解器的数值方法。[Nature 原文](https://www.nature.com/articles/nature04801)
- Gray 与 Edwards 从 μ(I) 关系推导浅层深度平均闭合，包含有效底摩擦与深度积分应力项。[JFM 论文](https://doi.org/10.1017/jfm.2014.450)
- Baker、Barker 与 Gray 给出二维深度平均应力闭合及客观性处理。[JFM 论文](https://doi.org/10.1017/jfm.2015.684)
- Bouchut 等床压修正针对特定深度平均方程的起停阈值问题，并讨论该修正的适用局限。[Applied Mathematical Modelling 论文](https://doi.org/10.1016/j.apm.2022.01.034)
- Coetzee 等比较玉米颗粒二维铲斗填充、平面应变 MPM/DEM 与实验。[论文 DOI](https://doi.org/10.1016/j.jterra.2006.07.001)
- 2024 年综述指出经典 μ(I) 的研究起点是简单形状、近单分散颗粒，非球形和多分散需要额外模型与验证。[Annual Review of Fluid Mechanics](https://doi.org/10.1146/annurev-fluid-121021-022045)

**Codex 的结论**：研究方向整体合理，尤其是识别出准静态误差、铲斗—料床耦合不足和验证缺口。最需要修正的是把“可从文献借鉴”写成“可以直接替换”，以及把低 Fr、安息角匹配和质量守恒扩大解释成模型已物理正确。建议先明确现有模型为定制近似，通过网格、方向、斗腔及测力验证量化误差，再决定是否引入非局部闭合或 MPM。
