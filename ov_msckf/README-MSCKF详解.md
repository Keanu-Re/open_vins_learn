# ov_msckf — MSCKF 主滤波器详解

## 概述

`ov_msckf` 是 OpenVINS 的**核心包**，实现了完整的 MSCKF（多状态约束卡尔曼滤波器）视觉-惯性导航系统。它负责状态管理、IMU 传播、视觉更新、零速检测，以及与 ROS 的接口。

```
ov_msckf
├── core/       ← 系统总控 VioManager
├── state/      ← 状态管理 + IMU 传播 + 协方差操作
├── update/     ← MSCKF / SLAM / 零速 三种更新器
├── ros/        ← ROS 1/2 双版本可视化接口
├── sim/        ← VIO 仿真器
└── utils/      ← 噪声管理器
```

---

## 一、模块详解

### 1.1 系统总控 `core/` — VioManager

`VioManager` 是整个系统的**调度中心**，负责将所有组件串联起来。

#### 核心成员

| 成员 | 类型 | 用途 |
|------|------|------|
| `state` | `shared_ptr<State>` | 滤波器的状态向量和协方差 |
| `propagator` | `shared_ptr<Propagator>` | IMU 传播器 |
| `trackFEATS` | `shared_ptr<TrackBase>` | 稀疏特征跟踪器（KLT 或描述子） |
| `trackARUCO` | `shared_ptr<TrackBase>` | ARUCO 标签跟踪器 |
| `initializer` | `shared_ptr<InertialInitializer>` | 系统初始化器 |
| `updaterMSCKF` | `shared_ptr<UpdaterMSCKF>` | MSCKF 特征更新器 |
| `updaterSLAM` | `shared_ptr<UpdaterSLAM>` | SLAM 特征更新器 |
| `updaterZUPT` | `shared_ptr<UpdaterZeroVelocity>` | 零速检测更新器 |

#### 主循环：`track_image_and_update()`

```
新相机帧到达
    │
    ├── 跟踪特征 (trackFEATS->feed_new_camera())
    ├── 跟踪 ARUCO (trackARUCO->feed_new_camera())
    │
    ├── ZUPT 零速检测
    │   └── 若检测到静止 → 零速更新 → 返回
    │
    ├── 初始化检查
    │   ├── 未初始化 → try_to_initialize()
    │   │   ├── 成功 → 继续
    │   │   └── 失败 → 返回
    │   └── 已初始化 → 继续
    │
    └── do_feature_propagate_update()
```

#### 核心循环：`do_feature_propagate_update()`

```
do_feature_propagate_update()
│
├── [1] IMU 传播 & 状态增广
│   ├── propagator->propagate_and_clone(state, timestamp)
│   │   ├── 积分 IMU 数据到当前时刻
│   │   ├── 更新状态均值（姿态/位置/速度）
│   │   ├── 更新协方差（状态转移矩阵 Φ + 噪声 Q）
│   │   └── 增广新帧为滑窗中的位姿克隆
│   └── 检查滑窗大小（≥5 个克隆才开始更新）
│
├── [2] 特征提取与分类
│   ├── feats_lost  ← 在当前帧中丢失的特征
│   ├── feats_marg  ← 将在最旧帧中被边缘化的特征
│   ├── feats_slam  ← 当前跟踪到的 SLAM 特征
│   └── feats_maxtracks ← 跟踪长度达到上限的特征（可转为 SLAM）
│
├── [3] SLAM 管理
│   ├── 将长跟踪特征提升为 SLAM 特征（延迟初始化）
│   ├── 边缘化跟踪丢失的 SLAM 特征
│   └── 标记连续更新失败的 SLAM 特征
│
├── [4] MSCKF 更新
│   ├── 三角化所有 MSCKF 特征
│   ├── 零空间投影（消除特征位置状态）
│   ├── 测量压缩（降低计算维度）
│   └── EKF 更新（卡尔曼增益 → 状态修正）
│
├── [5] SLAM 更新
│   ├── 现有 SLAM 特征更新（EKF 更新）
│   └── 新 SLAM 特征延迟初始化
│
├── [6] 清理与边缘化
│   ├── 删除已使用的特征
│   ├── 清理过期特征观测
│   └── 边缘化最旧的位姿克隆
│
└── [7] 计时统计输出
```

---

### 1.2 状态管理 `state/` — State

`State` 是整个系统的**状态容器**，包含所有估计变量和协方差矩阵。

#### 状态向量组成

```
State
│
├── _imu  (IMU 状态) ───────── 15-DoF 误差状态
│   ├── q_GtoI (4)  ← 姿态 (JPL 四元数)
│   ├── p_IinG (3)  ← 位置
│   ├── v_IinG (3)  ← 速度
│   ├── b_g    (3)  ← 陀螺仪偏置
│   └── b_a    (3)  ← 加速度计偏置
│
├── _clones_IMU ─────────────── 位姿滑窗（MSCKF 克隆）
│   └── map<timestamp, PoseJPL>  每个克隆含 q + p
│       ├── Clone_0 (t₀)   ← 最旧
│       ├── Clone_1 (t₁)
│       ├── ...
│       └── Clone_N (t_N)  ← 最新
│
├── _features_SLAM ──────────── SLAM 特征
│   └── map<id, Landmark>       在状态中估计 3D 位置
│
├── 在线标定变量
│   ├── _calib_dt_CAMtoIMU  ← 相机-IMU 时间偏移 (1-DoF)
│   ├── _calib_IMUtoCAM     ← 相机外参 (每个相机 6-DoF)
│   ├── _cam_intrinsics     ← 相机内参 (每个相机 8-DoF)
│   ├── _calib_imu_dw       ← 陀螺仪内参 (6-DoF)
│   ├── _calib_imu_da       ← 加速度计内参 (6-DoF)
│   ├── _calib_imu_tg       ← 重力灵敏度 (9-DoF)
│   └── _calib_imu_GYROtoIMU / _calib_imu_ACCtoIMU
│
└── _Cov  ───────────────────── 全协方差矩阵
    └── Eigen::MatrixXd，大小 = 所有变量误差状态维度之和
```

#### 状态可变性（通过 StateOptions 配置）

| 选项 | 默认 | 说明 |
|------|------|------|
| `max_clone_size` | 11 | 滑窗中最大克隆数 |
| `max_slam_features` | 0 | 最大 SLAM 特征数（0=禁用） |
| `max_msckf_in_update` | 100 | 每次更新最多 MSCKF 特征数 |
| `max_aruco_features` | 0 | 最大 ARUCO 特征数 |
| `do_fej` | true | 一阶估计值（FEJ）修正 |
| `do_calib_camera_pose` | false | 是否在线标定相机外参 |
| `do_calib_camera_intrinsics` | false | 是否在线标定相机内参 |
| `do_calib_camera_timeoffset` | false | 是否在线标定时延 |
| `do_calib_imu_intrinsics` | false | 是否在线标定 IMU 内参 |

---

### 1.3 IMU 传播 `state/Propagator`

`Propagator` 负责将状态从上一时刻积分到当前时刻，包括**均值传播**和**协方差传播**。

#### 传播流程

```
Propagator::propagate_and_clone(state, new_time)
│
├── 选择 IMU 数据区间 [state._timestamp, new_time]
├── 对每段 IMU 间隔进行积分
│   │
│   ├── 均值传播（均值更新）
│   │   ├── predict_mean_discrete()  ← 离散欧拉积分
│   │   ├── predict_mean_rk4()       ← RK4 龙格-库塔积分
│   │   └── predict_mean_analytic()  ← 解析积分 (ACI²)
│   │
│   └── 协方差传播（协方差更新）
│       ├── compute_F_and_G_discrete()  ← 离散状态转移矩阵
│       └── compute_F_and_G_analytic()  ← 解析状态转移矩阵 (ACI²)
│           ├── compute_Xi_sum()        ← 计算 Ξ₁~Ξ₄ 积分分量
│           └── 构造 F(Φ) 和 Qd
│
├── StateHelper::EKFPropagation(state, Φ, Qd)
│   └── P_new = Φ·P·Φᵀ + Qd
│
└── StateHelper::augment_clone(state)
    └── 克隆当前 IMU 位姿，加入滑窗
```

#### 三种积分方法

| 方法 | 精度 | 计算量 | 适用场景 |
|------|------|--------|---------|
| 离散（默认） | 中 | 低 | 低速运动、低 IMU 频率 |
| RK4 | 中高 | 中 | 一般场景 |
| 解析 (ACI²) | 高 | 高 | 高速运动、高精度需求 |

#### 传播的连续时间误差状态模型

$$
\dot{\tilde{\mathbf{x}}} = \mathbf{F}_c \tilde{\mathbf{x}} + \mathbf{G}_c \mathbf{n}
$$

其中误差状态包含：
$$
\tilde{\mathbf{x}} = [\tilde{\boldsymbol{\theta}}, \tilde{\mathbf{p}}, \tilde{\mathbf{v}}, \tilde{\mathbf{b}}_g, \tilde{\mathbf{b}}_a]^T
$$

离散化后：
$$
\tilde{\mathbf{x}}_{k+1} = \boldsymbol{\Phi}(t_{k+1}, t_k) \cdot \tilde{\mathbf{x}}_k + \mathbf{n}_d
$$

$$
\mathbf{P}_{k+1} = \boldsymbol{\Phi} \mathbf{P}_k \boldsymbol{\Phi}^T + \mathbf{Q}_d
$$

#### 快速状态传播

`fast_state_propagate()` 提供**缓存的传播**，用于高频输出（如 400Hz IMU 频率下输出 200Hz 里程计）：

```
fast_state_propagate()
├── 检查缓存是否有效
├── 若有效 → 在上一段传播基础上增量积分
└── 若无效 → 从头重新积分
```

---

### 1.4 状态辅助 `state/StateHelper`

`StateHelper` 是整个 EKF 的**协方差操作核心**，所有对状态和协方差的修改都通过此类完成。

#### 核心操作

```
StateHelper (静态类)
│
├── EKFPropagation(state, Φ, Qd)
│   └── P  ← Φ·P·Φᵀ + Qd
│
├── EKFUpdate(state, H, res, R)
│   ├── K  ← P·Hᵀ(H·P·Hᵀ + R)⁻¹
│   ├── dx ← K·res
│   └── P  ← (I - K·H)·P
│
├── marginalize(state, var)
│   └── 从协方差中移除指定变量（Schur 补）
│
├── marginalize_old_clone(state)
│   └── 边缘化最旧位姿克隆
│
├── marginalize_slam(state)
│   └── 边缘化标记为应移除的 SLAM 特征
│
├── augment_clone(state, last_w)
│   └── 克隆当前 IMU 位姿加入滑窗（含时延雅可比）
│
├── clone(state, var)
│   └── 克隆任意变量到协方差末尾
│
├── initialize(state, new_var, H_R, H_L, R, res)
│   └── 延迟初始化新变量（Givens 旋转分离法）
│
└── get_marginal_covariance(state, variables)
    └── 获取指定变量的边缘协方差（用于卡方检验）
```

#### 协方差矩阵结构

```
P  =  [ P_IMU        P_IMU×clone(0)   ...  P_IMU×slam(0)  ...  P_IMU×calib ]
       [ P_clone(0)   P_clone(0)       ...  ...              ...           ]
       [ ...          ...              ...  ...              ...           ]
       [ P_slam(0)    ...              ...  P_slam(0)        ...           ]
       [ P_calib      ...              ...  ...              P_calib       ]
```

协方差大小动态变化，随状态增广/边缘化而扩大/缩小。

---

### 1.5 MSCKF 更新 `update/UpdaterMSCKF`

MSCKF 更新是 MSCKF 算法的核心，通过**不直接在状态中估计特征位置**来保持计算效率。

#### MSCKF 更新流程

```
UpdaterMSCKF::update(state, features)
│
├── 对每个特征
│   │
│   ├── [1] 三角化
│   │   ├── FeatureInitializer::triangulate()
│   │   ├── 使用所有观测通过 DLT 求解 3D 位置
│   │   └── 检查特征是否在相机前方
│   │
│   ├── [2] 计算重投影残差
│   │   ├── 对每帧观测 i:
│   │   │   p_FinG → p_FinCi（特征位置投影到相机帧）
│   │   │   z_i - hat(z)_i = 残差
│   │   │   H_x_i = ∂res/∂x（对状态雅可比）
│   │   │   H_f_i = ∂res/∂p_f（对特征雅可比）
│   │   └── └── 堆叠所有观测
│   │
│   ├── [3] 零空间投影
│   │   ├── 找到 H_f 的左零空间 A
│   │   ├── H' ← Aᵀ · H_x  （消除特征位置状态）
│   │   ├── r' ← Aᵀ · r    （投影后的残差）
│   │   └── 维度: 2M → 2M-3 （M=观测数，消除3-DoF特征）
│   │
│   └── [4] 测量压缩
│       ├── QR 分解 H' = [Q₁ Q₂]·[R 0]ᵀ
│       ├── H_eff ← Q₁ᵀ · H'  （压缩后雅可比）
│       ├── r_eff ← Q₁ᵀ · r'  （压缩后残差）
│       └── 维度: (2M-3) → 残差秩（大幅压缩）
│
├── 合并所有特征 → 堆叠 H_all, r_all
│
├── 卡方检验（剔除异常值）
│   └── 对每个特征: χ² = rᵀ·S⁻¹·r，若 > 阈值则拒
│
├── EKF 更新
│   ├── K = P·H_allᵀ(H_all·P·H_allᵀ + R)⁻¹
│   ├── dx = K·r_all
│   ├── 更新每个状态变量: var.update(dx)
│   └── P = (I - K·H_all)·P
│
└── 标记已使用特征 → 删除
```

#### MSCKF vs SLAM 的关键区别

| 特性 | MSCKF 特征 | SLAM 特征 |
|------|-----------|-----------|
| 状态中估计？ | 否（零空间投影消去） | 是 |
| 计算量 | 低（消去后维度小） | 高（增广状态维度） |
| 信息利用 | 一次性（边缘化后丢弃） | 长期（可多次更新） |
| 适用场景 | 大多数特征 | 少数高质量/长跟踪特征 |

---

### 1.6 SLAM 更新 `update/UpdaterSLAM`

SLAM 更新负责维护在状态中估计的 SLAM 特征。

```
UpdaterSLAM
│
├── update(state, features)
│   ├── 对现有 SLAM 特征：标准 EKF 更新
│   │   ├── 重投影残差计算
│   │   ├── 雅可比计算（含对特征位置的导数）
│   │   ├── 卡方检验
│   │   └── EKF 更新
│   └── 记录更新失败次数（连续失败 → 边缘化）
│
├── delayed_init(state, new_features)
│   ├── 对新 SLAM 特征：延迟初始化
│   ├── StateHelper::initialize()
│   │   ├── 使用 Givens 旋转分离系统
│   │   ├── 求解新特征的位置和协方差
│   │   ├── 卡方检验判定是否接受
│   │   └── 若接受 → 增广到状态和协方差
│   └── 锚点管理（锚定特征表示在最近的位姿上）
│
└── change_anchors(state)
    └── 当锚定帧即将被边缘化时，转移锚点
```

#### 延迟初始化原理

SLAM 特征初始化使用 Givens 旋转将系统分解为已知状态和待初始化状态两部分：

```
[H_R  H_L] [δx] = r + n
           [δf]

Givens 旋转 → H_L 变为上三角 → 直接求解 δf
→ 卡方检验判定质量 → 增广到状态协方差
```

---

### 1.7 零速更新 `update/UpdaterZeroVelocity`

ZUPT 检测传感器静止状态并施加零速度约束。

```
UpdaterZeroVelocity::try_update(state, timestamp)
│
├── IMU 静止检测
│   ├── 计算加速度方差（需低于阈值）
│   ├── 计算角速度方差（需低于阈值）
│   └── 检查当前速度（需低于 max_velocity）
│
├── 视觉静止检测
│   └── 计算特征视差（需低于 max_disparity）
│
├── 若判定为静止
│   ├── 构建零速度虚拟测量
│   │   ├── 残差: v - 0（速度应为零）
│   │   └── 雅可比: ∂v/∂x
│   ├── EKF 更新
│   └── 标记上次更新为 ZUPT
│
└── 若判定为运动 → 返回 false
```

两种模式：
- `zupt_only_at_beginning = true`：仅在系统启动静止时使用，一旦检测到运动后不再使用
- `zupt_only_at_beginning = false`：持续检测，任何静止时段都可执行 ZUPT

---

### 1.8 VIO 仿真器 `sim/Simulator`

完整的仿真环境，用于算法测试和评估。

```
Simulator
│
├── 轨迹生成
│   ├── 从文件加载轨迹（B-spline SE(3)）
│   ├── 任意时间戳插值位姿
│   └── 支持距离阈值跳过后台启动
│
├── IMU 仿真
│   ├── 真值加速度 + 陀螺仪
│   ├── 加噪声 + 偏置
│   └── 可配置频率（默认 400Hz）
│
├── 视觉仿真
│   ├── 随机生成 3D 特征点
│   ├── 透视投影到每个相机帧
│   ├── 加像素噪声
│   └── 可配置频率（默认 10Hz）
│
└── 标定扰动
    ├── 可对内外参添加随机扰动
    └── 模拟实际系统中的标定误差
```

---

### 1.9 ROS 接口 `ros/` — 可视化与通信

```
ROS1Visualizer / ROS2Visualizer
│
├── 订阅
│   ├── /ov_msckf/imu  ← IMU 数据
│   └── /ov_msckf/cam* ← 图像数据
│
├── 发布
│   ├── /ov_msckf/odometry        ← 里程计 (nav_msgs/Odometry)
│   ├── /ov_msckf/path            ← 轨迹路径 (nav_msgs/Path)
│   ├── /ov_msckf/pose            ← 位姿 (geometry_msgs/PoseStamped)
│   ├── /ov_msckf/points_msckf    ← MSCKF 特征点云
│   ├── /ov_msckf/points_slam     ← SLAM 特征点云
│   └── /ov_msckf/transform       ← 坐标系变换 (TF)
│
├── ROSVisualizerHelper (共享逻辑)
│   ├── 图像绘制（跟踪可视化）
│   ├── 路径管理
│   └── 计时统计输出
│
└── ROS 1 特有
    ├── ros1_serial_msckf.cpp  ← 串行离线模式（读 rosbag）
    └── run_subscribe_msckf.cpp ← 在线模式（订阅实时数据）
```

---

## 二、完整的单帧处理流程时序图

```
时间线                            VioManager 中各组件调用
│
│  新相机帧到达
│
├─ track_image_and_update()
│   │
│   ├─ trackFEATS->feed_new_camera()    ← 特征跟踪（~10ms）
│   ├─ trackARUCO->feed_new_camera()    ← ARUCO 检测（~5ms）
│   │
│   ├─ updaterZUPT->try_update()        ← 零速检测
│   │   └─ 若静止 → 返回
│   │
│   ├─ try_to_initialize()              ← 初始化检查
│   │   └─ 若未初始化 → 初始化 → 返回
│   │
│   └─ do_feature_propagate_update()
│       │
│       ├─ [传播] propagator->propagate_and_clone()
│       │   ├─ 积分 IMU 数据                (~2ms)
│       │   ├─ StateHelper::EKFPropagation() (~1ms)
│       │   └─ StateHelper::augment_clone()  (~0.5ms)
│       │
│       ├─ [特征分类] 提取 feats_lost/marg/slam  (~1ms)
│       │
│       ├─ [MSCKF] updaterMSCKF->update()
│       │   ├─ 三角化所有特征                 (~3ms)
│       │   ├─ 零空间投影 + 压缩             (~2ms)
│       │   ├─ 卡方检验                      (~1ms)
│       │   └─ EKF 更新                     (~1ms)
│       │
│       ├─ [SLAM] updaterSLAM->update()
│       │   ├─ 已有特征更新                  (~2ms)
│       │   ├─ 新特征延迟初始化               (~3ms)
│       │   └─ change_anchors()              (~0.5ms)
│       │
│       ├─ [清理] cleanup + marginalize
│       │   ├─ 清理已使用特征                 (~0.5ms)
│       │   └─ StateHelper::marginalize_old_clone() (~1ms)
│       │
│       └─ [输出] 调试信息 + 计时统计
│
│  帧处理完成（总计 ~30-80ms，取决于特征数量）
```

---

## 三、状态维度动态计算

协方差矩阵大小随状态变化动态扩展和收缩。

```
初始状态（初始化后）：IMU(15) + 0 clones + 0 SLAM
  → 协方差 15×15

运行中（10 clones + 20 SLAM 特征 + 在线标定）：
  IMU(15) + clones(10×6) + SLAM(20×3) + cam_extr(6) + cam_intr(8) + dt(1)
  = 15 + 60 + 60 + 15 = 150
  → 协方差 150×150

滑窗满且 SLAM 满时（典型配置）：
  max_clone_size=11, max_slam=50, 2 相机，在线标定全部开启
  → 协方差约 250×250 ~ 300×300
```

---

## 四、关键配置参数

| 参数 | 默认值 | 作用 |
|------|--------|------|
| `max_clone_size` | 11 | 滑窗中最大位姿克隆数 |
| `max_slam_features` | 0 | 最大 SLAM 特征数（0=禁用） |
| `max_msckf_in_update` | 100 | 每次 MSCKF 更新的最大特征数 |
| `max_aruco_features` | 0 | 最大 ARUCO 标签数 |
| `dt_slam_delay` | 2.0s | 初始化后延迟多久开始 SLAM |
| `try_zupt` | false | 是否启用零速更新 |
| `do_fej` | true | 是否使用一阶估计值修正 |
| `do_calib_camera_pose` | false | 是否在线标定相机外参 |
| `do_calib_camera_intrinsics` | false | 是否在线标定相机内参 |
| `do_calib_camera_timeoffset` | false | 是否在线标定相机-IMU 时延 |
| `do_calib_imu_intrinsics` | false | 是否在线标定 IMU 内参 |
| `record_timing_information` | false | 是否记录计时统计 |

---

## 五、入口文件

| 文件 | 用途 |
|------|------|
| `run_subscribe_msckf.cpp` | 在线模式：订阅 ROS topic 实时运行 |
| `ros1_serial_msckf.cpp` | 串行模式：读取 rosbag 离线运行 |
| `run_simulation.cpp` | 仿真模式：使用 Simulator 生成数据 |
| `test_sim_meas.cpp` | 仿真测量测试 |
| `test_sim_repeat.cpp` | 仿真可重复性测试 |

---

## 六、代码规模

| 模块 | 行数 | 占比 |
|------|------|------|
| `src/core/` (VioManager + Options) | ~2,000 | 20% |
| `src/state/` (State + Propagator + StateHelper) | ~2,800 | 28% |
| `src/update/` (MSCKF + SLAM + ZUPT + Helper) | ~2,200 | 22% |
| `src/ros/` (ROS1 + ROS2 Visualizer) | ~2,500 | 25% |
| `src/sim/` (Simulator) | ~600 | 5% |
| **总计** | **~10,000+** | 100% |

---

*分析基于 OpenVINS v2.7.0 源码，生成于 2026-06-16*
