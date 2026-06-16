# OpenVINS 静态初始化原理详解

## 概述

静态初始化（Static Initialization）是 OpenVINS 中**最基础、最鲁棒**的初始化方式，适用于传感器处于**静止状态**的场景。它不依赖 Ceres Solver，纯代数计算，全平台（含 Android）可用。

```
静态初始化流程：
等待静止 → 检测"急动"（jerk）→ 计算姿态 → 输出状态
        或
等待静止 → 视差检测 → 计算姿态 → 输出状态
```

---

## 一、核心原理

### 1.1 物理基础

当传感器静止时，IMU 的测量值只有两个分量：

$$
\mathbf{a}_m = \mathbf{R}_{G \to I} \cdot \mathbf{g}^G + \mathbf{b}_a + \mathbf{n}_a
$$

$$
\boldsymbol{\omega}_m = \mathbf{b}_g + \mathbf{n}_g
$$

其中：
- $\mathbf{a}_m$ — 加速度计测量值
- $\boldsymbol{\omega}_m$ — 陀螺仪测量值
- $\mathbf{R}_{G \to I}$ — 从全局坐标系到 IMU 坐标系的旋转
- $\mathbf{g}^G = [0, 0, g]^T$ — 全局坐标系下的重力向量（沿 Z 轴向下）
- $\mathbf{b}_a$ — 加速度计偏置
- $\mathbf{b}_g$ — 陀螺仪偏置
- $\mathbf{n}_a, \mathbf{n}_g$ — 白噪声

**关键假设**：静止时，加速度计只感受重力，陀螺仪只感受偏置。

### 1.2 算法概要

```
IMU 数据流
    │
    ├── 划分两个时间窗口 [窗口2 | 窗口1 | ←now]
    │      窗口1 = 最近 0.5×init_window_time 秒
    │      窗口2 = 前 0.5×init_window_time 秒
    │
    ├── 计算两个窗口的加速度方差
    │      σ²₁ = var(window1),  σ²₂ = var(window2)
    │
    ├── 静止/急动判定
    │      CASE A (wait_for_jerk=true):
    │          σ²₁ < thresh 且 σ²₂ > thresh → 检测到急动 → 初始化
    │          即：当前在动，之前静止 → 用静止段做初始化
    │      CASE B (wait_for_jerk=false):
    │          σ²₁ < thresh 且 σ²₂ < thresh → 一直静止 → 立即初始化
    │
    ├── 计算姿态
    │      z_axis = a_avg / ||a_avg||        // 重力方向 = 局部 Z 轴
    │      R_GtoI = GramSchmidt(z_axis)       // 构造旋转矩阵
    │
    ├── 计算偏置
    │      bg = ω_avg                         // 陀螺仪偏置 = 角速度均值
    │      ba = a_avg - R_GtoI · g^G          // 加速度计偏置 = 加速度均值 - 重力分量
    │
    └── 输出状态 [q_GtoI, p=0, v=0, bg, ba] + 协方差
```

---

## 二、分步详解

### 2.1 时刻"急动"检测（IMU 加速度方差）

将 IMU 数据划分为两个相邻的时间窗口，各占 `0.5 × init_window_time`：

```
时间轴: |----- 窗口2 -----|----- 窗口1 -----|→ now
        oldest            mid             newest
```

**窗口 1**（最新）：`(newest - 0.5·T, newest]`
**窗口 2**（较早）：`(newest - 1.0·T, newest - 0.5·T]`

计算每个窗口的**样本标准差**：

```cpp
// 窗口均值
a_avg = (1/N) · Σ a_i

// 窗口标准差（L2 范数形式）
σ = sqrt( (1/(N-1)) · Σ ||a_i - a_avg||² )
```

**判定逻辑**（`wait_for_jerk=true` 时）：

```
σ₁ (窗口1) < thresh 且 σ₂ (窗口2) > thresh
    → 过去静止，现在开始运动 → ✅ 检测到急动 → 用窗口2做初始化
        [静止] → [运动]
        ← 窗口2 → ← 窗口1 →
         σ₂ > thresh   σ₁ < thresh    ←now

σ₁ < thresh 且 σ₂ < thresh
    → 一直静止 → ❌ 继续等待急动（wait_for_jerk=true 时）

σ₁ > thresh 且 σ₂ > thresh
    → 一直在运动 → ❌ 不满足初始化条件
```

`wait_for_jerk=false` 时则不需要急动，只用窗口 1 判断是否静止：

```
σ₁ < thresh 且 σ₂ < thresh
    → 一直静止 → ✅ 立即初始化
```

### 2.2 视觉视差检测（特征像素位移）

除了 IMU 方差，还通过**特征点的像素视差**辅助判断运动状态：

```cpp
// 计算两个时间段的平均视差
FeatureHelper::compute_disparity(db, avg_disp0, var_disp0, num_features0, newest_time_allowed);
FeatureHelper::compute_disparity(db, avg_disp1, var_disp1, num_features1, newest_cam_time, newest_time_allowed);
```

**视差定义**：同一特征点在两个时刻的像素坐标之间的欧氏距离：

$$
\text{disp} = \|\mathbf{u}_1 - \mathbf{u}_0\|_2
$$

**判定**：

```cpp
disparity_detected_moving_1to0 = (avg_disp0 > init_max_disparity);  // 窗口1动了？
disparity_detected_moving_2to1 = (avg_disp1 > init_max_disparity);  // 窗口2动了？

has_jerk = (!moving_1to0 && moving_2to1);  // 窗口1静止，窗口2动 = 急动
is_still = (!moving_1to0 && !moving_2to1); // 都静止
```

---

### 2.3 姿态恢复（Gram-Schmidt 正交化）

加速度计均值的方向即为重力方向，也是局部坐标系的 Z 轴：

```cpp
// 重力方向 = 加速度均值归一化
Eigen::Vector3d z_axis = a_avg_2to1 / a_avg_2to1.norm();

// 构造旋转矩阵 R_GtoI（全局→IMU）
InitializerHelper::gram_schmidt(z_axis, Ro);
Eigen::Vector4d q_GtoI = rot_2_quat(Ro);
```

**Gram-Schmidt 过程**：

```
输入: z_axis = gravity / ||gravity||
输出: R_GtoI = [x_axis | y_axis | z_axis]

1. x_axis = z_axis × e      // e = [1,0,0] 或 [0,1,0]（选与 z 轴交角大的）
2. x_axis /= ||x_axis||     // 单位化
3. y_axis = z_axis × x_axis  // 叉乘得到 y 轴
4. y_axis /= ||y_axis||     // 单位化
```

这样构造的旋转矩阵满足：

$$
\mathbf{R}_{G \to I} \cdot \begin{bmatrix}0 \\ 0 \\ g\end{bmatrix} = \mathbf{g}^I
$$

即：把全局重力方向旋转到 IMU 坐标系中观测到的方向。

---

### 2.4 偏置估计

**陀螺仪偏置**：静止时陀螺仪读数均值即为偏置。

$$
\mathbf{b}_g = \bar{\boldsymbol{\omega}}_m
$$

**加速度计偏置**：加速度计读数均值减去重力在其上的投影：

$$
\mathbf{b}_a = \bar{\mathbf{a}}_m - \mathbf{R}_{G \to I} \cdot \mathbf{g}^G
$$

因为静止时 $\mathbf{a}_m = \mathbf{R}_{G \to I} \cdot \mathbf{g}^G + \mathbf{b}_a$，移项即得。

---

### 2.5 协方差设置

初始协方差为对角矩阵，反映了各状态的不确定性：

```cpp
covariance = 对角矩阵 15×15

P_qq = σ²_q · I₃    = (0.02)² · I₃     // 姿态（3-DoF，yaw/pitch/roll）
P_pp = σ²_p · I₃    = (0.05)² · I₃     // 位置
P_vv = σ²_v · I₃    = (0.01)² · I₃     // 速度（静止已知）
P_bg = σ²_bg · I₃   = (0.02)² · I₃    // 陀螺偏置
P_ba = σ²_ba · I₃   = (0.02)² · I₃    // 加速度计偏置
```

注意：**速度协方差**设为很小的值（$\sigma_v=0.01$），因为静态初始化假设速度为零。

---

## 三、完整的初始化调度逻辑

`InertialInitializer::initialize()` 是静态和动态两种初始化器的统一入口，根据条件自动切换：

```
                    InertialInitializer::initialize()
                              │
          ┌───────────────────┴───────────────────┐
          │                                       │
    init_dyn_use = true                      init_dyn_use = false
          │                                       │
          ▼                                       ▼
    ┌──────────────────┐                   ┌──────────────────┐
    │ 视觉视差检测       │                   │ 视觉视差检测       │
    │ compute_disparity │                   │ compute_disparity │
    └────────┬─────────┘                   └────────┬─────────┘
             │                                      │
    ┌────────┴────────┐                      ┌──────┴──────┐
    │ has_jerk?      │                      │ has_jerk?    │
    │ (窗口2动,窗口1静)│                      │              │
    └────────┬────────┘                      └──────┬──────┘
    是↓         ↓否                              ↓是       ↓否
    ┌────┐  ┌──────────┐                    ┌────────┐  ┌────┐
    │静态│  │ 动态初始化 │                    │ 静态初始化│  │失败│
    │初始化│  │(需Ceres) │                    │         │  │   │
    └────┘  └──────────┘                    └────────┘  └────┘
```

**判定表格**：

| `init_dyn_use` | `wait_for_jerk` | `has_jerk` | `is_still` | 行为 |
|:---:|:---:|:---:|:---:|------|
| false | true | ✅ true | — | 静态初始化 |
| false | true | ❌ false | — | 等待急动 |
| false | false | — | ✅ true | 静态初始化（不等待急动） |
| false | false | — | ❌ false | 运动太剧烈，等待 |
| true | — | ✅ true | — | 静态初始化（优先） |
| true | — | ❌ false | ❌ false | 尝试动态初始化 |
| true | — | ❌ false | ✅ true | 静态初始化（免等待） |

**默认配置**（`estimator_config.yaml`）：

```yaml
# 初始化参数
init_window_time: 1.0         # 时间窗口 1 秒
init_imu_thresh: 1.0          # IMU 方差阈值
init_max_disparity: 1.0       # 视差阈值（像素）
init_max_features: 50         # 最大特征数
init_dyn_use: false           # 默认不使用动态初始化
```

---

## 四、与动态初始化的对比

| 特性 | 静态初始化 | 动态初始化 |
|------|-----------|-----------|
| **适用场景** | 传感器静止 | 任意运动 |
| **算法复杂度** | O(n) — 均值 + Gram-Schmidt | O(n³) — SVD + Ceres BA |
| **依赖库** | Eigen3 即可 | 需要 Ceres Solver |
| **平台兼容** | 全平台（含 Android） | 桌面/服务器 |
| **初始化时间** | 1 秒 | 3+ 秒 |
| **恢复状态** | 姿态 + 偏置（6-DoF） | 完整 15-DOF + 特征 3D 位置 |
| **速度恢复** | 设为零（静止假设） | 从运动估计 |
| **位置恢复** | 设为零（原点） | 设为零（原点） |
| **精度** | 偏置精度好，速度/位置需滤波器收敛 | 全部状态精度高 |
| **计算量** | 毫秒级 | 数秒级 |
| **确定性问题** | 闭式解，结果确定 | Ceres 迭代，依赖初值 |
| **代码行数** | 165 行 | 1107 行 |

---

## 五、关键参数说明

| 参数 | 默认值 | 作用 |
|------|--------|------|
| `init_window_time` | 1.0 (s) | 每个时间窗口的长度 |
| `init_imu_thresh` | 1.0 (m/s²) | IMU 加速度方差阈值，低于此值判定为静止 |
| `init_max_disparity` | 1.0 (pixel) | 特征点像素位移阈值，低于此值判定为静止 |
| `init_max_features` | 50 | 用于视差计算的最大特征数 |
| `init_dyn_use` | false | 是否启用动态初始化 |

**`init_imu_thresh` 的物理含义**：静止时加速度计读数理论上只包含重力（恒定值）和噪声。若实测方差低于此阈值，则认为 IMU 是静止的。典型值 0.5~1.0，取决于 IMU 噪声水平。

**`init_max_disparity` 的物理含义**：静止时同一特征点在前后两帧的像素位置应几乎不变。若平均位移低于此阈值，则认为视觉上也是静止的。典型值 0.5~2.0 像素。

---

## 六、与零速更新（ZUPT）的配合

静态初始化与零速更新（Zero Velocity Update）互补工作：

```
无 ZUPT 时：
  静态初始化 (wait_for_jerk=true)
    → 传感器必须从静止启动 → 检测到"静止→运动"的急动 → 初始化
    → 适用于：无人机起飞、手持启动

有 ZUPT 时：
  静态初始化 (wait_for_jerk=false)
    → 传感器可以一直静止 → 立即初始化
    → ZUPT 在运行中持续检测静止并约束状态
    → 适用于：汽车等需要随时静止的场景
```

```cpp
// InertialInitializer::initialize 中
if (params.init_imu_thresh > 0.0) {
    // 有 IMU 阈值 → 使用静态初始化
    return init_static->initialize(timestamp, covariance, order, t_imu, wait_for_jerk);
}
```

---

## 七、局限性

| 局限性 | 原因 | 后果 |
|--------|------|------|
| **不能恢复速度** | 静止假设 $v=0$ | 需滤波器运行后收敛 |
| **不能恢复位置** | 全局位置不可观 | 设为零原点 |
| **偏置精度受限** | 短时间内均值受噪声影响 | 需滤波器逐步精化 |
| **对振动敏感** | 振动导致加速度方差升高 | 可能无法进入静止判定 |
| **Yaw 不可观** | VIO 系统的固有无可观性 | 相对参考系，无绝对航向 |

这些局限性由滤波器运行时自然弥补——EKF 在传播和更新过程中会逐渐收敛速度、位置和偏置到更精确的值。静态初始化只提供一个**"足够好"的起始点**，让滤波器不至于发散。

---

## 八、代码结构对应

```
StaticInitializer::initialize()
│
├── [1] 数据检查
│   ├── imu_data->size() < 2 → return false
│   └── newest - oldest < init_window_time → return false
│
├── [2] 时间窗口划分
│   ├── window_1to0 = (newest - 0.5·T, newest]
│   └── window_2to1 = (newest - 1.0·T, newest - 0.5·T]
│
├── [3] 加速度方差计算
│   ├── a_avg_1to0 = mean(window1)
│   ├── a_var_1to0 = stddev(window1)
│   ├── a_avg_2to1 = mean(window2)
│   └── a_var_2to1 = stddev(window2)
│
├── [4] 状态判定
│   ├── wait_for_jerk=true:
│   │   ├── a_var_1to0 < thresh? → 等待急动
│   │   └── a_var_2to1 > thresh? → 窗口2太活跃，等待
│   └── wait_for_jerk=false:
│       └── a_var_1to0 < thresh && a_var_2to1 < thresh? → 静止则继续
│
├── [5] 姿态恢复
│   ├── z_axis = a_avg_2to1 / ||a_avg_2to1||
│   ├── R_GtoI = gram_schmidt(z_axis)
│   └── q_GtoI = rot_2_quat(R_GtoI)
│
├── [6] 偏置计算
│   ├── bg = ω_avg_2to1
│   └── ba = a_avg_2to1 - R_GtoI · [0,0,g]^T
│
├── [7] 状态赋值
│   ├── imu_state = [q_GtoI(4), p=0(3), v=0(3), bg(3), ba(3)]
│   └── t_imu->set_value(imu_state)
│
└── [8] 协方差设置
    ├── σ_q = 0.02, σ_p = 0.05, σ_v = 0.01
    └── σ_bg = 0.02, σ_ba = 0.02
```

---

## 九、参考

1. **静态初始化论文**: Dong-Si, Mourikis. *"Estimator initialization in vision-aided inertial navigation with unknown camera-IMU calibration."* IROS 2012.
   - 最早提出使用静止时段的 IMU 测量来做系统初始化

2. **OpenVINS 文档**: https://docs.openvins.com/
   - 入门指南中的初始化章节

3. **技术报告**: Patrick Geneva. *"OpenVINS Dynamic Initialization."*
   - https://pgeneva.com/downloads/reports/tr_init.pdf
   - 含静态初始化与动态初始化的对比分析

---

*分析基于 OpenVINS v2.7.0 源码，生成于 2026-06-16*
