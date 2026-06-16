# OpenVINS 动态初始化原理详解

> **参考论文**: Dong-Si, Tue-Cuong, and Anastasios I. Mourikis. *"Estimator initialization in vision-aided inertial navigation with unknown camera-IMU calibration."* IROS 2012.
> **技术报告**: https://pgeneva.com/downloads/reports/tr_init.pdf

---

## 一、概述

动态初始化（Dynamic Initialization）是 OpenVINS 在 v2.6 引入的核心功能，旨在**无需传感器静止**的情况下，从任意运动中恢复系统的初始状态。它分为三个主要阶段：

```
阶段一：IMU 预积分 + 线性系统求解（恢复速度、特征位置、重力方向）
阶段二：Gram-Schmidt 重力对齐（转换到全局坐标系）
阶段三：Ceres 大规模最大似然估计（MLE）优化（精细化所有状态 + 协方差恢复）
```

---

## 二、核心原理：三阶段详解

### 阶段一：线性系统构建与求解

#### 1.1 特征重投影方程

对于某个 3D 特征点 $\mathbf{p}_f$，它在第 $i$ 个相机帧中的归一化观测为：

$$
\mathbf{z}_i = \begin{bmatrix} u \\ v \end{bmatrix} =
\begin{bmatrix} x/z \\ y/z \end{bmatrix}
$$

其中 $\mathbf{p}_f^{C_i} = [x, y, z]^T$ 是特征点在相机坐标系 $C_i$ 下的坐标。

#### 1.2 特征点位置关系

利用相机-IMU 外参将特征点从相机帧转换到 IMU 帧，再通过 IMU 运动模型关联到第一帧 $I_0$：

$$
\mathbf{p}_f^{C_i} = \mathbf{R}_{I \to C} \, \mathbf{R}_{I_0 \to I_i} \,
\left( \mathbf{p}_f^{I_0} - \mathbf{p}_{I_i}^{I_0} \right) + \mathbf{p}_{I}^{C}
$$

#### 1.3 IMU 运动模型代入

将 IMU 运动方程代入 $\mathbf{p}_{I_i}^{I_0}$ 的位置项：

$$
\mathbf{p}_{I_i}^{I_0} = \mathbf{v}_{I_0}^{I_0} \Delta t_i -
\frac{1}{2} \mathbf{g}^{I_0} \Delta t_i^2 + \boldsymbol{\alpha}_{I_0 \to I_i}
$$

其中 $\boldsymbol{\alpha}_{I_0 \to I_i}$ 是 IMU 预积分（CPI）得到的位置增量，$\Delta t_i$ 是时间差。

#### 1.4 构建线性方程

将上述关系代入重投影方程，并利用归一化观测的叉乘性质 $\mathbf{z}_i \times \mathbf{p}_f^{C_i} = \mathbf{0}$，得到关于特征点位置的线性约束：

$$
\mathbf{H}_{\text{proj}} \, \mathbf{R}_{I \to C} \, \mathbf{R}_{I_0 \to I_i} \,
\left( \mathbf{p}_f^{I_0} - \mathbf{v}_{I_0}^{I_0} \Delta t_i +
\frac{1}{2} \mathbf{g}^{I_0} \Delta t_i^2 - \boldsymbol{\alpha}_{I_0 \to I_i} \right) = \mathbf{0}
$$

展开后得到线性系统：

$$
\mathbf{H}_i \, \mathbf{x} = \mathbf{b}_i
$$

其中状态向量 $\mathbf{x}$ 包含所有特征点位置、速度和重力方向：

$$
\mathbf{x} = [\underbrace{\mathbf{p}_{f_1}^{I_0}, \dots, \mathbf{p}_{f_N}^{I_0}}_{\text{特征位置(3N)}}, \;
\underbrace{\mathbf{v}_{I_0}^{I_0}}_{\text{速度(3)}}, \;
\underbrace{\mathbf{g}^{I_0}}_{\text{重力(3)}}]^T
$$

系统维度：$\text{dim} = 3N + 6$。

#### 1.5 带重力约束的最小二乘求解

直接求解线性系统无法保证 $\|\mathbf{g}\| = 9.81$，因此使用 **Dong-Si 约束求解**方法：

1. 将状态分解为 $\mathbf{x} = [\mathbf{x}_1^T, \mathbf{g}^T]^T$，$\mathbf{x}_1$ 是特征和速度
2. 分块求解，将 $\mathbf{x}_1$ 表示为 $\mathbf{g}$ 的函数
3. 代入重力约束 $\|\mathbf{g}\|^2 = g^2$ 得到关于特征值 $\lambda$ 的 6 次多项式
4. 解其特征值问题，找到满足重力大小的最小实特征值
5. 恢复完整的 $\mathbf{x}$

```
[ A1 | A2 ] [ x1 ] = [ b ]
            [ g  ]

消去 x1：
  x1 = A1⁻¹(b - A2·g)
  
代入约束：
  g^T · D · g - 2·d·g + b^T·(I - A1·A1⁻¹)·b = 0
  满足 ||g|| = 9.81

→ 转化为 6 次多项式求 λ，选择使 ||g|| 最接近 9.81 的实根
```

---

### 阶段二：Gram-Schmidt 重力对齐

求解得到重力在 $I_0$ 帧中的方向 $\mathbf{g}^{I_0}$ 后，需要将其对齐到全局坐标系 $G$（约定重力沿 -Z 方向）。

使用 **Gram-Schmidt 正交化**过程构造旋转矩阵 $\mathbf{R}_{G \to I_0}$：

```
1. z_axis = g^{I_0} / ||g^{I_0}||      // 重力方向为局部 z 轴
2. x_axis = z_axis × e                 // 选择与 z 轴正交的方向（e 选 [1,0,0] 或 [0,1,0] 中与 z 轴交角较大的）
3. y_axis = z_axis × x_axis            // 叉乘得到 y 轴
4. R_GtoI0 = [x_axis, y_axis, z_axis]  // 组成旋转矩阵
```

然后将所有状态从 $I_0$ 变换到全局 $G$：

- 姿态：$\mathbf{q}_{G \to I_i} = \mathbf{q}_{I_0 \to I_i} \otimes \mathbf{q}_{G \to I_0}$
- 位置：$\mathbf{p}_{I_i}^G = \mathbf{R}_{G \to I_0}^T \, \mathbf{p}_{I_i}^{I_0}$
- 速度：$\mathbf{v}_{I_i}^G = \mathbf{R}_{G \to I_0}^T \, \mathbf{v}_{I_i}^{I_0}$
- 特征：$\mathbf{p}_f^G = \mathbf{R}_{G \to I_0}^T \, \mathbf{p}_f^{I_0}$

---

### 阶段三：Ceres MLE 批量优化

以阶段一/二的解作为初值，构建大规模因子图进行非线性优化。

#### 3.1 状态变量

| 变量 | 维度 | 数量 | 说明 |
|------|------|------|------|
| $\mathbf{q}_{G \to I_i}$ | 4 | $M$ | 每一位姿的四元数 |
| $\mathbf{p}_{I_i}^G$ | 3 | $M$ | 每一位姿的位置 |
| $\mathbf{v}_{I_i}^G$ | 3 | $M$ | 每一位姿的速度 |
| $\mathbf{b}_g$ | 3 | $M$ | 陀螺仪偏置 |
| $\mathbf{b}_a$ | 3 | $M$ | 加速度计偏置 |
| $\mathbf{p}_f^G$ | 3 | $N$ | 特征点位置 |
| $\mathbf{q}_{I \to C}$ | 4 | $K$ | 相机-IMU 外参旋转 |
| $\mathbf{p}_I^C$ | 3 | $K$ | 相机-IMU 外参平移 |
| 相机内参 | 8 | $K$ | 焦距、主点、畸变 |

其中 $M$ = 滑窗中的位姿数，$N$ = 特征数，$K$ = 相机数。

#### 3.2 因子类型

```
                    ┌─────────────┐
                    │  先验因子     │ ← 固定第一帧位姿 + 偏置先验
                    └──────┬──────┘
                           │
        ┌──────────────────┼──────────────────┐
        │                  │                  │
   ┌────▼────┐       ┌────▼────┐       ┌────▼────┐
   │  IMU CPI│ ◄──── │  Pose_i │ ────► │  IMU CPI│
   │ 因子    │       │ 状态    │       │ 因子    │
   └─────────┘       └────┬────┘       └─────────┘
                          │
                   ┌──────▼──────┐
                   │ 重投影因子   │ ◄── 每个特征在每个帧中的观测
                   │ (Ceres)     │
                   └──────┬──────┘
                          │
                   ┌──────▼──────┐
                   │ 外参先验因子 │ ◌── 相机外参（可选优化）
                   └─────────────┘
```

**IMU CPI 因子**（`Factor_ImuCPIv1`）：
- 连接相邻两个位姿 $I_k$ 和 $I_{k+1}$
- 残差基于 CPI 预积分的 $\alpha, \beta, \mathbf{q}$ 与状态预测值的差值

**重投影因子**（`Factor_ImageReprojCalib`）：
- 连接位姿、特征、相机外参和内参
- 残差为像素观测值与投影值的差值
- 使用 Cauchy 鲁棒核函数降低异常值影响

**先验因子**（`Factor_GenericPrior`）：
- 固定第一帧的姿态（4-DoF，yaw 和位置不可观）
- 陀螺仪偏置和加速度计偏置的弱先验

#### 3.3 优化配置

| 参数 | 值 | 说明 |
|------|----|------|
| 线性求解器 | `DENSE_SCHUR` | 舒尔补消去特征点后为稠密问题 |
| 信赖域策略 | `DOGLEG` | 比 LM 更适合初始化阶段的较大残差 |
| 最大迭代 | 可配置 | 默认约 50-100 次 |
| 最大时间 | 可配置 | 避免耗时过长 |
| 线程数 | 可配置 | 并行计算 |

#### 3.4 协方差恢复

Ceres 优化完成后，使用 `ceres::Covariance` 工具恢复 IMU 状态（15-DOF）的协方差矩阵：

$$
\text{cov} = \begin{bmatrix}
\mathbf{P}_{qq} & \mathbf{P}_{qp} & \mathbf{P}_{qv} & \mathbf{P}_{qbg} & \mathbf{P}_{qba} \\
& \mathbf{P}_{pp} & \mathbf{P}_{pv} & \mathbf{P}_{pbg} & \mathbf{P}_{pba} \\
& & \mathbf{P}_{vv} & \mathbf{P}_{vbg} & \mathbf{P}_{vba} \\
& & & \mathbf{P}_{bgbg} & \mathbf{P}_{bgba} \\
& & & & \mathbf{P}_{baba}
\end{bmatrix}
$$

然后在对角块上乘以膨胀系数（inflation factors）增加不确定性，使滤波器后续能正确收敛。

---

## 三、关键参数与配置

参数定义在 `InertialInitializerOptions.h` 中：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `init_window_time` | 3.0 (s) | 初始化时间窗口 |
| `init_max_features` | 300 | 最大特征数 |
| `init_dyn_num_pose` | 10 | 滑窗中的最少位姿数 |
| `init_dyn_min_deg` | 10 (°) | 最小旋转角度（确保有激励） |
| `init_dyn_bias_g` | [0,0,0] | 角速度偏置初始猜测 |
| `init_dyn_bias_a` | [0,0,0] | 加速度计偏置初始猜测 |
| `init_dyn_mle_max_iter` | 50 | Ceres 最大迭代次数 |
| `init_dyn_mle_max_time` | 1.0 (s) | Ceres 最大求解时间 |
| `init_dyn_mle_opt_calib` | false | 是否优化标定参数 |
| `init_dyn_inflation_*` | 4.0~5.0 | 协方差膨胀系数 |

---

## 四、关键算法细节

### 4.1 CPI（Continuous Preintegration）

CPI 是 IMU 预积分的连续时间版本，对 IMU 测量进行积分，获得两帧之间的相对运动增量：

$$
\boldsymbol{\alpha}_{I_k \to I_{k+1}} = \iint \left( \mathbf{R}(t) \cdot (\mathbf{a}_m - \mathbf{b}_a) + \mathbf{g} \right) dt^2
$$
$$
\boldsymbol{\beta}_{I_k \to I_{k+1}} = \int \left( \mathbf{R}(t) \cdot (\mathbf{a}_m - \mathbf{b}_a) + \mathbf{g} \right) dt
$$
$$
\mathbf{q}_{I_k \to I_{k+1}} = \int \frac{1}{2} \boldsymbol{\Omega}(\boldsymbol{\omega}_m - \mathbf{b}_g) \, \mathbf{q} \, dt
$$

CPI 的优势在于**线性化点分离**：先使用猜测的偏置进行积分，然后在优化中通过雅可比更新结果，无需重新积分。

### 4.2 偏置处理

初始化中**不优化偏置**，原因：

1. 启动时偏置通常接近零或已知（来自标定文件）
2. 偏置与速度/重力在短时间内高度耦合，难以独立估计
3. 滤波器运行后能快速收敛偏置

### 4.3 特征有效性检查

```
对每个特征：
├── 观测数 < min_threshold → 跳过
├── 在相机后面 (z < 0) → 跳过
└── 通过 → 加入优化
```

### 4.4 不可观方向处理

第一帧的姿态中的**yaw 角和全局位置**在 VIO 系统中不可观。优化中：
- 使用 4-DoF 先验固定第一帧（仅约束 yaw 和位置）
- 允许 pitch 和 roll 自由调整（由重力方向确定）

---

## 五、代码结构对应

```
DynamicInitializer::initialize()
│
├── [1] 数据准备
│   ├── 确定时间窗口 [oldest_time, newest_cam_time]
│   ├── 清理过旧的特征和 IMU 数据
│   ├── 拷贝特征数据库（异步安全）
│   └── 验证最小特征数和 IMU 读数
│
├── [2] 特征筛选与位姿选取
│   ├── 按时间窗口过滤特征观测
│   ├── 选取均匀分布的相机位姿（init_dyn_num_pose 个）
│   └── 计算有效特征数
│
├── [3] 运动充分性检查
│   ├── 计算角速度积分总量（需 > init_dyn_min_deg 度）
│   └── 检查平均加速度大小
│
├── [4] CPI 预积分
│   ├── 从 I0 到每个 Ii 的 CPI（用于线性系统）
│   └── 相邻帧间的 CPI（用于 MLE 因子）
│
├── [5] 线性系统构建与求解 ← 核心
│   ├── 特征重投影 → 构造 A 矩阵和 b 向量
│   ├── Dong-Si 约束重力求解
│   │   ├── Schur 补消去特征/速度
│   │   ├── 构建 6 次多项式 → 特征值分解
│   │   ├── 选择最优实特征值恢复重力
│   │   └── 恢复完整状态 [特征, 速度, 重力]
│   ├── 检查重力收敛 (||g|| ≈ 9.81)
│   └── 重建位姿和特征初值
│
├── [6] 重力对齐
│   └── Gram-Schmidt → 转换到全局坐标系
│
├── [7] Ceres MLE 优化 ← 精细优化
│   ├── 添加状态变量（位姿、速度、偏置、特征、标定）
│   ├── 添加 IMU CPI 因子（相邻帧间）
│   ├── 添加重投影因子（特征观测）
│   ├── 添加先验因子（第一帧固定）
│   ├── 设置 Ceres Solver (DENSE_SCHUR + DOGLEG)
│   ├── 执行优化
│   └── 恢复协方差矩阵
│
└── [8] 输出
    ├── IMU 状态（最新时刻）
    ├── 位姿滑窗（所有时间）
    ├── SLAM 特征（3D 全局位置）
    └── 协方差矩阵
```

---

## 六、与静态初始化的比较

| 特性 | 动态初始化 | 静态初始化 |
|------|-----------|-----------|
| 适用场景 | 任意运动 | 传感器静止 |
| 初始化时间 | 3+ 秒 | 1-2 秒 |
| 算法复杂度 | 高（CPI + 线性系统 + Ceres BA） | 低（加速度计平均 + 视差检测） |
| 恢复状态 | 完整 15-DOF + 特征 3D 位置 | 陀螺仪偏置 + 重力方向 |
| 所需特征 | 多（≥8 个有效特征） | 少 |
| 精度 | 高（MLE 优化后） | 中等 |
| 计算量 | 大（Ceres 迭代求解） | 小 |

---

## 七、论文与参考

1. **核心论文**: Dong-Si, Mourikis. *"Estimator initialization in vision-aided inertial navigation with unknown camera-IMU calibration."* IROS 2012.
   - https://ieeexplore.ieee.org/abstract/document/6386235

2. **技术报告（OpenVINS）**: Patrick Geneva. *"OpenVINS Dynamic Initialization."*
   - https://pgeneva.com/downloads/reports/tr_init.pdf

3. **原始技术报告**: Dong-Si. *"VIO initialization with unknown calibration."* 2011.
   - https://tdongsi.github.io/download/pubs/2011_VIO_Init_TR.pdf

4. **CPI 预积分论文**: Eckenhoff, Geneva, Huang. *"Continuous preintegration theory for graph-based visual-inertial navigation."* 2020.
   - https://ieeexplore.ieee.org/document/9057667

---

*本文分析基于 OpenVINS v2.7.0 源码，生成于 2026-06-16*
