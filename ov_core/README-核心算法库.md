# ov_core — 核心算法库

## 概述

`ov_core` 是 OpenVINS 的**底层算法基础库**，为整个系统提供所有核心算法和数据结构的定义。它是唯一**不依赖 ROS** 也能独立编译的包，其他三个功能包（`ov_init`、`ov_msckf`、`ov_eval`）都直接依赖它。

```
                ┌──────────────────────┐
                │    ov_msckf (主滤波器) │
                │    ov_init (初始化)   │
                │    ov_eval (评估)     │
                └──────────┬───────────┘
                           │ 依赖
                ┌──────────▼───────────┐
                │   ov_core             │
                │   (无 ROS 也可编译)    │
                └──────────────────────┘
```

---

## 六大模块

### 一、类型系统 `src/types/` — 状态向量基类

这是整个 MSCKF 滤波器的**基石**，定义了所有状态变量的抽象基类和实现。

```
Type (抽象基类)
├── size()          ← 误差状态维度
├── set_local_id()  ← 在协方差矩阵中的位置
├── update(dx)      ← 盒加运算（boxplus）更新
├── value() / fej() ← 当前估计值 / 一阶估计值
└── clone()         ← 克隆
    │
    ├── PoseJPL (位姿)    ← 4+3=7 DoF，误差状态 6 DoF
    │   ├── q_GtoI        ← JPL 四元数（全局→IMU）
    │   └── p_IinG        ← 位置
    │
    ├── IMU (IMU 状态)    ← 4+3+3+3+3=16 维，误差状态 15 DoF
    │   ├── q_GtoI        ← 姿态
    │   ├── p_IinG        ← 位置
    │   ├── v_IinG        ← 速度
    │   ├── b_g           ← 陀螺仪偏置
    │   └── b_a           ← 加速度计偏置
    │
    ├── Landmark (路标点) ← 支持 5 种特征表示
    │   ├── GLOBAL_3D          ← 全局 XYZ
    │   ├── GLOBAL_INVDEPTH    ← 全局逆深度
    │   ├── ANCHORED_3D        ← 锚定 XYZ
    │   ├── ANCHORED_INVDEPTH  ← 锚定逆深度
    │   ├── ANCHORED_MSCKF_INVDEPTH  ← 锚定 MSCKF 逆深度
    │   └── ANCHORED_SINGLE_INVDEPTH ← 锚定单逆深度
    │
    └── Vec (向量)      ← 通用向量类型
        └── JPLQuat     ← JPL 四元数运算
```

**设计意图**：通过统一的类型抽象，让滤波器核心代码与具体状态表示解耦——协方差管理、增广、边缘化等操作都在抽象层完成。

---

### 二、视觉跟踪 `src/track/` — 特征提取与帧间匹配

这是视觉前端，负责从图像中提取特征并跨帧跟踪。

```
TrackBase (抽象基类)
│
├── feed_image(cam_id, img, timestamp)  ← 主入口
├── display_active(path)                ← 可视化
└── get_feature_database()              ← 获取跟踪结果
    │
    ├── TrackKLT (KLT 光流法)        ← 最常用
    │   ├── 基于 OpenCV calcOpticalFlowPyrLK
    │   ├── 使用 Shi-Tomasi 角点检测
    │   ├── 支持双目/单目
    │   └── 支持直方图均衡/CLAHE 预处理
    │
    ├── TrackDescriptor (描述子法)   ← 备用
    │   ├── ORB 特征提取 + 描述子匹配
    │   ├── 适合大基线场景
    │   └── 计算量比 KLT 大
    │
    ├── TrackAruco (ARUCO 标签)     ← SLAM 特征
    │   ├── 检测预定义的 ARUCO 二维码
    │   ├── 可做 SLAM 特征（长期稳定）
    │   └── 需要 opencv_contrib
    │
    └── TrackSIM (仿真跟踪)         ← 测试用
        └── 从仿真器中直接读取特征
```

**特征提取策略**（`Grider_FAST.h` / `Grider_GRID.h`）：

```
Grider_GRID ← 图像分网格均匀提取特征
   ├── 将图像划分为 N×N 网格
   ├── 每格提取最多 K 个角点
   └── 保证特征在图像中均匀分布

Grider_FAST ← FAST 角点检测
   ├── 使用 FAST 检测器
   └── 按响应值排序取前 M 个
```

**跟踪工作流**：

```
新图像帧到达
    │
    ├── 图像预处理（直方图均衡 / CLAHE）
    ├── 特征检测（Shi-Tomasi / FAST / ORB）
    ├── 帧间匹配（KLT 光流 / 描述子匹配）
    ├── 双目匹配（若为双目模式）
    ├── 去畸变 + 归一化坐标计算
    └── 存入 FeatureDatabase
```

---

### 三、特征管理 `src/feat/` — 特征数据存储与操作

**Feature**（特征点）— 存储单个特征的完整信息：

```cpp
class Feature {
    size_t featid;                        // 全局唯一 ID
    std::map<cam_id, std::vector<double>> timestamps;  // 每帧的观测时间
    std::map<cam_id, std::vector<Eigen::Vector2f>> uvs;       // 原始像素坐标（畸变）
    std::map<cam_id, std::vector<Eigen::Vector2f>> uvs_norm;  // 归一化坐标（去畸变）
};
```

**FeatureDatabase**（特征数据库）— 线程安全地存储/检索/清理特征：

```
FeatureDatabase
├── get_internal_data()           ← 获取全部特征
├── features_containing(t1,t2)    ← 获取在时间区间内被观测的特征
├── cleanup_measurements(time)    ← 清理过旧的特征
├── insert_feature(feature)       ← 插入新特征
└── remove_feature(featid)        ← 移除特征（MSCKF 处理后）
```

**FeatureInitializer**（特征三角化器）— 从多帧观测恢复 3D 位置：

- 支持**线性三角化**（DLT 算法）
- 支持**带协方差的逆深度参数化**
- 检测特征是否在相机前方（剔除异常值）

**FeatureHelper**（特征辅助工具）— 视差计算等：

```cpp
// 计算两个时间段的像素视差（用于初始化判定）
FeatureHelper::compute_disparity(db, avg_disp, var_disp, num_feats, time0, time1);
```

---

### 四、相机模型 `src/cam/` — 投影与去畸变

```
CamBase (抽象基类)
├── CamRadtan (径向切向模型) ← 标准针孔相机
│   ├── 畸变模型：k₁, k₂, p₁, p₂
│   └── 适用于大多数相机
│
└── CamEqui (等距投影模型)   ← 鱼眼相机
    ├── 畸变模型：k₁, k₂, k₃, k₄
    └── 适用于大视场角相机
```

每个相机模型提供：
- `set_value(calib)` — 设置内参（fx, fy, cx, cy, d1..d4）
- `in_range(uv)` — 判断像素是否在图像范围内
- `distort_normalized(uv_norm)` — 归一化坐标 → 畸变像素坐标（用于重投影可视化）
- （去畸变实现在 `TrackBase.cpp` 中）

---

### 五、连续预积分 CPI `src/cpi/` — IMU 预积分

CPI（Continuous Preintegration）是 IMU 预积分的**连续时间版本**，较传统离散预积分更精确。

```
CpiBase (抽象基类)
│
├── CpiV1 (版本 1) ← 默认/最常用
│   ├── 使用零阶保持（ZOH）假设
│   ├── 积分过程中对 IMU 测量做平均（imu_avg=true）
│   └── 用于 MSCKF 传播
│
└── CpiV2 (版本 2)
    ├── 使用一阶保持（FOH）假设
    ├── 保留线性化点的方向
    └── 精度更高但计算量更大
```

CPI 产出物：

```
预积分结果：

α_{k→τ} — 位置增量   (3×1)
β_{k→τ} — 速度增量   (3×1)
R_{k→τ} — 旋转增量   (3×3) 或 q_{k→τ} (4×1)
DT      — 积分时间

雅可比：

∂α/∂b_g, ∂α/∂b_a   (3×3)
∂β/∂b_g, ∂β/∂b_a   (3×3)
∂q/∂b_g            (3×3)

协方差：

P_meas (15×15) — 预积分测量噪声
```

---

### 六、工具集 `src/utils/` — 常用工具函数

| 文件 | 内容 |
|------|------|
| `quat_ops.h` | **四元数运算全集**：乘法、旋转矩阵转换、指数映射、对数映射、JPL 约定下的各种操作（632 行） |
| `print.h/cpp` | **日志系统**：分级打印（ALL/DEBUG/INFO/WARNING/ERROR/SILENT），支持 Android logcat |
| `colors.h` | **终端颜色定义**：彩色输出 |
| `sensor_data.h` | **传感器数据结构**：IMU 数据、Camera 数据结构体 |
| `opencv_yaml_parse.h` | **YAML 配置文件解析器**：从配置文件加载参数（支持嵌套、外部引用） |
| `opencv_lambda_body.h` | OpenCV 遍历 Lambda 辅助 |
| `dataset_reader.h` | **数据集读取器**：EuRoC、TUM-VI、UZH-FPV、KAIST 等标准数据集的解析 |

**四元数约定**（`quat_ops.h`）：

整个 OpenVINS 使用 **JPL 四元数约定**（Hamilton 的共轭）：

```cpp
// 乘法：q1 ⊗ q2
Eigen::Vector4d quat_multiply(const Eigen::Vector4d &q1, const Eigen::Vector4d &q2);

// 四元数 → 旋转矩阵
Eigen::Matrix3d quat_2_Rot(const Eigen::Vector4d &q);

// 旋转向量 → 四元数
Eigen::Vector4d exp_quat(const Eigen::Vector3d &phi);

// 四元数 → 旋转向量（对数映射）
Eigen::Vector3d log_quat(const Eigen::Vector4d &q);
```

---

## 与其他包的依赖关系

| 包 | 依赖 `ov_core` 中的模块 |
|------|----------------------|
| **ov_init** | 类型系统（定义状态）、特征数据库（初始化用）、CPI 预积分、相机模型、YAML 解析 |
| **ov_msckf** | 类型系统（核心）、特征数据库（MSCKF 更新）、CPI 传播、跟踪结果、日志工具 |
| **ov_eval** | 日志工具、传感器数据结构 |

**唯一外部依赖**（无需 ROS）：

```
Eigen3   ← 线性代数
OpenCV   ← 图像处理（特征提取、KLT 跟踪）
Boost    ← 文件系统、时间
```

---

## 设计哲学

1. **可剥离性**：`ov_core` 不依赖 ROS，可独立编译为纯算法库。这意味着你可以把它用在非 ROS 项目中。

2. **抽象层隔离**：类型系统 `Type` 将状态表示抽象化，滤波器核心代码只需操作 `Type` 指针，不需要关心具体是四元数还是逆深度。

3. **线程安全**：`FeatureDatabase` 用 `std::mutex` 保护，`TrackBase` 支持异步多线程跟踪不同相机，`currid` 使用 `std::atomic`。

4. **双相机模型**：`CamBase` → `CamRadtan` / `CamEqui` 支持标准针孔和鱼眼两种模型，统一去畸变接口。

5. **连续预积分**：CPI 替代传统离散预积分，允许在优化中通过雅可比更新偏置，无需重新积分 IMU 测量。

---

## 代码规模

| 模块 | 文件数 | 大致行数 | 密度 |
|------|--------|---------|------|
| 类型系统 `types/` | 8 | ~400 | 高（抽象基类+5种派生） |
| 视觉跟踪 `track/` | 10 | ~2,500 | 高（4种跟踪策略） |
| 特征管理 `feat/` | 6 | ~500 | 中 |
| 相机模型 `cam/` | 2 | ~200 | 低（2种模型） |
| CPI 预积分 `cpi/` | 4 | ~400 | 中 |
| 工具集 `utils/` | 8 | ~2,200 | 高 |
| **总计** | **~50** | **~6,000+** | |

---

*分析基于 OpenVINS v2.7.0 源码，生成于 2026-06-16*
