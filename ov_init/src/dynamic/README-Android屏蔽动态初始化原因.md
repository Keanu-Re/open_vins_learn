# Android 上屏蔽动态初始化的原因分析

## 概述

在 OpenVINS 源码中，`__ANDROID__` 宏被用来在 Android 平台**有条件地排除** `DynamicInitializer`（动态初始化器）。本文从编译依赖、数值计算、算法设计、资源约束四个维度分析其原因。

---

## 一、编译依赖链断裂

`DynamicInitializer` 直接依赖 **Ceres Solver**，而 Ceres 在 Android NDK 上构建极其困难。

### 1.1 文件包含链

```cpp
// ov_init/src/init/InertialInitializer.cpp
#ifndef __ANDROID__
#include "dynamic/DynamicInitializer.h"       // ← Android 上跳过
#endif
```

### 1.2 动态初始化的 Ceres 依赖

| 文件 | 依赖 |
|------|------|
| `DynamicInitializer.cpp` | `ceres/Factor_GenericPrior.h` ← Ceres 先验因子 |
| `DynamicInitializer.cpp` | `ceres/Factor_ImageReprojCalib.h` ← Ceres 重投影因子 |
| `DynamicInitializer.cpp` | `ceres/Factor_ImuCPIv1.h` ← Ceres IMU 因子 |
| `DynamicInitializer.cpp` | `ceres/State_JPLQuatLocal.h` ← Ceres 局部参数化 |
| `DynamicInitializer.cpp` | `cpi/CpiV1.h` ← CPI 预积分 |
| `DynamicInitializer.cpp` | `ceres/ceres.h` ← Ceres Problem/Solver/Covariance |

### 1.3 Ceres 的 Android NDK 交叉编译依赖

```
Ceres Solver
├── Google glog          ← NDK 不完全支持，需 patch
├── gflags               ← 命令行标志，Android 无标准路径
├── Eigen3               ← 可编译（纯头文件）
├── BLAS / LAPACK        ← Android 无系统级实现
├── SuiteSparse          ← 稀疏求解器，NDK 交叉编译困难
└── CXSparse             ← Android 上无预编译包
```

`ov_init/CMakeLists.txt` 中明确声明：

```cmake
find_package(Ceres REQUIRED)    # ← Android 构建时直接失败
```

---

## 二、数值计算强度过高

动态初始化的三个阶段包含高密度的矩阵运算，远超 Android 移动平台可承受范围。

### 2.1 阶段一：线性系统构建与求解

```cpp
// 系统维度: dim = 3 * N + 6  (N ≈ 50 ~ 200 个特征)
// A 矩阵 ≈ 1000 × 600
Eigen::MatrixXd A = Eigen::MatrixXd::Zero(num_measurements, system_size);
Eigen::VectorXd b = Eigen::VectorXd::Zero(num_measurements);

// ① Cholesky 分解求逆 → O(n³)
Eigen::MatrixXd A1A1_inv = (A1.transpose() * A1).llt().solve(
    Eigen::MatrixXd::Identity(A1.cols(), A1.cols()));

// ② Dong-Si 约束多项式求解
// 构建 6×6 伴随矩阵
Eigen::Matrix<double, 6, 6> companion_matrix;

// ③ Jacobi SVD 条件数检查
Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd0(companion_matrix);

// ④ 特征值分解（求多项式根）
Eigen::EigenSolver<Eigen::Matrix<double, 6, 6>> solver(companion_matrix, false);
```

### 2.2 阶段三：Ceres MLE 批量优化

```cpp
// 配置 Ceres 求解器
options.linear_solver_type = ceres::DENSE_SCHUR;      // 稠密舒尔补
options.trust_region_strategy_type = ceres::DOGLEG;    // Dogleg 信赖域
options.max_num_iterations = params.init_dyn_mle_max_iter;  // 默认 50 次

// 状态变量数量
// M: 滑窗位姿数（≥10），N: 特征数（≥8），K: 相机数
// 总参数 ≈ M×(4+3+3+3+3) + N×3 + K×(4+3+8)

// 协方差恢复 → 二次调用 Ceres
ceres::Covariance problem_cov(options_cov);
problem_cov.Compute(covariance_blocks, &problem);
```

### 2.3 计算量对比

| 指标 | 动态初始化 | 静态初始化 |
|------|-----------|-----------|
| 代码行数 | **1107 行** | 165 行 |
| 核心运算 | SVD、特征值分解、Ceres BA、Cholesky、Schur 补 | 加速度计均值、视差判断、闭式求解 |
| 内存分配 | 大量 `Eigen::MatrixXd` 动态矩阵（KB ~ MB 级） | 少量固定大小向量 |
| 迭代次数 | Ceres 50+ 次 × 每步雅可比计算 | 无迭代 |
| 预期耗时 | 数秒（含协方差恢复） | 毫秒级 |

---

## 三、算法设计假设不满足

### 3.1 动态初始化的前置检查

```cpp
// ① 特征数量检查
if (_db->get_internal_data().size() < 0.75 * params.init_max_features) {
    // 默认 init_max_features = 300 → 需要 ≥ 225 个特征
    return false;
}

// ② 滑窗位姿数检查
if ((int)map_camera_times.size() < params.init_dyn_num_pose) {
    // 默认 init_dyn_num_pose = 10 → 需要 ≥ 10 个关键帧位姿
    return false;
}

// ③ 有效特征检查
if (count_valid_features < min_valid_features) {
    // min_valid_features = 8 → 需要 ≥ 8 个有效三角化特征
    return false;
}

// ④ 运动充分性检查
if (180.0 / M_PI * theta_inI_norm < params.init_dyn_min_deg) {
    // 默认 init_dyn_min_deg = 10° → 需要累计旋转 ≥ 10°
    return false;
}
```

### 3.2 典型 Android 使用场景

| 场景 | 累计旋转角 | 特征三角化质量 | 初始化结果 |
|------|-----------|---------------|-----------|
| 手持静止启动 | ≈ 0° | 无视差，三角化失败 | ❌ 动态初始化失败 |
| 小幅移动（桌面） | 2° ~ 5° | 视差不足 | ❌ 动态初始化失败 |
| 缓慢行走 | 5° ~ 15° | 勉强可用 | ⚠️ 可能失败 |
| 快速转动 | ≥ 15° | 充足 | ✅ 可成功 |

### 3.3 静态初始化的工作条件

```cpp
// 只需要传感器静止
// 1. 加速度计均值 = 重力向量 g
// 2. 陀螺仪均值 = 偏置 bg
// 3. 计算视差判断是否真正移动
// 4. 代数求解（无迭代优化）
// 全部 O(n) 算法，无需 Ceres
```

**关键差异**：静态初始化只需**静止**，而动态初始化要求**充分的运动激励**。Android 常见场景是手持启动，前者更匹配。

---

## 四、移动端资源约束

| 资源 | 动态初始化需求 | 典型 Android 限制 |
|------|-------------|-----------------|
| 内存 | 数百个 Eigen 动态矩阵 + Ceres 因子图内部存储 | 进程可用内存有限（后台进程限制） |
| CPU | 双精度浮点密集型（SVD、Ceres 迭代） | ARM 双精度弱于 x86，低端机无 FPU |
| 功耗 | 持续高负载数秒 | 电池敏感，可能触发温控降频 |
| 实时性 | 初始化不可中断，需一次完成 | 系统随时可能调度/挂起/杀进程 |

额外的编译限制：

```cmake
# ov_init/CMakeLists.txt 的编译优化
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -fsee -fomit-frame-pointer -fno-signed-zeros -fno-math-errno -funroll-loops")
```

这些 `-O3` + 循环展开等优化选项生成大量 SIMD 指令，在 ARM NEON 上可能有兼容性问题。

---

## 五、代码中的处理逻辑

### 5.1 InertialInitializer 构造函数

```cpp
// ov_init/src/init/InertialInitializer.cpp

InertialInitializer::InertialInitializer(InertialInitializerOptions &params_,
    std::shared_ptr<ov_core::FeatureDatabase> db)
    : params(params_), _db(db) {

    imu_data = std::make_shared<std::vector<ov_core::ImuData>>();

    // 静态初始化：全平台可用
    init_static = std::make_shared<StaticInitializer>(params, _db, imu_data);

#ifndef __ANDROID__
    // 动态初始化：仅桌面/服务器平台
    init_dynamic = std::make_shared<DynamicInitializer>(params, _db, imu_data);
#else
    // Android: 跳过动态初始化
    init_dynamic = nullptr;
#endif
}
```

### 5.2 初始化时的调用策略

```cpp
// ov_init/src/init/InertialInitializer.cpp

// 尝试动态初始化 → 失败则降级为静态
if (init_dynamic != nullptr && init_dynamic->initialize(...)) {
    // 动态初始化成功
    return true;
} else {
    // 切换到静态初始化（Android 上直接走这里）
    if (init_static->initialize(...)) {
        return true;
    }
}
```

---

## 六、总结

```
Android 编译 (__ANDROID__ 定义)
         │
         ├── 编译层
         │    ├── Ceres 无可靠 Android NDK 构建 → 链接失败
         │    └── CMakeLists 中 find_package(Ceres REQUIRED) 不可用
         │
         ├── 运行时计算
         │    ├── SVD / 特征值分解 / Ceres BA → 双精度浮点密集型
         │    ├── Cholesky / Schur 补 → O(n³) 复杂度
         │    └── 移动端 CPU 无法承受数秒满载运算
         │
         ├── 算法前提
         │    ├── 需要 ≥ 10° 累计旋转（Android 多手持静止）
         │    ├── 需要 ≥ 8 个高质量三角化特征
         │    └── 需要 ≥ 3 秒窗口的稳定跟踪
         │
         └── 资源约束
              ├── 内存受限
              ├── 电池敏感
              └── 进程可能被系统调度
                        ↓
                init_dynamic = nullptr
                跳过动态初始化
                直接使用 StaticInitializer
                        ↓
               滤波器运行时逐渐收敛偏置和速度
```

**核心结论**：Android 上屏蔽动态初始化是**编译可行性 + 运行时可靠性 + 资源约束**三重考量下的合理架构决策。移动端适用"简单可靠够用"的初始化哲学——用静态初始化快速启动，让 EKF 滤波器在运行中逐步收敛剩余状态。

---

*分析基于 OpenVINS v2.7.0 源码，生成于 2026-06-16*
