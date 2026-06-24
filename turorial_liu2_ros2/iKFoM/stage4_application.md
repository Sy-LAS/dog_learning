# 阶段 4：应用层

## 目标

理解 IMU 前向传播、点云去畸变，以及 `laserMapping.cpp` 中 `h_share_model` 如何把 LIO 问题接入 IKFoM 引擎。

## 涉及文件

### `src/IMU_Processing.hpp`

**功能**：处理 IMU 数据，完成初始化、前向传播、点云去畸变。

### `src/laserMapping.cpp`

**功能**：主 ROS2 节点，实例化滤波器、定义观测模型、调用迭代更新。

## 文件功能拆解

### 1. `IMU_Processing.hpp`

#### `IMU_init`

**功能**：静止初始化 IMU。

**实现思路**：
- 前 `MAX_INI_COUNT` 帧静止收集 IMU
- 用加速度均值估计重力方向：`grav = -mean_acc / |mean_acc| * G`
- 用陀螺均值估计零偏：`bg = mean_gyr`
- 设置初始协方差 `init_P`

#### `UndistortPcl`

**功能**：对一帧 LiDAR 做 IMU 前向传播和点云去畸变。

**实现步骤**：
1. 把前后 IMU 数据加入队列
2. 对每对相邻 IMU，计算平均角速度和加速度
3. 调用 `kf_state.predict(dt, Q, in)` 进行状态传播
4. 记录每个 IMU 时刻的 IMU 位姿
5. 对点云中每一点，按时间差做反向运动补偿

**核心公式**（点云去畸变）：
```
P_compensate = R_L_I^T * (R_I^T * (R_i*(R_L_I*P_i + T_L_I) + T_ei) - T_L_I)
```
其中 `R_i, T_ei` 是该点对应时刻到帧尾的相对变换。

### 2. `laserMapping.cpp`

#### 滤波器实例化与初始化

```cpp
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);
```

#### `h_share_model`

**功能**：为每个有效点云特征构造 point-to-plane 残差和观测雅可比 H。

**实现步骤**：
1. 把当前帧降采样后的点转换到世界系
2. 对每个点，在 ikd-tree 地图中搜索 `NUM_MATCH_POINTS` 个近邻
3. 用近邻点拟合平面（`esti_plane`）
4. 计算点到平面的有向距离 `pd2`
5. 过滤：最近邻距离不能太远，且残差比例满足阈值
6. 构造雅可比 `h_x`：
   ```
   h_x(i, :) = [nx, ny, nz, A, B, C]
   ```
   其中 `A = point_crossmat * C`，`B = point_be_crossmat * R_L_I^T * C`，`C = R^T * norm_vec`
7. 观测向量 `h(i) = -norm_p.intensity`（即 point-to-plane 残差）

**为什么 `h_x` 只有 12 列？**：
因为它只直接约束 `[pos(3), rot(3), ext_R(3), ext_T(3)]`。速度、偏置、重力没有直接出现在 point-to-plane 观测中，它们通过 IMU 过程模型间接耦合。

#### 主循环调用

```cpp
kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
```

更新完成后，把新点加入 ikd-tree 地图（`map_incremental`）。

## 文件依赖关系

```
laserMapping.cpp / IMU_Processing.hpp
    ↓ 调用
esekfom.hpp::esekf
    ↓ 依赖
use-ikfom.hpp 定义的状态/输入
    ↓ 依赖
mtk / so3_math
```

## 留给其他层的接口

| 接口 | 形式 | 使用者 |
|------|------|--------|
| `ImuProcess::Process` | 成员函数 | laserMapping.cpp 主循环 |
| `ImuProcess::UndistortPcl` | 成员函数 | 内部调用 |
| `h_share_model(s, ekfom_data)` | 函数 | esekfom.hpp::update_iterated_dyn_share_modified 回调 |
| `map_incremental()` | 函数 | laserMapping.cpp 主循环 |

## 实现要点

1. **IMU 前向传播是时序核心**：每帧 LiDAR 周期内，IMU 数据驱动 `predict` 不断更新状态和协方差。

2. **点云去畸变是反向补偿**：利用每个 IMU 时刻的位姿，把各点补偿到帧尾时刻。

3. **point-to-plane 残差是观测核心**：每个有效平面点提供一个标量残差，所有残差堆成观测向量 `z-h`。

4. **观测 H 只含 12 列的工程含义**：测量模型只直接看到位姿和外参。这是 FAST-LIO2 能实时运行的关键简化之一。

## 自测验证

- [ ] 能描述一帧 LiDAR 处理的完整数据流
- [ ] 解释 `h_share_model` 中 point-to-plane 残差和雅可比 H 的构造
- [ ] 理解 IMU 前向传播和点云去畸变的关系
- [ ] 解释为什么 `h_x` 是 12 列而不是 23 列
