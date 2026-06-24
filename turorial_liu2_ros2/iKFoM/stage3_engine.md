# 阶段 3：滤波器引擎 IEKF 主体

## 目标

理解 `include/IKFoM_toolkit/esekfom/esekfom.hpp` 中 `esekf` 类的核心算法：`init_dyn_share`、`predict`、`update_iterated_dyn_share`。

## 涉及文件

### `include/IKFoM_toolkit/esekfom/esekfom.hpp`

**功能**：通用迭代误差状态扩展卡尔曼滤波器引擎，独立于具体 LIO 问题。

### `include/IKFoM_toolkit/esekfom/util.hpp`

**功能**：编译期类型特征工具（`is_same`、`is_double`）。对理解算法主线不是关键，但要知道它存在。

## 文件功能拆解

### 1. 类型与结构体

三个 `share_datastruct` / `dyn_share_datastruct` / `dyn_runtime_share_datastruct`：

| 字段 | 含义 |
|------|------|
| `valid` | 观测是否有效（如点不够时设为 false） |
| `converge` | 迭代是否收敛 |
| `z` / `h` | 测量值 / 预测测量值 |
| `h_x` | 观测对状态的雅可比 ∂h/∂x |
| `h_v` | 观测对噪声的雅可比 |
| `R` | 测量噪声协方差 |

### 2. `init_dyn_share`

**功能**：注册问题相关函数：`f`（过程函数）、`f_x`（∂f/∂x）、`f_w`（∂f/∂w）、`h_share`（观测函数）。

**实现思路**：
- 保存函数指针
- 调用 `x_.build_S2_state()`、`build_SO3_state()`、`build_vect_state()` 建立子流形索引
- 这些索引供 `predict` 和 `update` 遍历不同类型状态

### 3. `predict`

**功能**：前向传播状态和协方差。

**实现步骤**：

1. 计算 `f_ = f(x_, in)`，`f_x_ = f_x(x_, in)`，`f_w_ = f_w(x_, in)`
2. 状态更新：`x_.oplus(f_, dt)` —— 在流形上做前向积分
3. 对普通向量：直接把 `f_x_` 和 `f_w_` 的块搬到 `f_x_final`/`f_w_final`
4. 对 SO3：用 `A_matrix(seg_SO3)` 修正旋转块
5. 对 S2：用 `S2_Nx_yy`、`S2_Mx` 修正球面块
6. 协方差传播：`P = F·P·Fᵀ + (f_w_final·dt)·Q·(f_w_final·dt)ᵀ`

**关键理解**：
- `F_x1` 是状态转移矩阵在流形上的修正
- SO3/S2 的处理体现了流形 EKF 的特殊性：不能直接用线性矩阵乘法

### 4. `update_iterated_dyn_share`（标准版）

**功能**：迭代误差状态 EKF 更新。

**实现步骤**：

1. 保存传播后的状态 `x_propagated` 和协方差 `P_propagated`
2. 进入迭代循环 `for(i=-1; i<maximum_iter; i++)`：
   - 调用 `h_share(x_, dyn_share)` 计算当前状态处的残差 `z-h` 和雅可比 `H`
   - 用 `boxminus` 计算当前状态相对 `x_propagated` 的误差 `dx`
   - 对 SO3 和 S2 做协方差修正（A_matrix 等）
   - 根据 `n > dof_Measurement` 选择卡尔曼增益形式
   - 计算状态增量 `dx_ = K(z-h) + (KH - I)dx_new`
   - 用 `boxplus` 更新状态
   - 判断是否收敛（`dx_` 各分量均小于 `limit[]`）
   - 收敛后更新协方差并返回

**关键理解**：
- 从 `i=-1` 开始：第一次执行时相当于普通 EKF 更新
- 每次迭代重置 `P_ = P_propagated`：保持协方差基准一致，避免误差累积
- 迭代 EKF 的额外项 `(KH - I)dx_new`：补偿线性化点移动带来的偏差

## 文件依赖关系

```
esekfom.hpp
    ↓ 包含
mtk 类型与工具
    ↓ 依赖
so3_math.h / Exp_mat.h / common_lib.h
```

## 留给其他层的接口

| 接口 | 形式 | 使用者 |
|------|------|--------|
| `esekf<state, process_noise_dof, input, measurement>` | 类模板 | laserMapping.cpp 实例化 `kf` |
| `init_dyn_share` | 成员函数 | laserMapping.cpp 初始化 |
| `predict(dt, Q, in)` | 成员函数 | IMU_Processing.hpp 传播 |
| `update_iterated_dyn_share` | 成员函数 | 标准版，供理解原理 |
| `update_iterated_dyn_share_modified` | 成员函数 | laserMapping.cpp 实际调用 |
| `get_x()` / `get_P()` | 成员函数 | 外部读取状态/协方差 |
| `change_x(x)` / `change_P(P)` | 成员函数 | IMU_Processing.hpp 初始化 |

## 实现要点

1. **误差状态卡尔曼**：协方差 `P` 定义在误差状态 `dx` 上，而非完整状态 `x`。这允许旋转用李代数 3 维表示。

2. **流形修正**：SO3 和 S2 的协方差块必须用 `A_matrix` 或 `S2_Nx_yy/S2_Mx` 修正，否则协方差会失去正定性或与实际切空间不一致。

3. **卡尔曼增益两种形式**：
   - `n > dof_Measurement`（状态维度 > 测量维度）：`K = PHᵀ(HPHᵀ + R)⁻¹`
   - 否则（测量更多）：`K = (HᵀR⁻¹H + P⁻¹)⁻¹HᵀR⁻¹`（信息形式，数值更稳定）

4. **迭代终止**：
   - `t > 1` 表示已连续收敛两次
   - `i == maximum_iter - 1` 表示达到最大迭代次数

## 自测验证

- [ ] 解释 `predict` 中 SO3、S2、vect 分别如何处理
- [ ] 解释迭代循环为什么从 `i=-1` 开始
- [ ] 解释为什么每次迭代都要 `P_ = P_propagated`
- [ ] 能说明两种卡尔曼增益公式的使用场景和推导
- [ ] 解释 `(KH - I)dx_new` 这项的作用
