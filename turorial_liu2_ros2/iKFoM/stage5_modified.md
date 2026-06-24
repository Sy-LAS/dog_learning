# 阶段 5：modified 版本对比

## 目标

理解 `esekfom.hpp` 中标准版 `update_iterated_dyn_share` 和 FAST-LIO2 实际使用的 `update_iterated_dyn_share_modified` 之间的差异，明白工程上的折中。

## 涉及文件

### `include/IKFoM_toolkit/esekfom/esekfom.hpp`

- `update_iterated_dyn_share`（第 1001 行，标准版）
- `update_iterated_dyn_share_modified`（第 1619 行，修改版）

## 两个版本的核心差异

### 差异 1：观测雅可比 H 的维度

**标准版**：
- `h_share_model` 返回的 `h_x` 是完整的 `dof_Measurement × 23` 矩阵
- 覆盖所有状态维度：pos, rot, offset_R_L_I, offset_T_L_I, vel, bg, ba, grav

**修改版**：
- `h_share_model` 返回的 `h_x` 只有 `dof_Measurement × 12`
- 只覆盖：`pos(3) + rot(3) + offset_R_L_I(3) + offset_T_L_I(3)`
- 修改版内部把它扩展为 `dof_Measurement × 23`：
  ```cpp
  Eigen::Matrix<...> h_x_cur = ...::Zero(dof_Measurement, n);
  h_x_cur.topLeftCorner(dof_Measurement, 12) = h_x_;
  ```
- 其余 11 列（vel, bg, ba, grav）填 0

**工程含义**：
- 点云到平面的距离观测确实只直接约束位姿和外参
- 速度、偏置、重力通过 IMU 过程模型间接影响位姿，再由观测间接校正
- 减少观测雅可比的维度，降低每次迭代的计算量

### 差异 2：测量噪声 R 的形式

**标准版**：
- `R` 是完整的测量噪声协方差矩阵
- 使用 `h_v * R * h_vᵀ` 形式

**修改版**：
- `R` 退化为标量 `LASER_POINT_COV`
- 卡尔曼增益写成：
  ```
  K = P * Hᵀ * (H * P * Hᵀ / R + I)⁻¹ / R
  ```
- 省去了 `h_v` 和矩阵 `R` 的乘法

**工程含义**：
- 所有点的测量噪声被视为独立同分布、标量
- 进一步减少矩阵运算，加速迭代更新
- 这是 FAST-LIO2 为实时性做的简化

### 差异 3：实现细节上的差异

- 修改版不再在 `dyn_share_datastruct` 中传递 `h_v`
- 修改版把 `K_h` 和 `K_x` 作为类成员变量预先声明，用于后续协方差更新
- 收敛判断逻辑基本保持：若 `dx` 各分量均小于 `limit[]` 则收敛

## 两个版本的联系

尽管修改版做了很多简化，但核心框架仍是迭代 EKF：
1. 保存传播状态 `x_propagated`
2. 迭代重线性化观测
3. 用卡尔曼增益更新误差状态
4. 用 `boxplus` 把误差状态投影回流形
5. 收敛后更新协方差

## 实现要点

1. **观测维度的简化不是随意的**：点云配准的 point-to-plane 误差确实只直接依赖于位姿和外参，其余状态只能通过 IMU 运动学耦合。因此把 H 限制为 12 列在理论上是合理的近似。

2. **R 标量化的假设**：假设所有平面点的测量噪声相同。在实际中，残差已通过 `s = 1 - 0.9·|pd2|/sqrt(|p_body|)` 过滤掉质量差的点，所以残差分布相对一致，标量化 R 是合理工程近似。

3. **为什么 FAST-LIO2 选择 modified 版**：
   - 减少每次迭代的矩阵乘法
   - 减少 `h_x` 的内存占用
   - 保证精度的前提下大幅提升实时性

## 自测验证

- [ ] 对比标准版和 modified 版 update 的核心差异
- [ ] 解释为什么 modified 版观测 H 只有 12 列
- [ ] 说明 modified 版把测量噪声 R 标量化的工程考虑
- [ ] 判断这种简化在理论上是否合理，为什么？
