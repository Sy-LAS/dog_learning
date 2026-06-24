# 阶段 2：问题定义

## 目标

理解 `use-ikfom.hpp` 如何把 FAST-LIO2 这个具体 LIO 问题“注入”通用 IKFoM 引擎，包括状态空间定义、过程模型、雅可比矩阵和噪声模型。

## 涉及文件

### `include/use-ikfom.hpp`

**功能**：定义 IKFoM 在这个 LIO 问题中的具体状态、输入、过程噪声，以及过程函数 `get_f` 和雅可比 `df_dx`、`df_dw`。

## 文件功能拆解

### 1. 状态定义 `state_ikfom`

```
pos          →  IMU 在世界系的位置（vect3, 3 DOF）
rot          →  IMU 在世界系的姿态（SO3, 3 DOF）
offset_R_L_I →  雷达到 IMU 的外参旋转（SO3, 3 DOF）
offset_T_L_I →  雷达到 IMU 外参平移（vect3, 3 DOF）
vel          →  IMU 在世界系的速度（vect3, 3 DOF）
bg           →  陀螺仪零偏（vect3, 3 DOF）
ba           →  加速度计零偏（vect3, 3 DOF）
grav         →  重力方向在 S2 上（S2, 2 DOF）
```

**维度与自由度**：
- 内部存储维度 `m = 24`（SO3 用 4 维四元数存、S2 用 3 维向量存）
- 实际自由度 `n = 23`（两个 SO3 各占 3，S2 占 2，其余 vect 各占 3）

### 2. 输入定义 `input_ikfom`

```
acc  → 加速度计测量（去除重力后）
gyro → 陀螺仪测量
```

### 3. 过程噪声 `process_noise_ikfom`

```
ng  → 陀螺仪测量噪声
na  → 加速度计测量噪声
nbg → 陀螺仪零偏随机游走噪声
nba → 加速度计零偏随机游走噪声
```

### 4. 过程函数 `get_f`

**功能**：把连续时间运动学写成 `f(s, in)`，返回 `m×1` 的导数向量。

**核心公式**：
```
omega = gyro - bg                       # 真实角速度（已去零偏）
a_inertial = rot * (acc - ba) + grav    # 世界系加速度
pos_dot  = vel
rot_dot  = omega                        # SO3 的切空间速度
vel_dot  = a_inertial
bg_dot   = 0
ba_dot   = 0
grav_dot = 0
```

注意返回的是 **24×1** 的“展平状态导数”，其中 SO3 部分 3 维对应 `rot_dot`。

### 5. 雅可比 `df_dx`（∂f/∂x）

维度 `24×23`，描述了过程函数对状态的敏感度。

**关键 block**：
- `(0,12) = I`：pos 对 vel
- `(12,3) = -R·hat(acc-ba)`：速度对世界系加速度的影响（旋转扰动 → 加速度扰动）
- `(12,18) = -R`：速度对加速度计零偏 ba 的敏感度
- `(12,21)`：速度对重力方向 grav（S2）的敏感度
- `(3,15) = -I`：旋转对角速度受陀螺零偏 bg 影响

### 6. 噪声雅可比 `df_dw`（∂f/∂w）

维度 `24×12`，描述过程函数对过程噪声的敏感度。

**关键 block**：
- `(12,3) = -R`：加速度测量噪声影响速度
- `(3,0) = -I`：陀螺仪测量噪声影响旋转
- `(15,6) = I`：陀螺零偏随机游走
- `(18,9) = I`：加速度零偏随机游走

## 文件依赖关系

```
use-ikfom.hpp
    ↓ 包含
esekfom.hpp  (通用引擎)
    ↓ 依赖
mtk/*         (流形类型)
    ↓ 依赖
so3_math.h / Exp_mat.h / common_lib.h
```

## 留给其他层的接口

| 接口 | 形式 | 使用者 |
|------|------|--------|
| `state_ikfom` | 类型 | esekfom.hpp 的模板参数、laserMapping.cpp、IMU_Processing.hpp |
| `input_ikfom` | 类型 | esekfom.hpp 的模板参数 |
| `process_noise_cov()` | 函数 | IMU_Processing.hpp 构造 Q |
| `get_f(s, in)` | 函数指针 | esekfom.hpp::predict 调用 |
| `df_dx(s, in)` | 函数指针 | esekfom.hpp::predict 调用 |
| `df_dw(s, in)` | 函数指针 | esekfom.hpp::predict 调用 |
| `SO3ToEuler(s.rot)` | 函数 | laserMapping.cpp 输出欧拉角 |

## 实现要点

1. **连续→离散**：`get_f` 给出的是连续时间运动学，`esekfom::predict` 中通过 `dt` 做欧拉前向积分。

2. **误差状态线性化**：`df_dx` 和 `df_dw` 是 EKF 中 `F` 和 `G` 的来源。`predict` 中用它们构造协方差传播 `P = F·P·Fᵀ + G·Q·Gᵀ`。

3. **S2 重力方向**：重力 `grav` 是单位向量，只有 2 个自由度。`df_dx` 中 `(12,21)` 的 3×2 块就是 S2 切空间的投影。

4. **为什么 `get_f` 返回 24 维，而状态 DOF 是 23？**：因为 SO3 内部 4 维表示、S2 内部 3 维表示，但它们的切空间增量分别是 3 维和 2 维。`df_dx` 的列数 23 才是误差状态维度。

## 自测验证

- [ ] 能说出 `state_ikfom` 中每个状态量的物理含义
- [ ] 解释 `df_dx` 中 `(0,12)`, `(12,3)`, `(12,18)`, `(12,21)`, `(3,15)` 这些 block 的物理意义
- [ ] 说明 `process_noise_ikfom` 四个噪声项的物理意义
- [ ] 解释为什么 `m=24` 但 `DOF=23`
