# 阶段 0：数学地基

## 目标

理解 IKFoM 用到的李群、李代数基本运算，为后续流形操作和滤波器引擎打下数学基础。

## 涉及文件

### `include/so3_math.h`

**功能**：提供 SO(3) 群上的指数映射、对数映射、欧拉角转换。

**核心内容**：
- `Exp(ang)`：从李代数 `so(3)`（即旋转轴×角度）到 SO(3) 的指数映射，Rodrigues 公式实现
- `Exp(ang_vel, dt)`：带时间 dt 的指数映射
- `Log(R)`：SO(3) 到 `so(3)` 的对数映射
- `skew_sym_mat(v)` / 宏 `SKEW_SYM_MATRX(v)`：向量到反对称矩阵 `v^`
- `RotMtoEuler(R)`：旋转矩阵到欧拉角

**实现思路**：
Rodrigues 公式是核心：
```
Exp(φ) = I + sin(θ)/θ · φ^ + (1 - cos(θ))/θ² · φ^²
```
当 `θ` 很小时退化为 `I`。`Log` 则用 `acos((trace(R)-1)/2)` 求旋转角。

### `include/Exp_mat.h`

**功能**：与 `so3_math.h` 几乎重复，提供同样的 `Exp`/`Log`。

**依赖**：被其他文件引用，内容等价于 `so3_math.h`。

### `include/common_lib.h`

**功能**：定义整个项目的基础类型别名和常用工具（V3D、M3D、V4D、MD 等）。

**留给上层接口**：
- `V3D`：Eigen::Vector3d
- `M3D`：Eigen::Matrix3d
- `Eye3d`：3×3 单位矩阵
- `Zero3d`：3 维零向量
- 宏 `MAT_FROM_ARRAY`、`VEC_FROM_ARRAY` 等

**实现思路**：
通过类型别名把 Eigen 和项目代码解耦，同时提供跨文件统一的向量和矩阵命名。

## 文件依赖关系

```
so3_math.h
    ↓
Exp_mat.h（等价替换，功能重复）
    ↓
common_lib.h（项目基础类型）
```

## 留给其他层的接口

| 接口 | 形式 | 使用者 |
|------|------|--------|
| `Exp(ang)` / `Exp(ang_vel, dt)` | 函数模板 | mtk、状态传播、点云去畸变 |
| `Log(R)` | 函数模板 | SO3 的 boxminus、欧拉角输出 |
| `skew_sym_mat(v)` | 函数模板 | 残差雅可比 `h_share_model` |
| `V3D`, `M3D` 等 | 类型别名 | 几乎所有文件 |

## 自测验证

- [ ] 能徒手写出 `Exp(φ)` 的 Rodrigues 公式
- [ ] 理解 `hat` 算子为什么等价于 `skew_sym_mat`
- [ ] 理解 `Log(Exp(φ)) = φ` 在小角度下成立
