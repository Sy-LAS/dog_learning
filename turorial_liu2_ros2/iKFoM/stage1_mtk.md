# 阶段 1：流形数学工具 MTK

## 目标

理解 IKFoM 如何在流形上做状态加减（boxplus/boxminus），这是 IKFoM 区别于普通 EKF 的灵魂。MTK（Manifold Toolkit）是 IKFoM 实现流形 EKF 的核心工具包。

## 涉及文件

### `include/IKFoM_toolkit/mtk/types/vect.hpp`

**功能**：定义欧氏向量流形 `vect<DOF, scalar>`。

**实现思路**：
欧氏空间是最简单的流形：
- `boxplus(dx)`: 直接 `x += dx`
- `boxminus(y, x)`: 直接 `y - x`

其 DOF 等于 DIM。这个类型是所有非旋转非单位向量状态（如 position、velocity、ba、bg）的数学封装。

### `include/IKFoM_toolkit/mtk/types/SOn.hpp`

**功能**：定义 SO(N) 旋转流形，最常用的是 SO(3)。

**实现思路**：
- 内部用四元数存储（或 N×N 旋转矩阵）
- `boxplus(dθ)`: 用四元数乘法实现 `q ⊕ dθ = q ⊗ Exp(dθ/2)`
- `boxminus(y, x)`: 用对数映射 `Log(x.conjugate() * y)`
- 3 个自由度但内部存储 4 维（四元数）

### `include/IKFoM_toolkit/mtk/types/S2.hpp`

**功能**：定义二维球面 `S2` 流形，用于表示重力方向（`state_ikfom.grav`）。

**实现思路**：
- 内部用 3 维单位向量存储，但只有 2 个自由度
- `boxplus`: 在切平面上更新再投影回球面
- `S2_Mx` / `S2_Nx_yy` / `S2_hat`: 提供切空间到流形的投影矩阵，供引擎层修正协方差
- `use-ikfom.hpp` 中 `grav` 的类型 `S2<double, 98090, 10000, 1>` 就是用 `S2` 表示重力方向

### `include/IKFoM_toolkit/mtk/build_manifold.hpp`

**功能**：提供宏 `MTK_BUILD_MANIFOLD`，把多个子流形拼成复合状态。

**实现思路**：
- 自动为复合状态生成 `boxplus`/`boxminus`
- 自动收集各子流形的类型信息，生成 `SO3_state`、`S2_state`、`vect_state` 等索引 vector
- 这些索引向量被 `esekfom.hpp` 引擎遍历，用于对不同类型子流形做协方差修正

### `include/IKFoM_toolkit/mtk/src/mtkmath.hpp`

**功能**：提供流形数学辅助函数，尤其是 `A_matrix`。

**实现思路**：
- `A_matrix(w)`: 计算 `Exp(w)` 在 `w` 处的右雅可比矩阵（近似），用于把李代数增量映射到协方差空间
- `hat(v)`: 反对称矩阵
- `exp(q, v, scale)`: 四元数指数映射

`A_matrix` 是流形 EKF 的桥梁：在 `predict` 和 `update` 中反复出现，把增量 `dx` 从切空间转换到正确的协方差修正形式。

### `include/IKFoM_toolkit/mtk/startIdx.hpp`

**功能**：计算复合流形中各子流形的起始索引。

## 文件依赖关系

```
mtk/src/mtkmath.hpp
    ↓
mtk/types/vect.hpp / SOn.hpp / S2.hpp（三种基本流形）
    ↓
mtk/build_manifold.hpp（组合成复合状态）
    ↓
mtk/startIdx.hpp（索引计算）
    ↓
use-ikfom.hpp 定义 state_ikfom
```

## 留给其他层的接口

| 接口 | 形式 | 使用者 |
|------|------|--------|
| `vect<DOF, scalar>` | 类型模板 | 欧氏状态（pos, vel, bg, ba） |
| `SO3<scalar>` | 类型模板 | 旋转状态 rot, offset_R_L_I |
| `S2<scalar, ...>` | 类型模板 | 重力方向 grav |
| `MTK_BUILD_MANIFOLD` | 宏 | 定义 `state_ikfom` / `input_ikfom` |
| `A_matrix(v)` | 函数模板 | esekfom.hpp predict/update |
| `boxplus` / `boxminus` | 成员函数 | esekfom.hpp 整个 EKF 流程 |

## 实现要点（重思路轻语法）

1. **为什么不用普通加法表示旋转？**
   因为四元数/旋转矩阵不是线性空间，直接相加会破坏约束（四元数模长不为 1、旋转矩阵正交性破坏）。

2. **boxplus 的本质**：
   在切空间上加一个增量，再用指数映射投影回流形。对于 SO3：
   ```
   q_new = q ⊕ δθ = q ⊗ Exp(δθ/2)
   ```

3. **A_matrix 的本质**：
   它是 `Exp(·)` 的雅可比展开系数矩阵。在 EKF 中，协方差定义在李代数切空间上，当状态在流形上发生微小变化时，需要用 `A_matrix` 把协方差从一个切平面转换到另一个切平面。

## 自测验证

- [ ] 解释 `state_ikfom` 维度 `m=24` 但自由度 `DOF=23` 的原因
- [ ] 说明 SO3 的 `boxplus` 和 `boxminus` 具体如何定义
- [ ] 解释 S2 流形为什么适合表示重力方向
- [ ] 解释 `A_matrix` 在 predict/update 中的作用
