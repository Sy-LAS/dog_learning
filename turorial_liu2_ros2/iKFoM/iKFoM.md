# iKFoM 学习规划

本文档规划 FAST-LIO2 中 IKFoM（Iterated Kalman Filter on Manifold）的学习路径，目标是深刻理解其实现细节。

## 整体架构

IKFoM 实现严格分层，上层依赖下层：

```
应用层    laserMapping.cpp::h_share_model + IMU_Processing.hpp
   ↑      调用 kf.predict() / kf.update_iterated_dyn_share_modified()
问题层    use-ikfom.hpp
   ↑
引擎层    esekfom.hpp::esekf 类
   ↑      反复用 boxplus/boxminus、A_matrix
流形层    IKFoM_toolkit/mtk/
   ↑
数学层    so3_math.h / Exp_mat.h / common_lib.h
```

`src/` 只有 4 个文件，因为**滤波器引擎是通用、与问题无关的**（在 `include/` 中），`src/` 只负责定义具体 LIO 问题并调用引擎。

## 阶段划分

| 阶段  | 主题            | 文件                                                             | 预计时间   | 状态  |
| --- | ------------- | -------------------------------------------------------------- | ------ | --- |
| 0   | 数学地基          | `so3_math.h`, `Exp_mat.h`, `common_lib.h`                      | 30 分钟  | ⬜   |
| 1   | 流形数学工具 MTK    | `mtk/types/*`, `mtk/build_manifold.hpp`, `mtk/src/mtkmath.hpp` | 2-3 小时 | ⬜   |
| 2   | 问题定义          | `use-ikfom.hpp`                                                | 30 分钟  | ⬜   |
| 3   | 滤波器引擎 IEKF 主体 | `esekfom.hpp`                                                  | 3-4 小时 | ⬜   |
| 4   | 应用层           | `IMU_Processing.hpp`, `laserMapping.cpp`                       | 2 小时   | ⬜   |
| 5   | modified 版本对比 | `esekfom.hpp` 标准版 vs modified 版                                | 1 小时   | ⬜   |

每个阶段的详细内容见对应 `stage*.md` 文件。

## 理论前置

1. **李群李代数**：SO(3) 的指数/对数映射、Rodrigues 公式、hat/vee 算子
2. **误差状态 EKF（ESKF）**：为什么用误差状态而非状态本身
3. **流形上的 boxplus/boxminus**：IKFoM 区别于普通 EKF 的灵魂
4. **论文**：Hertzberg et al. 2011 *Integrating generic sensor fusion algorithms with sound state representations through encapsulation of manifolds*

## 三个必须想透的关键问题

1. 为什么 IKFoM 要在流形上做误差状态 Kalman，而不是直接对 `pos/rot` 做？
2. `MTK::A_matrix` 在 `predict` 和 `update` 里到底扮演什么角色？
3. 迭代 EKF 与普通 EKF 相比多了什么？

---

**下一页**：[阶段 0 - 数学地基](stage0_math.md)
