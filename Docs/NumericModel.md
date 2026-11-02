# 数值模型

Cbl 的量子、表示、误差与更新率。

## 量子

| 量 | 量子 | 类型 |
|---|---|---|
| 位置 | 1/4096 m | `Math::PositionScalar` |
| 速率 | 1/65536 m/s | `Math::SpeedScalar` |
| 方向（每轴） | Q0.15 | `Math::DirectionAxisScalar` |
| 角速度 | 1/65536 rad/s | `Math::YawRateScalar` |
| 质量 | 1 g | `Math::MassScalar` |
| 冲量 | 1/65536 kg·m/s | `Math::ImpulseScalar` |
| 功率 | 1/1024 W | `Math::PowerScalar` |
| 接触法向力 | 1/1024 N | `Contacts::ForceFractionBits = 10`；仅宿主诊断/回放，求解器用未量化 double |
| 工位层位置 | 1/2^24 m | `Math::WorkingPositionScalar` |
| 重锁周期 | 60 tick | `Math::RelockPeriodTicks` |

量子取 2 的幂：反量化乘 2^-n 在二进制浮点中精确，往返误差来自量化一步。

## 三层表示

| 层 | 表示 | 用途 |
|---|---|---|
| 工位层 | `WorkingState` / `FixedWorkingState` | tick 内计算，含误差反馈残差 |
| 状态层 | `CanonicalState`（48 字节定标整数） | 权威位移、快照、回滚、网络、哈希 |
| 交换层 | 显式字段序、小端 48 字节 | 回放帧、报文、黄金向量 |

## 误差

单次量化：`|ε| ≤ q/2`，`σ = q/√12`。

| 源 | 公式 |
|---|---|
| 速率最坏偏置 | `N·q_v` |
| 速率随机游走 | `dt·q_v·√(N/12)` |
| 方向最坏偏置 | `v·√3·(q_dir/2)·T` |
| 位置量化 | `≤ q_p/2` |
| 量子死区 | `v_min = q_p·R` |

误差反馈残差：

~~~
工作值     = 反量化(状态) + 上一 tick 残差
规范化状态 = 量化(工作值)
残差       = 工作值 − 反量化(规范化状态)
~~~

残差小于一个量子，跨 tick 累积填平死区。

## 更新率

| 概念 | 作用 | 取值 |
|---|---|---|
| 物理更新率 `StepsPerSecond` | 积分步长 dt = 1/P | 40 / 60 / 90 / 120 / 240 Hz，默认 60 |
| 状态提交率 `TicksPerSecond` | 状态采样/网络 tick | 20 / 60 / 64 / 128 tps，默认 60 |

调度：

~~~
steps(k) = floor((k + 1) * P / T) - floor(k * P / T)
~~~

N 个 tick 后的物理步数为 `floor(N*P/T)`；步数由 `(P, T, k)` 决定。

## 浮点与定点

| 路径 | 保证 |
|---|---|
| 浮点 | 同一二进制、同一平台逐位可复现；构建期固定 `/fp:precise` 或 `-ffp-contract=off -fno-fast-math` |
| 定点 | 状态演算全程整数；跨平台逐位一致由固定量子与整数运算保证 |
| 量化接口 | 快照、哈希、回滚、报文逐字节可比 |
| 运算接口 | 平台差异由构建期浮点纪律与定点路径约束 |

定点工位层刻度：位置 1/2^24 m、速度 1/2^24 m/s、阻尼 Q24、模长按最大分量归一化到 20 位。

## 单位与量纲

宿主约定 `HostConvention` 的单位换算按量纲拆分，不能对一个“通用向量”统一乘长度尺度：

| 量 | 长度幂 | 说明 |
|---|---|---|
| 位置、速度、加速度、力、冲量 | 1 | 1 宿主长度 = Num/Den m |
| 力矩、角冲量、能量、功率 | 2 | 换算因子 (Num/Den)^2 |
| 角速度、角加速度、质量、时间 | 0 | 不随长度尺度变化 |

旧 `TransformPseudoVector*` 只适用于长度一次方；角速度必须用 `TransformAngularVelocity*`，
力矩/角冲量用 `TransformTorque*` / `TransformAngularImpulse*`。Unreal cm 约定下，
1 N·m = 10^4 宿主扭矩单位；在 1/2^24 原始域里除不尽，往返误差至多一个宿主扭矩量子。

## 法向力求解

`BudgetPoint::NormalForceRaw` 是 1/1024 N 的**诊断视图**。实际求解使用
`ComputeNormalLoadNewtons` 的未量化值；`BudgetModel::Equilibrium` 则用静力 QP 同时满足
合力/合力矩平衡与摩擦锥（见 [math-verification.md](Research/math-verification.md)）。QP 的目标与速度
无关，因此该档在静力冲量之外**另行**补一份按几何接触点等分的 `m·max(0, −v_n)` 入射吸收；速度为零时
该项恒为零，静力平衡逐位不变。
