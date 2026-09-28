# 数值模型与一致性

> **适用范围**：`Cbl/` 的量子选择、三层表示、误差模型，以及浮点与定点两条路径各自承诺什么。
> **权威性**：说明性——量子与默认值是规范条款（[CBL架构实现规范.md](../CBL架构实现规范.md) 附录 A、§7.2），本文只解释与推导。
> **状态**：与 M0 实现一致；本文不含实测数字，实测一律见 [Testing.md](Testing.md)。
> **最后核对**：2026-09-28，逐条对照 `Cbl/Math/` 与 `Cbl/Core/Physics/`。
> **相关文档**：模块与依赖 [KernelArchitecture.md](KernelArchitecture.md)、数值留痕 [ImplementationNotes.md](ImplementationNotes.md)、业界参照 [Research/IndustryPractice.md](Research/IndustryPractice.md)。
> **维护约定**：公式与推导写在这里；观测量、阈值与实测表写在 [Testing.md](Testing.md)，两处不复制。

## 1. 量子表（2 的幂，已冻结）

| 量 | 量子 | 承载 | 类型别名 |
|---|---|---|---|
| 位置 | 1/4096 m | int64 | `Math::PositionScalar` |
| 速率 | 1/65536 m/s | int32 | `Math::SpeedScalar` |
| 方向（每轴） | Q0.15 | int16 | `Math::DirectionAxisScalar` |
| 角速度 | 1/65536 rad/s | int32 | `Math::YawRateScalar` |
| 质量 | 1 g | uint32 | `Math::MassScalar` |
| 冲量 | 1/65536 kg·m/s | int32 | `Math::ImpulseScalar` |
| 功率 | 1/1024 W | int32 | `Math::PowerScalar` |
| 接触法向力 | 1/1024 N | int32 | `Contacts::ForceFractionBits = 10` |
| 工位层位置 | 1/2^24 m（比状态层多 12 位保护位） | int64 | `Math::WorkingPositionScalar` |
| 重锁周期 | 60 tick（**只作用于速率与角速度**） | — | `Math::RelockPeriodTicks` |

**为什么取 2 的幂**：量化是乘 2^n 后舍入，反量化是乘 2^-n，而乘 2^-n 在二进制浮点里逐位无损
（|raw| ≤ 2^53 时）。于是往返误差 100% 来自量化这一步，可以精确界定。若取 1/100 这类非 2 的幂，
反量化本身就会引入额外舍入，误差模型立刻变成两条来源。

## 2. 三层表示

| 层 | 表示 | 用途 |
|---|---|---|
| 工位层 | `Physics::WorkingState`（double 位置 / 速度 + 6 个残差）或 `Physics::FixedWorkingState`（全整数） | tick 内计算，含误差反馈残差 |
| 状态层 | `Physics::CanonicalState`（48 字节定标整数；规范名 `MomentumState`） | 权威位移状态、快照、回滚、网络、哈希 |
| 交换层 | 显式字段序 + 小端的 48 字节 | 回放帧、报文、黄金向量 |

每 tick 只在 tick 边界回写一次状态层。交换层与内存布局解耦：序列化按字段显式写出小端字节，
不整块搬运结构体，否则编译器填充与字节序都会渗进协议。

## 3. 误差模型

单次量化：`|ε| ≤ q/2`，均方根 `σ = q/√12 ≈ 0.2887 q`（舍入到最近是无偏的；截断会留下 −q/2 的系统偏差）。

| 误差源 | 公式 | 说明 |
|---|---|---|
| 积分器离散偏差（梯形 / Verlet） | 恒定加速度下解析精确 | 只剩量化，且**不随更新率变化** |
| 速率最坏全偏置 | `N·q_v` | N 为物理步数；偏置方向一致，线性累积 |
| 速率随机游走 | `dt·q_v·√(N/12)` | 教科书公式；见下方「已更正的列」 |
| 方向最坏偏置 | `v·√3·(q_dir/2)·T` | 逐轴 Q0.15 的三个分量同向时最坏 |
| 位置量化本身 | `≤ q_p/2`，无记忆 | 每个 tick 独立，不累积 |
| `RelockDown` 作用于位置（**禁止**） | `(q_p/2)·T·R/P` | 单向漂移；内核因此只对速率与角速度重锁 |
| 量子死区 | `v_min = q_p·R` | 每物理步的位移小于半个位置量子时，朴素路径完全不推进 |

**已更正的列**：规范 §7.2 的「无偏随机游走」列原先取 N = 180（3 秒）而不是 N = 600（10 秒），
与同表「最坏全偏置」列口径不一致（比值 0.5478 = √(180/600)）。该列已更正为 N = 600 的教科书公式，
与实现一致。σ 只是尺度而不是界：验收用「最坏全偏置」列与残差有界性，不用 σ。

**实测**：全部观测量的实测值、模型对照与阈值在 [Testing.md](Testing.md)（误差预算表）。
本文不复制这些数字——它们会随实现与机器变化。

## 4. 误差反馈残差

```
工位值     = 反量化(规范化状态) + 上一 tick 的残差
规范化状态 = 量化(工位值)
残差       = 工位值 − 反量化(规范化状态)
```

残差恒小于一个量子，因此**偏置不累积、死区被跨 tick 的残差累积填平**：0.5 cm/s 这种
「每物理步位移小于半个位置量子」的速度在 60 tps（ticks per second，状态提交率）下仍能推进，而朴素路径会原地不动。

**为什么必须这样做**：`v = speed × dir` 的拆分表示中，方向是逐轴 Q0.15，单位方向模长最大为
32767/32768，所以重建速度略小于 speed 标量（6.0 m/s 的重建值是 5.99981689453125）。若每个物理步
都从量化状态重建速度，这份损失会逐步累积；残差把重建后的速度守恒住：3600 tick 内既无增益也无额外损失。

## 5. 浮点与定点各自承诺什么

- **量化接口保证「表示一致」**：快照、哈希、回滚、报文逐字节可比。
- **量化接口不保证「运算一致」**：IEEE-754 只保证 `+ - * /` 与 `sqrt` 正确舍入，而 FMA 收缩、
  libm 超越函数、`long double` 宽度、快速数学的重结合都是平台差异。内核因此在构建期钉死浮点纪律：
  MSVC `/fp:precise`，GCC/Clang `-ffp-contract=off -fno-fast-math`；内核内不调用任何超越函数。
- **浮点路径承诺**：同一二进制、同一平台内逐位可复现（回放、回滚、录像），对应规范 §5.2 D1–D4。
- **定点路径承诺**：跨平台逐位一致由构造保证——状态演算全程整数，浮点只出现在每 tick 的配置项入口
  （重力、阻尼、冲量用一次确定性换算）与规范化状态边界。回归锁是定点黄金向量（`GoldenVector.ScriptedHashesAreStable`，CI 过滤键 `GoldenVector.*TFixedStepper`），
  CI 在 ubuntu / windows / macos 上各跑一次并与同一硬编码哈希比对，因此「跨平台逐位一致」有外部证据。

### 5.1 定点工位层的刻度选择

| 项 | 取值 |
|---|---|
| 位置刻度 | 1/2^24 m（比状态层 1/4096 m 多 12 位保护位） |
| 速度刻度 | 1/2^24 m/s |
| 阻尼因子 | Q24（乘数上界 2^32 × 2^24 = 2^56，不溢出） |
| 模长 | 先按最大分量归一化到 20 位再求平方和，避免 2^64 溢出，相对误差约 2^-20 |
| 宽整数 | **不需要**：所有中间量在 64 位内闭合（既不依赖 `__int128`，也不触发 CNL 的 128 位分支） |
| 冲量入口 | 由调用方（权威层）完成 §7.1 的能量预算投影；定点积分器只吃已授权冲量 |

这与规范 §16.6 的结论一致：定点路径的中间量在 64 位内闭合、只用整数与饱和舍入。

## 6. 物理更新率与状态提交率

两者是**独立配置**，混用会破坏「更新率不改变移动效果」：

| 概念 | 作用 | 取值 | 默认 |
|---|---|---|---|
| **物理更新率** `StepsPerSecond` | 决定积分步长 dt = 1/P，也就是状态演算的节奏 | 40 / 60 / 90 / 120 / 240 Hz | **60 Hz** |
| **状态提交率** `TickConfig::TicksPerSecond` | 决定多久采样 / 提交一次状态（网络 tick） | 20 / 60 / 64 / 128 tps | 60 tps |

调度是**闭式整数函数**，没有累加器、没有浮点、不会漂移：

```
steps(k) = floor((k + 1) · P / T) − floor(k · P / T)
```

由此得到三条性质：

1. N 个 tick 后的物理步数恒为 `floor(N·P/T)`（长程不漂移）；
2. 步数只由 `(P, T, k)` 决定，**与调用时机、帧耗时、机器负载无关**（规范 §5.2 D3 的加强版）；
3. **相同总时长、不同提交率得到相同物理步数与相同轨迹**（10 秒 @60 Hz 恒为 600 步）。

### 6.1 更新率不影响移动效果

位置积分采用梯形（velocity Verlet）形式 `p += (v_before + v_after)·dt/2`：**恒定加速度下解析精确**，
所以自由落体、跳跃弧线、冲量段的轨迹与物理更新率无关；量化误差也与更新率无关（量子恒定）。

**例外（已知边界）**：物理率过低（约 < 40 Hz）时，离散施加的冲量与接触 / 门控开始主导误差，
轨迹会出现可感知差异。这也是建议下限 40 Hz、默认 60 Hz 的原因。

**事件时刻（唯一残留项）**：步内发生的事件（冲量、落点）按**因果约定**（floor）落在步首，
因此位移误差 `≤ |Δv|·dt`——是**一整步**而不是 dt/2：就近取整虽能把误差减半，
却会让事件早于发生时刻生效，破坏因果。接触由扫掠把 τ 精确到几何求交结果；
脚本事件保持步首约定并计入误差预算。业界更新率参照值见
[Research/IndustryPractice.md](Research/IndustryPractice.md)。

## 7. 一致性测试（判据与测试名）

| 判据 | 测试 |
|---|---|
| 重复运行逐位一致（§5.2 D2） | `Replay.RepeatedRunsProduceIdenticalHashSequences` |
| 与调用分组无关（§5.2 D3） | `TickRateMatrix.CallGroupingDoesNotAffectResults` |
| 与注册顺序无关（§5.2 D4） | `SystemTable.ScheduleIsIndependentOfRegistrationOrder` |
| 纯函数（§5.1 A1） | `Replay.InterleavedEntitiesMatchSequentialRuns` |
| 回滚重放 | `Rollback.RestoringSnapshotReproducesIdenticalTrajectory` |
| 无全局状态（§5.2 D1） | 静态约束检查 + 上述纯函数测试 |
| 每物理步能量账本 | `TickRateMatrix.EnergyLedgerNeverExceedsPerStepBudget` |
| 无授权不增益 | `NoSpeedGain.WithoutAuthorizedForceSpeedIsBitIdentical` |
| 残差填平死区 | `ErrorBudget.ResidualFeedbackRemovesDeadZone` |
| 数值回归锁 | `GoldenVector.ScriptedHashesAreStable`（四档提交率同值） |
| 误差预算公式对照 | `Quanta.NormativeWorstCaseBiasMatchesSpec` |

测试怎么跑、每个套件多少条用例、阈值是多少，见 [Testing.md](Testing.md)。
