# 数值与一致性规范

## 1. 量子表（2 的幂，冻结）

| 量 | 量子 | 承载 | 类型别名 |
|---|---|---|---|
| 位置 | 1/4096 m | int64 | `Numeric::PositionScalar` |
| 速率 | 1/65536 m/s | int32 | `Numeric::SpeedScalar` |
| 方向（每轴） | Q0.15 | int16 | `Numeric::DirectionAxisScalar` |
| 角速度 | 1/65536 rad/s | int32 | `Numeric::YawRateScalar` |
| 质量 | 1 g | uint32 | `Numeric::MassScalar` |
| 冲量 | 1/65536 kg·m/s | int32 | `Numeric::ImpulseScalar` |
| 功率 | 1/1024 W | int32 | `Numeric::PowerScalar` |
| 工位层位置 | 1/2^24 m（多 12 位保护位） | int64 | `Numeric::WorkingPositionScalar` |
| 重锁周期 | 60 tick（**只作用于速率与角速度**） | — | `Fixed::RelockPeriodTicks` |

量子取 2 的幂的理由：量化是乘 2^n 后舍入，**反量化是乘 2^-n，在二进制浮点里逐位无损**（|raw| ≤ 2^53），因此往返误差 100% 来自量化一步，可以精确界定。若取 1/100 这类非 2 的幂，反量化本身就会引入额外舍入。

## 2. 换算与三层表示

| 层 | 表示 | 用途 |
|---|---|---|
| 工位层 | `Numeric::WorkingState`（double 位置/速度 + 6 个残差） | tick 内计算，含误差反馈残差 |
| 状态层 | `State::CanonicalState`（48 字节定标整数） | 权威位移状态、快照、回滚、网络、哈希 |
| 交换层 | 显式字段序 + 小端的 48 字节 | 回放帧、报文、黄金向量 |

每 tick 只在 tick 边界回写一次状态层。

## 3. 误差公式与实测数字

单次量化：`|ε| ≤ q/2`，均方根 `σ = q/√12 ≈ 0.2887 q`（舍入到最近无偏；截断会留 −q/2 系统偏差）。

| 误差源 | 公式 | 10 s @60 Hz 物理率（v = 6 m/s） |
|---|---|---|
| **积分器离散偏差（Verlet）** | 恒定加速度下解析精确 | **≈ 0**（只剩量化，且不随更新率变化） |
| 速率最坏全偏置 | `N·q_v` | 0.153 mm（位置） |
| 速率随机游走 | `dt·q_v·√(N/12)` | 1.80 µm |
| 方向最坏偏置 | `v·√3·(q_dir/2)·T` | 1.59 mm |
| 位置量化本身 | `≤ q_p/2`，无记忆 | 0.122 mm |
| `RelockDown` 作用于位置（**禁止**） | `(q_p/2)·T·R/P` | 1.22 mm |
| 合计（无残差 / 有残差） | — | 2.2–3.5 mm / **0.37 mm 有界** |
| 量子死区 | `v_min = q_p·R` | 物理 60 Hz：1.46 cm/s；物理 20 Hz：0.49 cm/s |

规范 §7.2 对照（600 物理步（10 s @60 Hz））：`600/1024 = 0.586`、`600/4096 = 0.146`、`600/65536 = 0.0092` —— 与 `Fixed::WorstCaseFullBias` 一致（测试 `Quanta.NormativeWorstCaseBiasMatchesSpec`）。
规范 §7.3 对照：**该表是半隐式欧拉的口径**（`p = g·T·(T+dt)/2`，dt = 1/60 时 491.3175 m，偏差 0.8175 m）。
本实现已把位置积分改为梯形（velocity Verlet）形式，恒定加速度下解析精确：10 秒自由落体 = **490.5 m（解析解）**，
且 40/60/90/120/240 Hz 物理率给出同一结果。规范 §7.3 需要按新口径更新（偏差项消失，只剩量化）。
**已定稿（以实际情况为准）**：规范 §7.2 的「无偏随机游走」列原先取 N = 180（3 秒）而非 N = 600（10 秒），
与同表「最坏全偏置」列口径不一致（比值 0.5478 = √(180/600)）。规范该列已更正为教科书公式 `q·√(N/12)`、
N = 600，与实现一致（2 万次蒙特卡洛实测 1.0744e-4 对公式 1.0790e-4，差 0.4%）。σ 只是尺度不是界：
验收用「最坏全偏置」列与残差有界性，不用 σ。

### 3.1 实测（`ErrorBudgetTest` / `IntegratorTest` 打印，60 Hz 物理率）

| 观测量 | 实测 | 模型 |
|---|---|---|
| 位置残差峰值 | 1.218247e-04 m | q_p/2 = 1.2207e-04 m |
| 速度残差峰值 | 7.467262e-04 m/s | 随速率增长的上界（该轮约 25 m/s） |
| 速度损失：残差路径 / 朴素路径（10 秒，v₀ = 6） | 0.000183 / 0.109860 m/s | 一次重建 / 每物理步累积（模型 0.108865） |
| 死区阈值（物理 60 Hz） | 0.0146484375 m/s | q_p·R |
| 0.5 cm/s 位移（2 秒）：残差 / 朴素 | 0.010010 / 0.000000 m | 0.010000 / 0 |
| 自由落体偏差（20/60/64/128 tps） | 0.613037 / 0.408691 / 0.383301 / 0.191650 m | g·T·dt/2 |
| 随机游走 σ（N = 600，20000 次） | 1.074405e-04 | q·√(N/12) = 1.078959e-04 |

结论：**double 工位层的误差现象与 §3 的解析式全部吻合**；残差回灌把「每 tick 累积」变成「一次性且恒定有界」，
并把 1.46 cm/s 的量子死区填平。

## 4. 误差反馈残差（本设计的核心机制）

```
工位值 = 反量化(规范化状态) + 上一 tick 的残差
规范化状态 = 量化(工位值)
残差 = 工位值 − 反量化(规范化状态)
```

残差恒小于一个量子，因此**偏置不累积、死区被跨 tick 的残差累积填平**（测试 `Integrator.ResidualFeedbackRemovesQuantizationDeadZone`：0.5 cm/s 在 60 tps 下仍能推进）。
实证发现：`v = speed × dir` 的拆分表示中，方向是逐轴 Q0.15，单位方向模长最大为 32767/32768，所以**重建速度略小于 speed 标量**（6.0 m/s 的重建值是 5.99981689453125）。残差把重建后的速度守恒住：3600 tick 内既无增益也无额外损失（测试 `NoSpeedGain.WithoutAuthorizedForceSpeedIsBitIdentical`）。

## 5. 浮点与定点各自承诺什么

- **量化接口保证「表示一致」**：快照、哈希、回滚、报文逐字节可比。
- **量化接口不保证「运算一致」**：IEEE-754 只保证 `+ - * /` 与 `sqrt` 正确舍入，而 FMA 收缩、libm 超越函数、`long double` 宽度、快速数学重结合都是平台差异。内核因此在构建期钉死浮点纪律：MSVC `/fp:precise`，GCC/Clang `-ffp-contract=off -fno-fast-math`；内核内不调用任何超越函数（约束检查会拦截）。
- **浮点路径承诺**：同一二进制、同一平台内逐位可复现（回放、回滚、录像）；这对应规范 §5.2 D1–D4。
- **定点路径承诺（已落地）**：跨平台逐位一致由构造保证——状态演算全程整数，浮点只出现在每 tick 的配置项入口
  （重力、阻尼、冲量用 `FromScaledDouble` 做一次确定性换算）与规范化状态边界。黄金向量
  `FixedGoldenVectorTest` 是这条承诺的回归锁；跨三系统的 CI 比对待接入（见 TestingAndAcceptance）。

## 5.1 定点工位层

| 项 | 取值 |
|---|---|
| 位置刻度 | 1/2^24 m（比规范化状态 1/4096 m 多 12 位保护位） |
| 速度刻度 | 1/2^24 m/s |
| 阻尼因子 | Q24（乘数上界 2^32 × 2^24 = 2^56，不溢出） |
| 模长 | 先按最大分量归一化到 20 位再求平方和，避免 2^64 溢出，相对误差约 2^-20 |
| 宽整数 | **不需要**：所有中间量在 64 位内闭合（因此既不依赖 `__int128`，也不触发 CNL 的 128 位分支） |
| 冲量入口 | 由调用方（权威层）完成 §7.1 的能量预算投影；`FixedStep` 只吃已授权冲量 |

实测（与浮点路径同输入、10 秒、含周期冲量）：规范化位置的最大分歧 **< 一个位置量子**；
四档提交率的定点黄金哈希已锁定（同总时长下为同一值 `0xC38368E3FC9F236D`；浮点为 `0x62BE2DC2B4AA4CA5`），见 TestingAndAcceptance 的实测表。

## 6. 业界做法（四种模式）

| 模式 | 做法 | 证据 |
|---|---|---|
| 边界量化 + 浮点内核 | 仿真用 float/double，只在网络/快照边界量化一次 | Quake 3 协议把坐标量化到 1/8 单位；Unreal `FVector_NetQuantize / _NetQuantize10 / _NetQuantize100 / _NetQuantizeNormal`（Epic 官方 API 文档）；Unity DOTS NetCode 的 `GhostField(Quantization=…)`；Minecraft 报文「整数 + 换算因子」，量化不一致会导致客户端与服务器不同步（[MC-87565](https://mojira.dev/MC-87565)） |
| 整数 / 定点内核 | 全程定标整数 + 保护位 + 饱和 | 0 A.D. `FixedVector3D.h`（16.16）；DSP / 音频的 Q15 / Q31 与扩展累加器；C++ 提案 P0037 / P0553 与 CNL |
| 严格浮点纪律的 double lockstep | 禁 fast-math、禁 FMA 收缩、避开 libm，CI 跨平台验证 | Factorio 用 double 做确定性 lockstep，只保证同版本一致（[论坛讨论](https://forums.factorio.com/viewtopic.php?f=5&t=52747)） |
| 服务器权威 + 客户端预测 | 服务器唯一真值，量化只为带宽 | CS 的 64 tick 与 CS2、Valorant 的 128 tick |

本项目采用 ①+② 混合：状态层是定标整数（① 的表示一致性），求解器当前在 double 工位层运行（③ 的纪律），定点工位层是后续的 ②。

## 7. 物理更新率与状态提交率

两者是**独立配置**：

| 概念 | 作用 | 取值 | 默认 |
|---|---|---|---|
| **物理更新率** `PhysicsConfig::StepsPerSecond` | 决定积分步长 dt = 1/P，也就是状态演算的节奏 | 40 / 60 / 90 / 120 / 240 Hz | **60 Hz** |
| **状态提交率** `TickConfig::TicksPerSecond` | 决定多久采样/提交一次状态（网络 tick） | 20 / 60 / 64 / 128 tps | 60 tps |

调度是**闭式整数函数**，没有累加器、没有浮点、不会漂移：

```
steps(k) = floor((k + 1) · P / T) − floor(k · P / T)
```

由此得到三条性质：

1. N 个 tick 后的物理步数恒为 `floor(N·P/T)`（长程不漂移）；
2. 步数只由 `(P, T, k)` 决定，**与调用时机、帧耗时、机器负载无关**（规范 §5.2 D3 的加强版）；
3. **相同总时长、不同提交率得到相同物理步数与相同轨迹**（10 秒 @60 Hz 恒为 600 步）。

### 7.1 更新率不影响移动效果

位置积分采用梯形（velocity Verlet）形式 `p += (v_before + v_after)·dt/2`：**恒定加速度下解析精确**，
所以自由落体、跳跃弧线、冲量段的轨迹与物理更新率无关；量化误差也与更新率无关（量子恒定）。
实测：物理率 40/60/90/120/240 Hz 下，10 秒自由落体最终位置差 ≤ 1 个位置量子。

**例外（已知边界）**：物理率过低（约 < 40 Hz）时，离散施加的冲量与接触/门控开始主导误差，
轨迹会出现可感知差异。这也是建议下限 40 Hz、默认 60 Hz 的原因——与业界下限一致。

**事件时刻（唯一残留项）**：步内发生的事件（冲量、落点）按**因果约定**（floor）落在步首，因此
位移误差 `≤ |Δv|·dt`——是**一整步**而不是 dt/2：就近取整虽能把误差减半，却会让事件早于发生时刻
生效，破坏因果。实测（`IntegratorTerms.EventTimingErrorIsBoundedByOneStep`）：|Δv| = 6 m/s、
事件在 0.51375 s、10 秒后偏差 **0.0825 m @40 tps**（界 0.15）/ **0.0075 m @240 tps**（界 0.025）。
接触由 M0-B 的扫掠把 τ 精确到几何求交结果；脚本事件保持步首约定并计入误差预算。

### 7.2 业内参考值

| 系统 | 典型更新率 |
|---|---|
| Unity `FixedUpdate` | 默认 50 Hz（`fixedDeltaTime = 0.02 s`，可配） |
| Godot physics ticks | 默认 60 Hz（可配） |
| Unreal 角色移动子步 | 常见上限约 1/60 s（`MaxSimulationTimeStep` 可配） |
| 竞技 FPS 服务器 tick | 64 tps（CS:GO）/ 128 tps（CS2、Valorant） |
| Minecraft | 20 tps |

（具体以各引擎当前版本文档为准。）本项目的取法：**物理 60 Hz 起步、竞技档 90–120 Hz；提交率单独配置**。
由于 Verlet 已让重力项精确，提高物理率的收益只体现在"离散冲量与接触"上，60 → 90 Hz 是性价比拐点。

## 8. 一致性测试（已落地）

| 判据 | 测试 |
|---|---|
| 重复运行逐位一致（§5.2 D2） | `Replay.RepeatedRunsProduceIdenticalHashSequences` |
| 与调用分组无关（§5.2 D3） | `TickRateMatrix.CallGroupingDoesNotAffectResults` |
| 与注册顺序无关（§5.2 D4） | `SystemTable.ScheduleIsIndependentOfRegistrationOrder` |
| 纯函数（§5.1 A1） | `Replay.InterleavedEntitiesMatchSequentialRuns` |
| 回滚重放 | `Rollback.RestoringSnapshotReproducesIdenticalTrajectory` |
| 无全局状态（§5.2 D1） | `KernelConstraints` 静态检查 + 上述纯函数测试 |
| 能量账本 | `TickRateMatrix.EnergyLedgerNeverExceedsPerTickBudget`、`NoSpeedGain.*` |
| 数值回归锁 | `GoldenVector.ScriptedHashesAreStable`（四档提交率同值） |
