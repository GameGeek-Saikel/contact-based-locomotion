# 测试与验收

> **适用范围**：内核（`Cbl/`）、宿主适配器（`Demo/Host/Geometry`）与 Demo 的测试套件、验收判据与 CI 门禁。
> **权威性**：说明性——验收条款在 [CBL架构实现规范.md](../CBL架构实现规范.md) §5.2、§17、§18；本文给运行方式、现状与实测。
> **状态**：M0 退出门槛已通过；套件与小节明细见附录 A，编译与格式化门禁见 [BuildGates.md](BuildGates.md)。
> **最后核对**：2026-09-28，逐文件统计 `Test/**/*.cpp` 的 `TEST(...)` 并对照 `Build/out/dev` 的 ctest 注册结果。
> **相关文档**：门禁脚本 [BuildGates.md](BuildGates.md)、性能预算 [PerformanceBudget.md](PerformanceBudget.md)、依赖政策 [Dependencies.md](Dependencies.md)。
> **维护约定**：**本文件是全仓库唯一写测试条数与实测数字的地方**；其它文档只引用，不复制数值。

## 本章导航

- §1 运行方式与数字口径（含「336 条」是怎么数出来的）。
- §2 套件清单（套件 / 文件 / 用例数），明细见附录 A。
- §3 验收矩阵：规范条款 → 现状。
- §4 M0 退出门槛的验收证据（搜索器攻击、连跳三档、D1–D5）。
- §5 误差预算实测表。
- §6 CI 门禁：三个作业与一条可容忍失败的基准 smoke。
- 附录 A 套件明细；附录 B 变更流程。

## 1. 运行方式与数字口径

```powershell
# MSVC 门禁：配置 + 构建 + 测试（自动导入 MSVC 环境；依赖已入库，不需要联网）
pwsh -ExecutionPolicy Bypass -File Scripts/build.ps1 -Action All

# clang 门禁：与 CI 的 GCC/clang 同口径的 GNU 严格集，覆盖 Cbl/ + Test/ + Bench/
pwsh -ExecutionPolicy Bypass -File Scripts/build-clang.ps1 -Action All

# 只跑测试（需要 CMake 官方发行版的 ctest 在 PATH 上）
ctest --test-dir Build/out/dev --output-on-failure
```

**数字口径**：ctest 通过 GoogleTest 的用例发现机制注册，**一个 `TEST(...)` 用例 = 一条 ctest 测试**；
静态检查与基准 smoke 各占一条（状态提交率 ticks per second，tps 只影响提交节奏，不影响用例数）。当前工作树注册 **336 条**（`CBL_BUILD_BENCH=ON` 时）：

| 来源 | 条数 | 说明 |
|---|---|---|
| `CBLKernelTests` | 290 | 内核主体，含宿主一致性 28 条 |
| `CBLAcceptanceTests` | 36 | M0 退出门槛验收（独立目标，不改既有 300 条） |
| `CBLFrameworkTests` | 6 | C++20 与数据块布局的健全性检查 |
| `CBLCAbiCSmoke` | 1 | 由 C 编译器编译的纯 C 烟雾测试 |
| `KernelConstraints` | 1 | `cmake -P` 静态检查：禁用构造、文件头约定、依赖白名单 |
| `SourcePatterns` | 1 | PowerShell 源码模式扫描：`[[nodiscard]] void`、死常量 |
| `CBLKernelBenchContact` | 1 | 接触负载 smoke，仅在 `CBL_BUILD_BENCH=ON` 时注册 |

`CBL_BUILD_BENCH` 默认 `OFF`（因此默认构建是 **335 条**），而 CI 的 `tests` 作业显式打开它并断言 `CBLKernelBenchContact` 已注册，所以 CI 跑的是 **336 条**。
**这些数字会随代码变化**：引用时写「见 [Testing.md](Testing.md)」，不要复制到其它文档。

## 2. 套件清单

| 套件（ctest 前缀） | 文件 | 用例数 |
|---|---|---|
| `Framework` | `Test/Framework/FrameworkSanityTest.cpp` | 6 |
| `KernelDependencies` | `Test/Framework/KernelDependencyTest.cpp` | 5 |
| `Quantization` / `Quanta` | `Test/Fixed/QuantizationTest.cpp` | 11 |
| `FixedMath` | `Test/Fixed/FixedMathTest.cpp` | 6 |
| `CanonicalState` | `Test/State/CanonicalStateTest.cpp` | 10 |
| `TickConfig` / `TickClock` | `Test/Time/TickClockTest.cpp` | 9 |
| `StepSchedule` | `Test/Time/StepScheduleTest.cpp` | 7 |
| `EnergyBudget` | `Test/Impulse/EnergyBudgetTest.cpp` | 6 |
| `Integrator` | `Test/Impulse/IntegratorTest.cpp` | 9 |
| `IntegratorTerms` | `Test/Impulse/IntegratorTermsTest.cpp` | 5 |
| `FixedIntegrator` | `Test/Impulse/FixedIntegratorTest.cpp` | 6 |
| `FixedGoldenVector` | `Test/Consistency/FixedGoldenVectorTest.cpp` | 2 |
| `GoldenVector` | `Test/Consistency/GoldenVectorTest.cpp` | 1 |
| `NoSpeedGain` | `Test/Consistency/NoSpeedGainTest.cpp` | 2 |
| `Replay` | `Test/Consistency/ReplayTest.cpp` | 3 |
| `Rollback` | `Test/Consistency/RollbackTest.cpp` | 1 |
| `TickRateMatrix` | `Test/Consistency/TickRateMatrixTest.cpp` | 3 |
| `ErrorBudget` | `Test/Consistency/ErrorBudgetTest.cpp` | 6 |
| `ComponentSchema` | `Test/Ecs/ComponentSchemaTest.cpp` | 4 |
| `SystemTable` | `Test/Ecs/SystemTableTest.cpp` | 7 |
| `ConformanceKit` | `Test/Ecs/ConformanceKitTest.cpp` | 2 |
| `AuthorityArbitration` | `Test/Authority/AuthorityArbitrationTest.cpp` | 20 |
| `CblAbi` | `Test/Capi/CblAbiTest.cpp` | 9 |
| `CBLCAbiCSmoke` | `Test/Capi/cbl_abi_c_test.c` | 1 |
| `ContactContract` | `Test/Contact/ContactContractTest.cpp` | 39 |
| `ContactBudget` | `Test/Contact/ContactBudgetTest.cpp` | 8 |
| `ImpulseSolve` | `Test/Contact/ImpulseSolveTest.cpp` | 13 |
| `PeerCoupling` | `Test/Contact/PeerCouplingTest.cpp` | 10 |
| `PodPadding` | `Test/Contact/PodPaddingTest.cpp` | 9 |
| `Slide` | `Test/Contact/SlideTest.cpp` | 21 |
| `SupportFrame` | `Test/Contact/SupportFrameTest.cpp` | 28 |
| `HostAnalytic` | `Test/Host/AnalyticScenariosTest.cpp` | 15 |
| `HostAdversarial` | `Test/Host/AdversarialGeometryTest.cpp` | 4 |
| `HostInvariant` | `Test/Host/InvariantEndToEndTest.cpp` | 4 |
| `HostReplay` | `Test/Host/ContactReplayTest.cpp` | 2 |
| `HostConvention` | `Test/Host/ConventionConsistencyTest.cpp` | 3 |
| `BunnyHop` / `SearcherAttack` / `Robustness` / `SpecAcceptance` | `Test/Acceptance/` | 3 / 13 / 9 / 11 |

测试目录名沿用**开发计划的分组**（`fixed`、`state`、`impulse`、`consistency`、`contact`、`authority`），
与 `Cbl/` 的新模块目录不必同名；模块名到测试文件的关系见下表与附录 A。

| 内核模块 | 对应测试目录 / 文件 |
|---|---|
| `Math/` | `Test/Fixed/`（`QuantizationTest`、`FixedMathTest`） |
| `Physics/` | `Test/State/`、`Test/Impulse/`、`Test/Consistency/` |
| `Contacts/` | `Test/Contact/` |
| `Locomotion/` | `Test/Authority/` |
| `Replay/` | `Test/Consistency/`（哈希、回放、黄金向量） |
| `Ecs/` | `Test/Ecs/` |
| `Time/` | `Test/Time/` |
| `Abi/` | `Test/Capi/` |
| `Demo/Host/Geometry` | `Test/Host/`（宿主一致性套件） |

## 3. 验收矩阵（规范条款 → 现状）

| 条款 | 判据 | 现状 |
|---|---|---|
| §5.2 D1 | `Step` 无全局状态读写 | ✅ 静态检查 + 纯函数测试 |
| §5.2 D2 | 同一输入序列重复产出相同状态序列 | ✅ N = 100 折叠哈希一致 |
| §5.2 D3 | 渲染帧率 / 调用分组变化不影响位移 | ✅ 调用分组无关测试（内核不含渲染概念） |
| §5.2 D4 | 仲裁结果与注册顺序无关 | ✅ 系统表排序测试 + `AuthorityArbitration` 5 种输入顺序哈希比对 |
| §5.2 D5 | `Cbl/` 可无引擎编译 | ✅ 内核不链接任何引擎或第三方运行时（白名单断言） |
| §4 步骤 5.7 | collide-and-slide 位移（宿主扫掠 + 状态机） | ✅ 无命中直行、单面 / 双面投影滑行、τ 子步、薄墙无隧穿、`MaxSlides` 超限有界裁剪（`SlideTest`） |
| §4 步骤 5.8 | `TeleportEvent` 置位 + 终点校验 + 重钳制 | ✅ 宿主给出终点结论，内核确定性应用；`Blocked` 不静默传送（`SlideTest`） |
| §14.1 A-2 | 碰撞查询与扫掠次数可测 | ✅ `DisplacementLedger::SweepCount` 恒等于宿主扫掠次数（`SlideTest`） |
| 逐位可比（N10 / 接触日志） | 同一内容 ⇒ 逐位相同字节（无隐式填充） | ✅ `PodPaddingTest` 垃圾背景 0xCD/0xAB 枚举 34 个 POD（Plain Old Data，纯数据）；`ContactContract` 对快照做整字节确定性 |
| §7.1 | 能量预算投影 | ✅ 恰好用尽 / 刹车归零（`EnergyBudgetTest`） |
| §4 步骤 5.3 | 接触预算：`perPoint` / `N_total` / `F_traction` / 两模型 / 迟滞 | ✅ `ContactBudgetTest` |
| §4 步骤 5.4 | 冲量加总（执行器上限 + 摩擦锥） | ✅ 锥恰好 `μ·Jn` 饱和、`F_max·dt` 上限、按 `ContactKey` 升序确定性归约（`ImpulseSolveTest`） |
| §4 步骤 5.5 | 接触冲量接入能量预算投影 | ✅ 只约束主动通道；被动约束反力不投影；空接触路径与 `Step` 逐位相同 |
| §9.4 / §9.5 | 接触驱动型的牵引预算与消耗源 | ✅ `F_traction = Σ μ_k·N_k` 与四类消耗记账 |
| §9.9 / §15.2 | 力旋量加总与分配 | ✅ `ContactWrench { J, T }` 区分主动 / 被动分量 |
| D13 / N19–N21 | 对等耦合三档与「位置可推演、速度不可」 | ✅ `PeerCouplingTest`；结果类型无任何速度字段 |
| §7.2 | 量化表 | ✅ 最坏全偏置 = tick 数 × 量子；随机游走列已更正（见 [NumericModel.md](NumericModel.md)） |
| §7.3 | 积分器精度 | ✅ 解析解 490.5 m（梯形 / Verlet；规范旧的 491.3175 m 是半隐式欧拉口径） |
| §7.5 / S6 | 搜索器攻击 | ✅ 完整搜索（`SearcherAttack`）：确定性爬山 + 显式预算 |
| §12.1 / S2 | 连跳三档数值 | ✅ 三档保留率与模型偏差 ≤ 0.004 个百分点；四档提交率跳跃高度极差 0%（`BunnyHop`） |
| §13.6 / S3 | 脚滑指标进 CI | ✅ 指标与 ±5% 报警进 CI；动画侧接入属 M2 |
| §14 / S7 | 性能预算 A-1–A-4 | ⬜ 属 M1 宿主接入（S7 需要 §14.2 的宿主基线） |
| §18 S1 | 三角色同一数据格式 | ✅ 代码审查 + 双角色可执行代理（`SpecAcceptance`） |
| §18 S4 | 六足推腿转向为涌现 | ⬜ 属 M3 非人形切片；内核尚无「接触力旋量 → 角速度积分」通道 |
| §18 S5 | 能量账本拦截速度挂 | ✅ 授权内 ΔE = P·dt 放行、无授权 +0.5 m/s 被账本发现（`SpecAcceptance`） |
| 更新率不改变移动效果 | `IntegratorTest` / `FixedIntegratorTest` | ✅ 物理率 40/60/90/120/240 Hz 下 10 秒自由落体位置差 ≤ 1 个位置量子 |
| 提交率不改变物理 | `TickRateMatrixTest` / `StepScheduleTest` | ✅ 20/60/64/128 tps 同总时长得到相同物理步数与相同状态哈希 |
| 跨平台逐位一致 | 定点路径黄金向量 + 三系统比对 | ✅ 已接入：CI 的 `Fixed-point golden vectors` 步骤在 ubuntu / windows / macos 上跑 `FixedGoldenVector.ScriptedHashesAreBitExact`，四档提交率都与硬编码哈希 `0xC38368E3FC9F236D` 逐位相等 |

## 4. M0 退出门槛的验收证据

规范 §17 给 M0 的退出门槛是三条：**搜索器攻击测试通过、一致性 D1–D5 全过、三档连跳数值复现**。
下面逐条给出「方法 → 实测 → 阈值 → 结论」；确属 M1/M2/M3 的条目明确标注不在 M0 范围。
数据来自 `CBLAcceptanceTests`（36 条，全部确定性、可重复）。

### 4.1 S6 搜索器攻击（§7.5 / §18 S6）

| 项 | 值 |
|---|---|
| 搜索器 | 确定性 (1+1) 爬山：在 6 维整数攻击向量上单字段变异，固定 LCG 种子；同种子、同预算 ⇒ 逐位相同 |
| 预算 | 352 次评估（授权 64×10 s + 16×60 s、能量 64×60 s、接触 64×10 s + 16×60 s、量子 64×10 s、对等 64×10 s）+ 3600 步账本恒等式 |
| 攻击面 | ① 授权伪造 / 复用（`Always`、`VMaxOnly`、`SharedAir`、`Own` 零预算、重复 `ActId`、越界 priority、全掩码、`Set`）；② 能量预算边界；③ 量纲与饱和；④ 接触层（伪造键、极大穿透、轴向非单位法线、τ 越界、负穿透）；⑤ 对等耦合外推 |
| 实测 `max_gain` | **3.90625e-4 m/s over 60 s**（契约内、零授权、静止支撑面、竖直接触） |
| 阈值 | < 1e-3 m/s over 60 s |
| 结论 | ✅ 通过；契约内搜索从未超过阈值 |
| 能量账本恒等式 | 每步 `KE_after ≤ KE_before + P·dt + 1e-9`，3600 步最大越界 **7.88e-12 J** |

**契约外输入的实测发现**（不计入 S6 的 `max_gain`，属宿主信任边界或量程之外，如实汇报）：

| # | 输入 | 实测 | 分析 |
|---|---|---|---|
| F1 | 非有限冲量（NaN / Inf） | ✅ 已修复：入口拒绝并置 `NonFiniteRejected` | 非有限不是物理量，比较与缩放都不可信，整条剔除 |
| F2 | 轻角色（0.1–10 kg） | 0.1 kg → 0.267 m/s；1 kg → 0.0258 m/s；80 kg → 1.46e-4 m/s | 支撑法向力按 1/1024 N 量化而介质重力不量化，残余加速度 ≤ `0.5/(1024·m)` m/s²，worst-case 需 `m > 29.3 kg` |
| F3 | 1e6 kg（超出 0.1–1e5 kg 量程） | 10 秒 77.13 m/s | `m·g = 9.81e6 N` 超过力量子 int32 上界（≈ 2.097e6 N）⇒ 法向力饱和 |
| F4 | 朝下的接触法线 | ✅ 已修复：`dot(n, up) <= 0` 被剔除并置 `NormalRejected` | 门控只看方向符号，正向场景分配逐位不变 |
| F5 | 动态表面（表面速度 1 m/s） | 水平增益 1.000 m/s = 表面速度 | 摩擦把角色带向表面速度，属 §7.4 的 `ΣW_ext`，有界于表面速度本身 |

F1 与 F4 是验收套件自己挖出并已修复的健壮性缺陷，回归锁在 `Robustness`（9 条）：
两个黄金哈希与三条 ABI 哈希在修复后保持不变。

### 4.2 S2 连跳三档与提交率一致性（§12.1）

输入时刻约定：物理恒为 60 Hz；脚本输入只在**提交 tick 边界**采样，t 时刻请求的跳跃作用于
`jump_step = start_step(min{k : floor(k·P/T) ≥ round(t·P)})`。另有一条对照把跳跃钉在固定物理步上。

| 档 | A_landing | t_windup | 实测保留率 | 模型保留率 | 偏差（百分点） | 实测减速度 (m/s²) |
|---|---|---|---|---|---|---|
| 无连跳 | 0.8 | 100 ms | 0.1794 | 0.1794 | 0.0006 | 6.1818 |
| 有限连跳 | 0.3 | 50 ms | 0.6639 | 0.6639 | 0.0021 | 6.1836 |
| 经典连跳 | 0.0 | 16.7 ms | 0.9828 | 0.9828 | 0.0032 | 6.1915 |

模型 `μ_eff·g = 6.18 m/s²`；实测减速度是内核接触摩擦在材质 Q0.15 = round(6.18/9.81·32768) 下的实测值。

| 提交率 | `jump_step` | 起跳水平速度 (m/s) | 跳跃高度 (m) | 飞行时间 (s) | 保留率 |
|---|---|---|---|---|---|
| 20 tps | 3 | 5.690637 | 0.883057 | 0.833333 | 0.9484 |
| 60 tps | 1 | 5.896625 | 0.883057 | 0.833333 | 0.9828 |
| 64 tps | 1 | 5.896625 | 0.883057 | 0.833333 | 0.9828 |
| 128 tps | 1 | 5.896625 | 0.883057 | 0.833333 | 0.9828 |

| 量 | 实测极差 | 阈值 | 结论 |
|---|---|---|---|
| 跳跃高度 | 0.000% | ≤ 5% | ✅ |
| 飞行时间 | 0.000% | ≤ 5% | ✅ |
| 起跳水平速度（保留率） | 3.493% | ≤ 5% | ✅（20 tps 只能把跳跃排到第 3 个物理步，多 2 步风阻——这是 tick 边界采样本身的量化） |
| 固定物理步输入对照 | 0.000%（逐位相同 5.896624853 m/s、0.883056641 m） | 逐位相同 | ✅ |

### 4.3 §18 其余条目与 §5.2 D1–D5

| 条目 | 实测 | 阈值 | 结论 |
|---|---|---|---|
| S1 三角色同一数据格式 | 人形（`LoadShare`，1 点）`N_total` = 784.80 N；六足（`StaticallyDeterminate`，6 点）4708.80 N | 数据驱动、无类型分支 | ✅ |
| S3 距离比进 CI | 6/6 → 1.000 不报；6/5.5 → 1.091 报；5/4 → 1.250 报；6/3 → 2.000 报 | > 5% 报警 | ✅（动画侧属 M2） |
| S4 推腿转向涌现 | 600 步后 `YawRate` 不变（131072 → 131072） | 改变推力分布即改变角速度 | ⬜ 不在 M0 范围（M3） |
| S5 账本拦截速度挂 | 授权内 ΔE = 8.333333333 J = P·dt 放行；无授权 ΔE = 50 J 被发现 | `KE_after ≤ KE_before + P·dt` | ✅ |
| S7 位移层增量 | 需要 §14.2 的宿主基线 | ≤ +50% 且 ≤ 总成本 +10% | ⬜ 不在 M0 范围（M1） |
| D1 无全局状态 | 哈希 `0xAC496F3C0EBC6DE7` 两次相同 | 逐位相同 | ✅ |
| D2 重复 N 次 | 600 步序列重复 100 次，折叠哈希 `0x78765AE8B330C883` | 100/100 相同 | ✅ |
| D3 分组无关 | 20/60/64/128 tps 各跑 1 秒，位置 Z 全部 `-3.905029297 m` | 逐位相同 | ✅ |
| D4 顺序无关 | 4 个候选的 4 种输入顺序，折叠哈希全部 `0x5729DC5A6932C513` | 逐位相同 | ✅ |
| D5 无引擎可编译 | 只链 `CBL::Kernel` 与无引擎参考适配器 | 无引擎依赖 | ✅ |

**规范空白**（待补条款集中在 [Roadmap.md](Roadmap.md)）：非有限输入的拒绝语义、配重模型的方向感知、
S6 阈值与力量子的质量相关性、动态表面与「无外部冲量」的关系，都已在实现中冻结但尚未写成规范正文。

## 5. 误差预算实测

数据来源：`ErrorBudgetTest` / `IntegratorTest` / `IntegratorTermsTest` / `FixedIntegratorTest` 的打印，60 Hz 物理率。

| 观测量 | 实测 | 模型 / 上界 | 结论 |
|---|---|---|---|
| 位置残差峰值 | 1.218247e-04 m | q_p/2 = 1.2207e-04 m | ≤ 半个位置量子 |
| 速度残差峰值 | 7.467262e-04 m/s | q_v/2 + v·√3·q_dir/2（该轮加速到约 25 m/s） | 与速率相关的上界内 |
| 速度损失：残差路径 | 0.000183 m/s（0.003%） | 一次方向重建误差 = v/32768 | 只损失一次，之后不再累积 |
| 速度损失：朴素路径 | 0.109860 m/s（1.83%） | 6.0·(1 − (32767/32768)^600) = 0.108865 | 每个物理步掉一份方向重建损失 |
| 死区阈值（物理 60 Hz） | 0.0146484375 m/s | q_p·R | 与公式一致 |
| 0.5 cm/s 位移（残差 / 朴素，2 秒） | 0.010010 / 0.000000 m | 0.010000 / 0 | 死区被残差填平 |
| 自由落体（40/60/90/120/240 Hz） | 浮点全部 490.500000000 m（0 量子差异）；定点 ≤ 1 量子 | 解析解 490.5 m | 梯形积分与更新率无关 |
| 逐项精确性（持续加速度 / 步首冲量 / 阻尼） | 解析解 490.500000000 m；冲量 Δp = 0.083251953 m；k·dt = 16.667 时速率 = 1/(1+k·dt) | 三类力各自的离散原式 | ✅ |
| 事件时刻误差（事件 0.51375 s，Δv = 6 m/s） | 0.0825 m @40 tps（界 0.15）/ 0.0075 m @240 tps（界 0.025） | ≤ \|Δv\|·dt（因果约定） | ✅ |
| 定点 vs 浮点分歧（同物理冲量，20 秒） | 0.000244141 m = 1 个位置量子 | 纯量化差异 | ✅ |
| 黄金哈希（10 秒、物理 60 Hz） | 浮点 `0x62BE2DC2B4AA4CA5`；定点 `0xC38368E3FC9F236D`（四档提交率同值） | 提交率不改变物理 | ✅ |
| 随机游走 σ（N = 600） | 1.074405e-04（20000 次蒙特卡洛） | q·√(N/12) = 1.078959e-04 | 偏差 0.4% |
| 定点位置残差峰值 | 2047（工位单位，量子 = 4096） | q_p/2 | 正好半个位置量子 |
| 定点 vs 浮点 10 秒差异 | 0.000000000 m（0 个量子） | — | 同输入下两条路径的规范化位置完全一致 |

## 6. CI 门禁

`tests` 作业（三系统、`CBL_BUILD_DEMO=OFF`、`CBL_BUILD_BENCH=ON`）覆盖内核构建与 **336 条**测试，
并用 `Assert gates are registered` 步骤断言 `KernelConstraints`、`SourcePatterns`、`CBLCAbiCSmoke`、
`CBLKernelBenchContact` 与宿主 / 验收套件都真的在测试清单里（只靠开关门控的东西可能整块消失而全绿）。
其中额外显式跑了一步 **Fixed-point golden vectors**：
定点路径全程整数，黄金向量在 ubuntu / windows / macos 上必须逐位一致，这就是跨平台一致性的外部证据
（日志里会打印四档提交率的哈希；同总时长下四者相等）。

| 作业 | 内容 | 状态 |
|---|---|---|
| `tests` | 三系统构建 + ctest（含定点黄金向量显式步骤） | ✅ 已接入 |
| `demo` | windows-latest：构建 3D 测试场景并跑其烟雾测试 | ✅ 已接入 |
| `format` | clang-format 23.1.1（PyPI，与本地 23.1.2 输出逐字节相同）+ `--dry-run --Werror` | ✅ 已接入（硬门禁） |
| `sanitizers` | ubuntu + `-fsanitize=address,undefined` 跑内核测试 | ✅ 已接入 |

本地对应的三条门禁（MSVC、clang-cl、格式化）与它们的坑见 [BuildGates.md](BuildGates.md)。

**接触负载 smoke**：`CBLKernelBenchContact`（`CBLKernelBench --contact-only`）在 `CBL_BUILD_BENCH=ON`
的构建里注册，**默认恒返回 0**。规范 §14.2 的 P0 每角色预算是 0.15 ms/tick；本基准打印实测数字，
只有显式 `--enforce-contact-gate` 时才在「实测 > 3× 预算」时失败。CI 机器噪声大、CPU 代差可达一个数量级，
硬门槛会把「机器慢」误报成「代码退化」——因此它是一条**可容忍失败的 smoke**，而不是门禁。

## 附录 A · 套件明细

- `Framework`：C++20 语言级别、固定宽度整数尺寸、紧凑数据块布局、`std::optional` 错误通道、`enum class` 底层类型。
- `KernelDependencies`：CNL 定标标量可平凡复制、值语义、量化往返；XXH64 的确定性与区分度。
- `Quantization` / `Quanta`：舍入到最近、反量化逐位无损、往返幂等、非有限与越界饱和、残差上界、向下重锁不向上取整、规范 §7.2 表、死区公式。
- `FixedMath`：乘除舍入到最近、溢出饱和、移位舍入 / 向下取整、整数平方根、边界换算与非有限输入。
- `CanonicalState`：48 字节布局、速度 = 速率 × 方向、限速与不变量修复、方向归一化（含退化回退）、重锁周期与「不动位置」。
- `TickConfig` / `TickClock`：四档预设与 `std::ratio` 一致、有理步长、10^6 tick 无漂移、重锁边界、复位。
- `StepSchedule`：闭式调度不漂移、提交率不改变物理步数、允许 0 步 tick、非法率安全。
- `EnergyBudget`：预算内放行、超预算恰好用尽、缩放系数 ∈ [0, 1]、刹车超预算归零、非正质量透传。
- `Integrator`：梯形（Verlet）位置积分、更新率无关性（40–240 Hz）、提交率无关性、残差有界、死区消除、方向单位化、非正质量不变、隐式阻尼。
- `IntegratorTerms`：三类力的精确离散原式、事件时刻界 ≤ \|Δv\|·dt、`EffectiveVelocity` 与位置推进自洽。
- `FixedIntegrator`：定点闭式解（四档）、残差有界、死区消除、与浮点路径分歧 < 1 个量子、逐位可复现。
- `FixedGoldenVector` / `GoldenVector`：提交率无关的黄金哈希回归锁（浮点与定点各一套）。
- `NoSpeedGain`：无授权发力时速度不增益也不额外损失；随机冲量下动能增量 ≤ 累计预算。
- `Replay` / `Rollback`：重复运行哈希序列一致、交错 == 串行、回放帧字节往返、快照 → 前进 → 回滚 → 重放逐位一致。
- `TickRateMatrix`：提交率与调用分组都不改变轨迹、每物理步能量账本。
- `ErrorBudget`：§5 表格中的全部观测量与模型对照。
- `ComponentSchema` / `SystemTable` / `ConformanceKit`：契约表自洽、编号只追加、布局与冻结尺寸一致、重复顺序键 / 未知组件 / 非确定性被拒、三种存储形状结果逐位一致。
- `AuthorityArbitration`：授权布局（44 B，含 `budgetScope`）与量化往返；§10.3 四条裁决规则；四种合成模式；`Own` / `SharedAir` / `VMaxOnly` / `None` 的预算与 `vMax` 归属；高优先级取消发力；四项一致性校验正反例；5 种输入顺序哈希逐位一致；非法输入矩阵。
- `CblAbi` / `CBLCAbiCSmoke`：C ABI 与 C++ 逐位一致、版本与尺寸自检、错误码矩阵、快照 reset / push / hash、16 个导出符号取址非空；纯 C 编译单元证明头文件是合法 C。见 [CAbi.md](CAbi.md)。
- `ContactContract`：布局冻结与容量换算、四类量子边界与饱和、热 / 冷池段连续性与缓存局部性、两级确定性溢出、`ResetSnapshot` 只清已用范围、与写入顺序无关的 `ContentHash`、垃圾填充下的整字节确定性、宿主约定与伪向量方向一致性、空快照对 `Step` 零扰动。
- `PodPadding`：34 个 POD 在 0xCD/0xAB 垃圾背景下逐位相同；另含 31 个 C ABI 镜像 / 信封（`PodPadding.AbiTypes`）。
- `SupportFrame`：布局冻结、聚合法线不越锥、可解释可回放、微法线噪声稳定、坡度滑落与 `OneWay` 门控、支撑多边形顶点 / 面积、迟滞进入 / 退出、输入顺序置换逐位一致、动态支撑的支撑质量与牵引基。
- `Slide`：布局冻结、无命中直行、单面投影与双面楔形、τ 语义、薄墙 + 8 m/s 无隧穿、台阶抬升一次、去穿透有界收敛、`MaxSlides` 边界、扫掠次数 == 账本计数、`TeleportEvent` 置位 / 重钳制 / 拒绝 / `speedPolicy`。
- `ContactBudget`：两种法向力模型（`StaticallyDeterminate` / `LoadShare`，余数按 `ContactKey` 升序补齐）、两帧迟滞、`OneWay` 相对速度门控、材质摩擦表与 `F_traction`、牵引消耗记账、输入顺序置换逐位一致。
- `ImpulseSolve`：两通道（主动过 §7.1、被动只受锥与执行器上限）、摩擦锥恰好饱和、`α` 使 `ΔE(αJ) = P·dt`、制动只作用于主动通道、`P = 0` 时被动支撑照旧、两通道之和 == `JInt` == 账本总量、力旋量与两通道分量自洽、按 `ContactKey` 升序的确定性归约、移动平台表面速度语义、空接触路径与 `Step` 逐位相同。
- `PeerCoupling`：位置修正冻结、对称分担且修正互为相反数、`swap(A, B)` 与任意边顺序逐位相同、位置外推开关不注入能量、推测性非穿透投影、高速对向误差有界、急停失效检测只退化该对。
- `HostAnalytic` / `HostAdversarial` / `HostInvariant` / `HostReplay` / `HostConvention`：参考几何适配器 + 内核的端到端一致性（解析场景、恶意几何、不变量、接触日志回放、三套坐标约定整块 `memcmp`）。覆盖清单见 [HostIntegration.md](HostIntegration.md) §7。
- `BunnyHop` / `SearcherAttack` / `Robustness` / `SpecAcceptance`：§4 的 M0 退出门槛验收。

## 附录 B · 变更流程

1. 任何影响数值路径的改动都会让黄金向量失败：先确认是有意的数值变更，再更新期望值并在提交信息中说明。
2. 新增系统必须同时更新 `SystemTable`（顺序键唯一）与本文的套件清单。
3. 新增依赖必须先进入 [Dependencies.md](Dependencies.md) 的白名单，否则配置期就会失败。
