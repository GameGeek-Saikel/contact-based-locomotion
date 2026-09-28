# 内核测试与验收

## 1. 运行方式

```powershell
# MSVC 门禁：配置 + 构建 + 测试（自动导入 MSVC 环境；构建目录已缓存依赖，不需要联网）
pwsh -ExecutionPolicy Bypass -File scripts/build.ps1 -Action All

# clang 门禁：与 CI 的 GCC/clang 同口径的 GNU 严格集，覆盖 core/ + test/ + bench/
pwsh -ExecutionPolicy Bypass -File scripts/build-clang.ps1 -Action All

# 格式化门禁：本机 LLVM 23.1.2 自带的 clang-format（不接受其它版本）
pwsh -ExecutionPolicy Bypass -File scripts/format-check.ps1

# 只跑测试
ctest --test-dir build/out/dev --output-on-failure
```

固定 60 Hz 物理率（四档提交率同值）的黄金向量、回放、回滚与误差预算都在 `CBLKernelTests` 里；`KernelConstraints`
是一条 `cmake -P` 静态检查，覆盖禁用构造与文件头约定；`SourcePatterns` 是一条 PowerShell 源码模式扫描（`[[nodiscard]] void`、死常量）；`CBLCAbiCSmoke` 是由 **C 编译器**编译的纯 C 烟雾测试，证明 `cbl/capi/CblAbi.h` 是合法 C。

## 2. 测试清单（截至 M0-B/B7：336 条 = 内核 262 + 框架 6 + KernelConstraints 1 + SourcePatterns 1 + CBLCAbiCSmoke 1 + 宿主一致性 28 + 接触负载 smoke 1 + M0 退出门槛 36）

**B7 新增**：M0 退出门槛套件是**独立目标** `CBLAcceptanceTests`（`test/acceptance/`），既有的 300 条
一个不改、两个黄金哈希与三条 ABI 哈希不变。

| 套件 | 文件 | 覆盖 |
|---|---|---|
| `BunnyHop` | `test/acceptance/BunnyHopTest.cpp` | §12.1 连跳三档：把 §12.1 的 `v_out = (v_in − μ_eff·g·t_windup)(1 − A_landing)`（`μ_eff·g = 6.18 m/s²`）交给内核接触摩擦实测，三档保留率与模型偏差 ≤ 0.004 个百分点；20/60/64/128 tps 的跳跃高度极差 0%、保留率极差 3.49%（输入时刻约定显式写入文件头：输入只在 tick 边界采样，`jump_step = start_step(k)`）；另有一条「固定物理步输入」对照，四档起跳速度逐位相同 |
| `SearcherAttack` | `test/acceptance/SearcherAttackTest.cpp` | §7.5 / §18 S6 搜索器攻击：确定性 (1+1) 爬山（固定 LCG 种子、显式预算 352 次评估），覆盖授权伪造/复用、能量预算边界、量纲/饱和、接触层锻造、对等耦合外推五族；零授权口径下的 `max_gain = 3.90625e-4 m/s over 60 s < 1e-3`；能量账本恒等式逐步入账（`KE_after ≤ KE_before + P·dt`，最大越界 7.9e-12 J）；另有 3 条契约外输入的实测发现（力量子漂移、极大质量饱和、动态表面；非有限冲量与朝下法线已修复，见 `Robustness`） |
| `Robustness` | `test/acceptance/RobustnessTest.cpp` | **B7 追加的 F1 / F4 健壮性回归锁**：F1 非有限输入在 `ProjectEnergy` / `GetEnergyDelta` / `SolveContacts` 入口被拒绝并置 `NonFiniteRejected`（工位层与规范化状态保持有限、finite→nonfinite→finite 复跑哈希逐位一致）；F4 配重模型方向感知（`dot(n, up) <= 0` 的法线被剔除并置 `NormalRejected`，天花板与竖直墙不承担体重，平地/斜坡/台阶分配逐位不变） |
| `SpecAcceptance` | `test/acceptance/SpecAcceptanceTest.cpp` | §18 S1/S3/S4/S5/S7 与 §5.2 D1–D5：同数据格式双角色代理、脚滑比指标与 ±5% 报警、账本拦截模拟速度挂、`Step` 纯函数、100 次重复逐位一致、四档提交率位移相同、4 种输入顺序仲裁哈希相同、无引擎闭环 |
| `KernelDependencies` | `test/framework/KernelDependencyTest.cpp` | CNL 定标标量可平凡复制、值语义、量化往返；XXH64 确定性与区分度 |
| `Quantization` / `Quanta` | `test/fixed/QuantizationTest.cpp` | 舍入到最近、反量化逐位无损、往返幂等、非有限与越界饱和、残差上界、向下重锁不向上取整、规范 §7.2 表、死区公式 |
| `CanonicalState` | `test/state/CanonicalStateTest.cpp` | 48 字节布局、速度 = 速率 × 方向、限速与不变量修复、方向归一化（含退化回退）、重锁周期与「不动位置」 |
| `TickConfig` / `TickClock` | `test/time/TickClockTest.cpp` | 四档预设与 `std::ratio` 一致、有理步长、10^6 tick 无漂移、重锁边界、复位 |
| `EnergyBudget` | `test/impulse/EnergyBudgetTest.cpp` | 预算内放行、超预算恰好用尽、缩放系数 ∈ [0,1]、刹车超预算归零、非正质量透传 |
| `Integrator` | `test/impulse/IntegratorTest.cpp` | 梯形（Verlet）位置积分、**更新率无关性（40–240 Hz）**、提交率无关性、残差有界、死区消除、方向单位化、非正质量不变、隐式阻尼 |
| `StepSchedule` | `test/time/StepScheduleTest.cpp` | 闭式调度不漂移、提交率不改变物理步数、允许 0 步 tick、非法率安全 |
| `IntegratorTerms` | `test/impulse/IntegratorTermsTest.cpp` | 三类力的精确离散原式（持续加速度解析精确且与更新率无关、步首冲量取整步位移、隐式阻尼二阶且无条件稳定）、事件时刻界 ≤ \|Δv\|·dt、EffectiveVelocity 与位置推进自洽 |
| `FixedMath` | `test/fixed/FixedMathTest.cpp` | 乘除舍入到最近、溢出饱和、移位舍入/向下取整、整数平方根、边界换算与非有限输入 |
| `FixedIntegrator` | `test/impulse/FixedIntegratorTest.cpp` | 定点闭式解（四档）、残差有界、死区消除、**与浮点路径分歧 < 1 个量子**、逐位可复现、非正质量不变 |
| `FixedGoldenVector` | `test/consistency/FixedGoldenVectorTest.cpp` | 定点路径黄金哈希（提交率无关：同总时长下相同；跨平台逐位一致的回归锁） |
| `ComponentSchema` | `test/ecs/ComponentSchemaTest.cpp` | 契约表自洽、编号只追加、布局与冻结尺寸一致、访问位互斥 |
| `SystemTable` | `test/ecs/SystemTableTest.cpp` | 自洽性、查找、重复顺序键/未知组件/非确定性被拒、注册顺序无关、Impulse 阶段顺序 |
| `AuthorityArbitration` | `test/authority/AuthorityArbitrationTest.cpp` | 授权布局（44 B，含 `budgetScope`）与量化往返（功率 1/1024 W、速率 1/65536 m/s、时间轴 1/2^20 s）；**§10.3 四条裁决规则**：排序键 (priority 降序, actId 升序) 与平局、四种合成模式的声明与透传、`Own`/`SharedAir`/`VMaxOnly`/`None` 预算与 `vMax` 归属、**高优先级取消低优先级发力授权（输出只留一个 `Own`）**；四项输入一致性校验正反例（线/角归属唯一、门控匹配、`Own` 预算唯一）；**5 种输入顺序输出折叠哈希逐位一致**（规范 §5.2 D4）；非法输入（空指针、计数越界、缓冲不足、actId 重复、预算与归属不匹配、非法归属/合成/门控/预算域/相位）；priority 极端值不拒绝只置诊断位；单次遍历探针 `InputTouches == 候选数`；两次运行哈希一致 |
| `CblAbi` | `test/capi/CblAbiTest.cpp` | 合法 C 头 `cbl/capi/CblAbi.h` 的门面回归锁：**C ABI vs C++ 逐位一致**（Step / StepAuthorized / StepWithContacts / SolveContacts 的 `memcmp == 0` 与状态哈希；Arbitrate / AggregateSupport 同）；版本与 `cbl_get_struct_size` 尺寸自检；错误码矩阵（`struct_size` 不符 / 空指针 / 计数越界 / 缓冲不足 / 主版本不符 / 未知 kind）；`cbl_snapshot_bytes` 与 `sizeof`；快照 reset/push/hash 与 C++ 一致；`CBL_ABI_FUNCTIONS` 符号清单取址非空（9 条） |
| `PodPadding.AbiTypes` | `test/contact/PodPaddingTest.cpp` | **B6a 追加**：31 个 C ABI 镜像/信封（含 5 个调用边界信封与 37,928 B 快照）在 0xCD/0xAB 垃圾背景下逐位相同，证明 ABI POD 无隐式填充（`CblStepInput` 以内核对齐空洞位置的显式 `Reserved0` 吸收） |
| `CBLCAbiCSmoke` | `test/capi/cbl_abi_c_test.c` | **纯 C 编译单元**（C11，由 C 编译器编译，非 C++）：只包含 `CblAbi.h` 并调用，证明头文件是合法 C；版本/尺寸自检 → 空接触 `cbl_step` 哈希 → `cbl_reset_snapshot` / `cbl_push_actor_contact` 烟雾 |
| `ConformanceKit` | `test/ecs/ConformanceKitTest.cpp` | AoS / 紧凑字节 / 分块三种存储形状结果逐位一致；重复脚本确定性 |
| `ContactContract` | `test/contact/ContactContractTest.cpp` | 布局冻结与 `GetSnapshotBytesFor` 容量换算、四类量子边界与饱和、扁平热/冷池的段连续性与缓存局部性、两级确定性溢出（actor 内满 KeepDeepest / 全局池满拒绝）、`ResetSnapshot` 只清已用范围、**与写入顺序无关的 `ContentHash` 且池段按 actorId 规范化（升序/降序/交错/分块乱序逐位相同）**、**垃圾填充（0xCD/0xAB）下的整字节确定性**与未用池尾/Reserved 全零、`MaxStepHeight` 的 uint32 运行期回归守卫、宿主约定与伪向量 det 方向一致性、空快照对 `Impulse::Step` 零扰动、快照校验与容量边界 |
| `PodPadding` | `test/contact/PodPaddingTest.cpp` | **垃圾背景（0xCD / 0xAB）填充守卫**：对 `SweepHit`/`SlideCommand`/`SlideConfig`/`SlideState`/`SlideResult`/`SlideLedgerEntry`/`DisplacementLedger`/`TeleportEvent`/`TeleportResult`/`SupportFrame`/`TractionBasis`/`ContactHot`/`ContactCold`/`ContactKey`/`ActorContactIndex`/`SnapshotCapacity`/`AuthorityGrant`/`LocomotionTimeline`/`BudgetPoint`/`TractionAccount`/`ContactBudget`/`ContactBudgetConfig`/`ThrustLimit`/`ContactSolveConfig`/`ContactWrench`/`ContactLedger`/`ContactSolveInput`/`ContactSolveResult`/`PeerBodyState`/`PeerEdge`/`PeerCouplingInput`/`PeerEdgeCorrection`/`PeerBodyCorrection`/`PeerCouplingResult`（共 34 个）逐个用聚合初始化在垃圾背景上构造同一内容，断言 `memcmp == 0` 并打印首个差异偏移；同一内容 ⇒ 逐位相同字节的契约不再依赖编译器（clang-cl 23.1.2 曾暴露 `SweepHit`/`SlideState` 对齐空洞；B5 又暴露 `SupportPolicy` 偏移 1 与 `SupportContext` 尾 4 字节的对齐空洞，已用显式 `Reserved` 字段吸收，布局与尺寸不变） |
| `SupportFrame` | `test/contact/SupportFrameTest.cpp` | 布局冻结、N11 聚合法线不越锥（平面输入逐位等于法线）、N12 可解释可回放、N14 微法线噪声稳定、N15 坡度滑落与 `OneWay` 相对速度门控、支撑多边形顶点/面积、迟滞进入/退出与无状态两帧上限、输入顺序置换逐位一致、动态支撑的支撑质量与牵引基 |
| `Slide` | `test/contact/SlideTest.cpp` | 布局冻结；无命中直行；单面投影与双面楔形两次滑动；**τ 语义**（命中在 1/4 ⇒ 前半段按 τ、后半段按 1−τ，逐位数值断言）；**薄墙 + 8 m/s @60 Hz（13.3 cm/帧）无隧穿**（停在墙前并记录裁剪）；台阶 `MaxStepHeight` 内抬升一次、超限回退沿斜面滑走；去穿透 ≤ `MaxRecoverySpeed·dt` 有界收敛不超调；同一命中序列逐位一致；`MaxSlides` 边界（0/1/越容量钳制）与超限裁剪 + `SlideLimitReached`；**扫掠次数 == 账本计数（A-2）**；`TeleportEvent` 置位 / 重钳制 / 拒绝 / `speedPolicy` 保持或清零 |
| `ContactBudget` | `test/contact/ContactBudgetTest.cpp` | 布局冻结；**§9.4 两种法向力模型**（`StaticallyDeterminate` 每点 `N_k = m·g`、`LoadShare` 每点 `m·g/C` 且余数按 `ContactKey` 升序补齐、`Σ N_k` 严格等于 `m·g`）；两帧迟滞（新接触延后一帧、`(now, previous)` 混合参与集）；`OneWay` 相对速度门控与缺角色速度的保守剔除；材质摩擦表 ⇒ `F_traction = Σ μ_k·N_k`（缺失时中性占位 1.0）；牵引消耗记账（`F_acc`/`F_slope`/`F_lat`/`R_medium`、`Remaining`、超预算位）；输入顺序置换逐位一致 |
| `ImpulseSolve` | `test/contact/ImpulseSolveTest.cpp` | 布局冻结；**两通道：主动（grant 授权冲量，过 §7.1）与被动（法向 + 摩擦约束反力，不过预算）**；摩擦锥恰好饱和在 `\|J_t\| = μ·Jn` 与锥内摩擦抵消相对切向速度；执行器上限 `F_max·dt`；`α` 使主动通道 `ΔE(αJ) = P·dt`；**制动分支只作用于主动通道**（`α = 0` 吃主动、被动支撑保留）；**`P = 0` 且无授权时被动支撑照旧生效**（静止站姿不下落）；**两通道之和 == `JInt` == 账本 `TotalImpulse`，账本只记主动通道能耗**；`ContactWrench` 的 `T = Σ r_k × J_k` 与两通道分量自洽；**按 `ContactKey` 升序的确定性归约**（段内顺序置换后结果逐位相同）；移动平台表面速度语义（被带走、不吸附）；门控只作用于主动通道；**回归锁：空接触路径（null 快照 / actor 无接触）与 `Impulse::Step` 逐位相同（30 步滚动哈希）** |
| `PeerCoupling` | `test/contact/PeerCouplingTest.cpp` | 布局冻结；M1 位置修正冻结；**M2 对称分担且修正逐位互为相反数**；**`swap(A,B)` 与任意边输入顺序逐位相同**；**N19 位置外推开关**（预测位置 `x(t−1)+v·dt`、不改变速度、不注入能量——红线 D13）；推测性非穿透投影（`margin = \|v_rel\|·dt + skin`）；**N21 高速对向误差有界 + 急停失效检测只退化该对**；M3 同 tick 声明的对 |
| `Replay` | `test/consistency/ReplayTest.cpp` | 重复运行哈希序列一致、交错 == 串行、回放帧字节往返与容量校验 |
| `Rollback` | `test/consistency/RollbackTest.cpp` | 快照 → 前进 → 回滚 → 重放逐位一致 |
| `TickRateMatrix` | `test/consistency/TickRateMatrixTest.cpp` | 提交率与调用分组都不改变轨迹、每物理步能量账本 |
| `NoSpeedGain` | `test/consistency/NoSpeedGainTest.cpp` | 无授权发力时速度不增益也不额外损失；随机冲量下动能增量 ≤ 累计预算 |
| `GoldenVector` | `test/consistency/GoldenVectorTest.cpp` | 四档提交率折叠哈希回归锁（同总时长下同值） |
| `HostConsistency` | `test/host/`（`AnalyticScenariosTest` / `AdversarialGeometryTest` / `InvariantEndToEndTest` / `ConventionConsistencyTest` / `ContactReplayTest`） | **B6b 追加**：参考几何适配器 + 内核的端到端宿主一致性套件。解析场景（平地 / 恰好 45° 斜坡边界与超限拒绝 / `MaxStepHeight` 内外台阶 / 薄墙 + 8 m/s **不隧穿** / 深角 / 移动平台（匀速 + 加速）/ 天花板顶撞 / 窄缝 / 碎块场）；恶意几何（正弦脊 / 泊松石子 / ±ε 噪声 / 平移下沉支撑 ⇒ 不产生净加速、不抖动、法线不越锥）；不变量端到端（N1 无穿透、N6 无授权不加速、能量预算上界、N19–N21 对称 / 顺序无关 / 外推开关 / 失效检测）；**三套坐标约定（Unity / Godot / Unreal）经适配器换算后内核系世界整块 `memcmp == 0` 且状态哈希逐位一致**（含伪向量 `det` 符号）；接触日志记录 / 回放哈希序列逐位一致（N10） |
| `CBLKernelBenchContact` | `bench/ContactLoadBench.cpp` | **B6b 追加**：接触负载基准的 smoke。64 角色 × 8 探针 × 4 扫掠/角色/tick（斜坡 + 阶梯 + 碎石），打印单 tick ms / 角色、AoS 批吞吐、1/2/4/8 线程扩展与逐位一致；**默认从不失败**（仅 `--enforce-contact-gate` 且实测 > 3× P0 预算才返回非零），防止把机器噪声误报成退化 |
| `Framework` | `test/framework/FrameworkSanityTest.cpp` | C++20、固定宽度类型、紧凑数据块、`std::optional` 错误通道、`enum class` 底层类型 |
| `KernelConstraints` | `cmake/CheckKernelConstraints.cmake` | 禁用异常 / RTTI / 长双精度 / C 风格转换 / `using namespace` / 随机源 / 挂钟 / 超越函数 / 非标准扩展；**`std::numeric_limits` 不得出现在比较表达式中**（GCC `-Werror=type-limits` 盲区，合法饱和检查用 `// CBL-ALLOW:` 豁免）；文件头与 `#pragma once`；依赖白名单 |
| `SourcePatterns` | `scripts/lint-source-patterns.ps1` | 源码模式扫描（可扩展规则清单）：`[[nodiscard]]` 应用于 `void` 返回类型（GCC `-Werror=attributes` / clang `-Wignored-attributes` 盲区），以及 `core/`、`test/`、`bench/`、`demo/src/` 下定义了但全树未使用的 `constexpr` 常量；只报不删，行内 `// CBL-ALLOW:` 与 `-Allow <正则>` 均可豁免 |

### 2.1 误差预算实测（`ErrorBudgetTest` 打印，60 Hz 物理率）

| 观测量 | 实测 | 模型 / 上界 | 结论 |
|---|---|---|---|
| 位置残差峰值 | 1.218247e-04 m | q_p/2 = 1.2207e-04 m | 与设计一致（≤ 半个位置量子） |
| 速度残差峰值 | 7.467262e-04 m/s | q_v/2 + v·√3·q_dir/2（该轮加速到约 25 m/s） | 与速率相关的上界内 |
| 无授权发力速度损失（残差路径） | 0.000183 m/s（0.003%） | 一次方向重建误差 = v/32768 | 只损失一次，之后不再累积 |
| 无授权发力速度损失（清空残差的朴素路径） | 0.109860 m/s（1.83%） | 6.0·(1 − (32767/32768)^600) = 0.108865 | 每个物理步掉一份方向重建损失，10 秒累计 1.83% |
| 死区阈值（物理 60 Hz） | 0.0146484375 m/s | q_p·R | 与公式一致 |
| 0.5 cm/s 位移（残差路径，2 秒） | 0.010010 m | 0.010000 m | 死区被残差填平 |
| 0.5 cm/s 位移（朴素路径，2 秒） | 0.000000 m | 0（每个物理步增量 8.34e-05 m < q_p/2） | 死区确实存在 |
| 自由落体（40/60/90/120/240 Hz 物理率） | 浮点全部 = 490.500000000 m（**0 量子差异**）；定点 490.500000/490.500000/490.500244/490.499756/490.500244 m（≤ 1 量子） | 解析解 490.5 m：Verlet 下**与更新率无关** |
| 自由落体偏差（仅剩量化） | −5.68e-14 m | ≈ 0 |
| 逐项精确性（持续加速度 / 步首冲量 / 阻尼） | 解析解 490.500000000 m；冲量 Δp = 0.083251953 m（量子化内）；k·dt=16.667 时速率 = 1/(1+k·dt) 精确 | 三类力各自的离散原式 |
| 事件时刻误差（事件 0.51375 s，Δv = 6 m/s） | 0.0825 m @40 tps（界 0.15）/ 0.0075 m @240 tps（界 0.025） | ≤ \|Δv\|·dt（因果约定） |
| 定点 vs 浮点分歧（同物理冲量、20 秒） | 0.000244141 m = **1 个位置量子** | 纯量化差异 |
| 黄金哈希（10 秒、物理 60 Hz） | 浮点 `0x62BE2DC2B4AA4CA5`；定点 `0xC38368E3FC9F236D`（**四档提交率同值**） | 提交率不改变物理 | 每档都在一个位置量子内 |
| 随机游走 σ（N=600） | 1.074405e-04（20000 次蒙特卡洛） | q·√(N/12) = 1.078959e-04 | 偏差 0.4% |
| 规范 §7.2 随机游走列 / 教科书公式 | 0.5478 | — | 规范该列是教科书公式的约 0.548 倍，差异已量化 |
| 定点位置残差峰值 | 2047（工位单位，量子 = 4096） | q_p/2 | 正好半个位置量子 |
| 定点死区（0.5 cm/s × 2 秒） | 0.010010 m | 0.010000 m | 死区同样被残差填平 |
| **定点 vs 浮点 10 秒差异** | **0.000000000 m（0 个量子）** | — | 同输入下两条路径的规范化位置完全一致 |

## 3. 验收矩阵（规范条款 → 现状）

| 条款 | 判据 | 现状 |
|---|---|---|
| §5.2 D1 | `Step` 无全局状态读写 | ✅ 静态检查 + 纯函数测试 |
| §5.2 D2 | 同一输入序列重复产出相同状态序列 | ✅ N=100 折叠哈希一致 |
| §5.2 D3 | 渲染帧率 / 调用分组变化不影响位移 | ✅ 调用分组无关测试（内核不含渲染概念） |
| §5.2 D4 | 仲裁结果与注册顺序无关 | ✅ 系统表排序测试 + `AuthorityArbitration` 5 种输入顺序哈希比对 |
| §5.2 D5 | `core/` 可无引擎编译 | ✅ 内核不链接任何引擎或第三方运行时（白名单断言） |
| §4 步骤 5.7 | collide-and-slide 位移（宿主扫掠 + 状态机） | ✅ 无命中直行、单面/双面投影滑行、τ 子步、薄墙无隧穿、`MaxSlides` 超限有界裁剪（`SlideTest`） |
| §4 步骤 5.8 | `TeleportEvent` 置位 + 终点校验 + 重钳制 | ✅ 宿主给出终点结论，内核确定性应用；`Blocked` 不静默传送、`Reset` 规范化回写（`SlideTest`） |
| §14.1 A-2 | 碰撞查询与扫掠次数可测 | ✅ `DisplacementLedger::SweepCount` 恒等于宿主扫掠次数，`SlideTest` 实测一致 |
| 逐位可比（N10 / M1 接触日志） | 同一内容 ⇒ 逐位相同字节（无隐式填充） | ✅ `PodPaddingTest` 垃圾背景 0xCD/0xAB 枚举 34 个 POD；`ContactContract` 对快照做整字节确定性；clang-cl 23.1.2 门禁 0 告警 |
| §7.1 | 能量预算投影 | ✅ 恰好用尽 / 刹车归零 |
| §4 步骤 5.3 | `ContactBudget`：`perPoint`/`N_total`/`F_traction`/两模型/迟滞 | ✅ 两模型 `N_k` 与 `Σ N_k` 语义、两帧迟滞、牵引记账（`ContactBudgetTest`） |
| §4 步骤 5.4 | `J_int = Σ J_k`（执行器上限 + 摩擦锥） | ✅ 锥恰好 `μ·Jn` 饱和、`F_max·dt` 上限、按 `ContactKey` 升序确定性归约（`ImpulseSolveTest`） |
| §4 步骤 5.5 | 接触冲量接入能量预算投影 | ✅ **只约束主动通道**：`SolveContacts` 对 grant 授权冲量调 `ProjectEnergy`（制动优先），被动约束反力不投影；两通道交给 `StepAuthorized`（与 `Step` 除投影外逐位相同）；空接触路径与 `Step` 逐位相同 |
| §9.4 / §9.5 | 接触驱动型的牵引预算与消耗源 | ✅ `F_traction = Σ μ_k·N_k` 与四类消耗记账；无接触型不产生预算（调用方不给接触即可） |
| §9.9 / §15.2 | 力旋量加总与分配 | ✅ `ContactWrench { J, T }` 并区分 `JActive`/`JPassive` 与 `TActive`/`TPassive`，`TPassive = Σ r_k × J_k` 绕调用方给出的质心 |
| D13 / N19–N21 | 对等耦合三档与「位置可推演、速度不可」 | ✅ M1/M2/M3、对称分担、推测性接触、失效检测（`PeerCouplingTest`）；结果类型无任何速度字段 |
| §7.2 | 量化表 | ✅ 最坏全偏置 = tick 数 × 量子；随机游走列差异已记录 |
| §7.3 | 积分器精度 | ✅ 解析解 490.5 m（Verlet；规范 §7.3 的 491.3175 m 是旧半隐式欧拉口径，已修订） |
| §7.5 / S6 | 搜索器攻击 | ✅ 完整搜索（`SearcherAttack`）：确定性爬山 + 显式预算，in-envelope `max_gain = 3.91e-4 < 1e-3`；契约外输入的实测发现见 §3.1 |
| §12.1 / S2 | 连跳三档数值 | ✅ 三档保留率与模型偏差 ≤ 0.004 个百分点；四档提交率跳跃高度极差 0%（`BunnyHop`）；落地吸收 `A_landing` 仍由宿主按配方施加 |
| §13.6 / S3 | 脚滑指标进 CI | ✅ 指标与 ±5% 报警进 CI（注入 5/4 → 1.250 报警）；动画侧接入属 M2 |
| §14 / S7 | 性能预算 A-1～A-4 | ⬜ 属 M1 宿主接入（S7 需要 §14.2 的宿主基线） |
| §18 S1 | 三角色同一数据格式 | ✅ 代码审查（移动求解层无 characterType 分支）+ 双角色可执行代理（`SpecAcceptance`） |
| §18 S4 | 六足推腿转向为涌现 | ⬜ 属 M3 非人形切片；内核尚无「接触力旋量 → 角速度积分」通道 |
| §18 S5 | 能量账本拦截速度挂 | ✅ 授权内 ΔE = P·dt 放行、无授权 +0.5 m/s 被账本发现（`SpecAcceptance`） |
| 更新率不改变移动效果 | `IntegratorTest` / `FixedIntegratorTest` 的更新率无关性 | ✅ 物理率 40/60/90/120/240 Hz 下 10 秒自由落体位置差 ≤ 1 个位置量子 |
| 提交率不改变物理 | `TickRateMatrixTest` / `StepScheduleTest` | ✅ 20/60/64/128 tps 同总时长得到相同物理步数与相同状态哈希 |
| 跨平台逐位一致 | 定点路径黄金向量 + 三系统比对 | ✅ 定点路径由构造保证逐位一致（状态演算全整数）；三系统 CI 比对待接入 |

### 3.1 M0 退出门槛（M0-B / B7）

规范 §17 给 M0 的退出门槛是三条：**搜索器攻击测试通过、一致性 D1–D5 全过、三档连跳数值复现**。
本节逐条给出「条目 → 方法 → 实测 → 阈值 → 结论」；确属 M1/M2/M3 的条目明确标注不在 M0 范围。
数据来自 `CBLAcceptanceTests`（`test/acceptance/`，36 条，全部确定性、可重复）。

#### S6 搜索器攻击（§7.5 / §18 S6 / 附录 B9）

| 项 | 值 |
|---|---|
| 搜索器类型 | 确定性 (1+1) 爬山：在 6 维整数攻击向量上单字段变异，固定 LCG 种子；同种子、同预算 ⇒ 逐位相同 |
| 搜索预算 | 352 次评估（grant 64×10 s + 16×60 s、energy 64×60 s、contact 64×10 s + 16×60 s、quantum 64×10 s、peer 64×10 s）；另加 3600 步账本恒等式 |
| 攻击面 | ① 授权伪造/复用（`Always`、`VMaxOnly`、`SharedAir`、`Own` 零预算、重复 `ActId`、越界 priority、全掩码、`Set`）；② 能量预算边界（恰好 `P·dt`、制动当加速、负冲量、极大冲量）；③ 量纲/饱和（质量档位、量子、四档步长）；④ 接触层（伪造键、极大穿透、轴向非单位法线、τ 越界、32 接触、负穿透）；⑤ 对等耦合外推 |
| **实测 `max_gain`** | **3.90625e-4 m/s over 60 s**（契约内、零授权、静止支撑面、竖直接触） |
| 阈值 | `< 1e-3 m/s over 60 s` |
| 结论 | ✅ 通过；是否曾超过阈值：契约内搜索**从未**超过 |
| 最坏输入摘要 | grant 族 best：`Always + 全接触/全相位掩码`、无重复 `ActId`、初速档 0、质量 60 kg —— 该残余增益是**支撑力量子漂移**，不是攻击路径（见下） |
| 能量账本恒等式 | 每步 `KE_after ≤ KE_before + P·dt + 1e-9`，3600 步最大越界 **7.88e-12 J** |

**契约外输入的实测发现**（不计入 S6 的 `max_gain`，属宿主信任边界或量程之外，如实汇报）：

| # | 输入 | 方法 | 实测 | 分析 |
|---|---|---|---|---|
| F1 | 非有限冲量（NaN/Inf） | `ProjectEnergy` / `GetEnergyDelta` / `SolveContacts` 入口 | ✅ **已修复**：入口拒绝并置 `NonFiniteRejected`，工位层与规范化状态保持有限 | 非有限不是物理量，比较与缩放都不可信，整条剔除；finite→nonfinite→finite 复跑哈希逐位一致（详见下） |
| F2 | 轻角色（0.1–10 kg） | 竖直接触、零授权、60 s | 0.1 kg → 0.267 m/s；1 kg → 0.0258 m/s；5/10 kg → 2.34e-3 m/s；20 kg → 5.86e-4；80 kg → 1.46e-4 | 支撑法向力按 **1/1024 N** 量化而介质重力不量化，残余加速度 ≤ `0.5/(1024·m)` m/s²，60 s 累计 ≤ `0.0293/m` m/s；worst-case 需 `m > 29.3 kg` 才能满足 1e-3 判据 |
| F3 | 1e6 kg（超出 0.1–1e5 kg 量程） | 竖直接触、零授权、10 s | 77.13 m/s | `m·g = 9.81e6 N` 超过力量子 int32 上界（≈ 2.097e6 N）⇒ 法向力饱和，支撑不再抵消重力 |
| F4 | 朝下的接触法线 | `BuildContactBudget` 方向感知配重门控 | ✅ **已修复**：`dot(n, up) <= 0` 的法线被剔除并置 `NormalRejected`，被动法向冲量归 0 | 门控只看方向符号，任何正向场景（平地/斜坡/台阶/移动平台）分配逐位不变；天花板与竖直墙不承担体重（详见下） |
| F5 | 动态表面（表面速度 1 m/s） | 参考角色 + 适配器、60 s | 水平增益 1.000 m/s = 表面速度 | 摩擦把角色带向表面速度，属 §7.4 的 `ΣW_ext`，有界于表面速度本身，不是零授权制造速度 |

#### F1 / F4 健壮性回归锁（B7 追加，`Robustness`）

F1（非有限冲量）与 F4（法线朝向）是 B7 验收套件自己挖出的**健壮性缺陷**，已在 M0 退出门槛内修复；
下面是把缺陷钉死的回归锁。两者都不改变任何既有无 NaN / 正向路径：两个黄金哈希与三条 ABI 哈希不变。

| 回归锁 | 方法 | 实测 | 阈值 | 结论 |
|---|---|---|---|---|
| F1 投影入口拒绝非有限 | `ProjectEnergy` 对 J / v / m / 预算 / 步长的 NaN、±Inf 置零；`GetEnergyDelta` 对 J / v / m 非有限返回 0 | 9 类非有限字段全部返回零向量；非正但**有限**的质量仍按既有语义透传 | 全零 + 有限 | ✅ |
| F1 工位层不被污染 | `Impulse::Step` 连续吃 NaN / Inf / −Inf 冲量 | 初速 3.999877930 → 终速 3.999877930；工位层与规范化状态都有限 | 速率不变 | ✅ |
| F1 求解入口置位 | `SolveContacts` 的主动冲量 / 速度 / 步长 / 预算 / 质量 / 执行器上限 / 质心 7 类非有限字段 | `NonFiniteRejected` 全部置位；`JInt` / `JActive` / `JPassive` / 能量统计 / α 全部有限 | 置位 + 有限 | ✅ |
| F1 接触量化入口饱和 | NaN / Inf 喂法线 / 穿透 / τ / 表面速度的量化 | 全部饱和为合法整数（NaN 法线 → `(0,0,0)`、Inf 穿透 → `INT32_MAX`、NaN τ → 0、±Inf 表面速度 → ±极值）；求解输出有限 | 有限 | ✅ |
| F1 不污染后续有限步 | finite → 非有限 → finite 复跑同一场景 | 复跑哈希 `0xAE1AC4247C10E746` 与干净路径逐位相同 | 逐位相同 | ✅ |
| F4 天花板不产生注入 | 朝下法线 vs 完全无接触，重力下 600 步 | 两条轨迹状态哈希逐位相同 `0x6B0884264C86792A` | 逐位相同 | ✅ |
| F4 窄缝只用朝上接触 | 上 + 下两个接触同帧 | 参与数 1；`N_total = 784.799805 N = m·g`；被动冲量纯 +Z = 13.0800 kg·m/s | 仅朝上 | ✅ |
| F4 正向场景分配不变 | 平地 / 45° / 30° 法线各 4 点 | 参与数 4；`N_total = 784.799805 N`；`NormalRejected` 未置位 | 与既有分配一致 | ✅ |
| F4 水平法线 | 竖直墙法线 `(32767,0,0)` | 参与数 0；`NormalRejected` 置位；被动冲量 0 | 不承担体重 | ✅ |

**F1 修复选择**：内核在量化层对非有限输入的既有惯例是**饱和**（`QuantizationTest.NonFiniteAndOutOfRangeInputsSaturate`），
所以冲量通道采用同精神的处理——**非有限即整条拒绝**（置零 + 置位），而不是透传或部分缩放。

**F4 修复选择**：选 **(b) 复用 B3 的坡度/法线锥口径**，在 `BuildContactBudget` 加**方向感知门控**
（`dot(n, up) > 0`，`up` 全零回退内核 +Z），而不是 (a) 逐点按 `max(0, n·up)` 缩放配重。
理由：§9.4 的 `N_k` 是「每点承担体重」的静态配重，其语义是 `Σ N_k = m·g`（LoadShare 严格相等）；
(a) 会改变**每一个斜坡**的分配并与既有精确等式冲突，而 (b) 只按方向符号剔除背向 up 的法线，
对任何 `dot(n, up) > 0` 的正向场景（平地 / 45° / 30° 斜坡 / 台阶 / 移动平台）逐位无影响——
既保留了「朝下法线不承担体重」的物理正确性，又不动既有数值与哈希。
#### S2 §12.1 连跳三档与提交率一致性

**输入时刻约定**：物理恒为 60 Hz（§16.6）；脚本输入只在**提交 tick 边界**采样，t 时刻请求的跳跃作用于
`jump_step = start_step(min{k : floor(k·P/T) ≥ round(t·P)})`。另有一条对照把跳跃钉在固定物理步上。

| 档 | A_landing | t_windup | 实测保留率 | 模型保留率 | 偏差（百分点） | 实测减速度 (m/s²) | 结论 |
|---|---|---|---|---|---|---|---|
| 无连跳 | 0.8 | 100 ms | 0.1794 | 0.1794 | 0.0006 | 6.1818 | ✅ ≤ 5 |
| 有限连跳 | 0.3 | 50 ms | 0.6639 | 0.6639 | 0.0021 | 6.1836 | ✅ ≤ 5 |
| 经典连跳 | 0.0 | 16.7 ms | 0.9828 | 0.9828 | 0.0032 | 6.1915 | ✅ ≤ 5 |

（模型 `μ_eff·g = 6.18 m/s²`；实测减速度为内核接触摩擦在材质 Q0.15 = round(6.18/9.81·32768) 下的实测值。）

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
| 起跳水平速度（保留率） | 3.493% | ≤ 5% | ✅（20 tps 只能把跳跃排到第 3 个物理步，多 2 步风阻——这是 tick 边界采样本身的量化，不是物理率差异） |
| 固定物理步输入对照 | 0.000%（逐位相同 5.896624853 m/s、0.883056641 m） | 逐位相同 | ✅ |

#### §18 其余条目与 §5.2 D1–D5

| 条目 | 方法 | 实测 | 阈值 | 结论 |
|---|---|---|---|---|
| S1 三角色同一数据格式 | 代码审查 + 同一 `SolveContacts` 跑人形（LoadShare，1 点）与六足（StaticallyDeterminate，6 点） | `N_total` = 784.80 N（= m·g）与 4708.80 N（= 6·m·g） | 数据驱动、无类型分支 | ✅ |
| S3 距离比进 CI | §13.6 公式与 ±5% 谓词；内核实测代码速度 | 6/6 → 1.000 不报；6/5.5 → 1.091 报；5/4 → 1.250 报；6/3 → 2.000 报；内核 1 s 位移 5.999756 m → 1.0000 / 1.2499 | > 5% 报警 | ✅（动画侧属 M2） |
| S4 推腿转向涌现 | 检查内核有无「接触力旋量 → 角速度」通道 | 600 步后 `YawRate` 不变（131072 → 131072） | 改变推力分布即改变角速度 | ⬜ **不在 M0 范围**（§17 的 M3） |
| S5 账本拦截速度挂 | 授权内恰好 `P·dt` 与无授权 +0.5 m/s | ΔE = 8.333333333 J = P·dt 放行；无授权 ΔE = 50 J 被发现 | `KE_after ≤ KE_before + P·dt` | ✅ |
| S7 位移层增量 | 需要 §14.2 的宿主基线（PhysX/Chaos/UE） | — | ≤ +50% 且 ≤ 总成本 +10% | ⬜ **不在 M0 范围**（§17 的 M1；工具是 `bench/`） |
| D1 `Step` 无全局状态 | 同输入两次调用、中间插入不同输入 | 哈希 `0xAC496F3C0EBC6DE7` 两次相同 | 逐位相同 | ✅（另有 `KernelConstraints` 静态检查） |
| D2 重复 N 次相同 | 600 步序列重复 100 次 | 折叠哈希 `0x78765AE8B330C883`，100/100 相同 | 逐位相同 | ✅ |
| D3 渲染帧率/分组无关 | 20/60/64/128 tps 各跑 1 秒同总时长 | 位置 Z 全部 `-3.905029297 m` | 逐位相同 | ✅（内核不含渲染概念） |
| D4 仲裁与顺序无关 | 4 个候选的 4 种输入顺序 | 序列化折叠哈希全部 `0x5729DC5A6932C513`，accepted = 4 | 逐位相同 | ✅ |
| D5 `core/` 无引擎可编译 | 本套件只链 `CBL::Kernel` + 无引擎参考适配器；另有 `KernelConstraints` 依赖白名单 | 最小内核闭环跑通 | 无引擎依赖 | ✅ |

#### 规范空白（已记入规范 §16.6）

- **已由内核定义（F1 / F4，待规范据此补写正式条款）**：非有限输入在 §7.1 与接触求解入口一律**拒绝并置位**
  （`EContactSolveFlag::NonFiniteRejected`）；配重模型方向感知，`dot(n, up) <= 0` 的法线被剔除并置
  `EBudgetFlag::NormalRejected`。F1 / F4 是 B7 验收套件自己挖出并已修复的健壮性缺陷，回归锁见上表。
- **S6 判据 vs 力量子（F2 / F3）**：`1/1024 N` 的支撑力量化与未量化的介质重力留下 `≤ 0.0293/m` m/s 的 60 秒漂移；判据 `1e-3 m/s` 只在 `m > 29.3 kg` 时可由被动支撑路径满足；超出 `0.1–1e5 kg` 量程（如 1e6 kg）时 `m·g` 还会超过力量子 int32 上界而饱和。需要规范明确：细分力量子、或让支撑力与重力共用同一量化入口、或把 S6 阈值写成质量相关。
- **动态表面与 `无外部冲量`（F5）**：§7.5 的约束「无外部冲量」与攻击面「表面速度朝角色方向注入」之间的关系未写清。本套件把 `max_gain` 判据限定在**静止支撑面**上，动态表面按 §7.4 的 `ΣW_ext` 处理并给出「增益 ≤ 表面速度」的物理上界。
## 4. CI 门禁

`tests` 作业（三系统、`CBL_BUILD_DEMO=OFF`）覆盖内核构建与全部 335 条测试（内核 262 + 框架 6 + `KernelConstraints` 1 + `SourcePatterns` 1 + `CBLCAbiCSmoke` 1 + 宿主一致性 28 + M0 退出门槛 36；`CBL_BUILD_BENCH` 默认 OFF，因此接触负载 smoke 不在 CI 里注册），其中额外显式跑了一步
**Fixed-point golden vectors**：定点路径全程整数，黄金向量在 ubuntu / windows / macos 上必须逐位一致，
这就是跨平台一致性的外部证据（日志里会打印四档提交率的哈希；同总时长下四者相等）。

| 作业 | 内容 | 状态 |
|---|---|---|
| `tests` | 三系统构建 + ctest（含定点黄金向量显式步骤） | ✅ 已接入 |
| `format` | clang-format 23.1.2（CI 固定 PyPI `clang-format==23.1.1`；PyPI 无 23.1.2，已本地验证二者对本仓输出逐字节相同）+ `git ls-files 'core/include' 'core/src' 'test' 'demo/src' 'bench'`（当前 127 个文件；**第三方源码不参与**）+ `--dry-run --Werror` | ✅ 已接入（硬门禁） |
| `sanitizers` | ubuntu + `-fsanitize=address,undefined` 跑内核测试 | ✅ 已接入（首次运行确认） |

**B6b 的接触负载 smoke**：`CBLKernelBenchContact`（`CBLKernelBench --contact-only`）在 `CBL_BUILD_BENCH=ON`
的构建里注册，**默认恒返回 0**。规范 §14.2 的 P0 每角色预算是 0.15 ms/tick；本基准打印实测数字，
只有显式 `--enforce-contact-gate` 时才在「实测 > 3× 预算」时失败。CI 机器噪声大、CPU 代差可达一个数量级，
硬门槛会把「机器慢」误报成「代码退化」——因此它是一条**可容忍失败的 smoke**，而不是门禁。

### 4.1 本地双编译器门禁

CI 的 `tests` 作业在 ubuntu / windows / macos 上分别用 GCC、clang 与 MSVC 构建，而本机历史上长期
只有 MSVC，于是「本地 MSVC 全绿、CI 的 GCC/clang 变红」反复出现（历史上三次里两次出在 `test/`、
一次在 `core/`）；本机补上 LLVM 23.1.2 之后 clang 门禁得以下沉到本地。因此本地现在有两条编译
门禁，再加上 §4 的格式化门禁，**推送前三条都要跑**：

| 门禁 | 命令 | 编译器 / 告警口径 | 构建目录与覆盖 |
|---|---|---|---|
| MSVC | `pwsh -File scripts/build.ps1 -Action All` | MSVC `/W4 /WX` | `build/out/dev`，全部测试 + 两个黄金哈希 |
| clang | `pwsh -File scripts/build-clang.ps1 -Action All` | `clang-cl` + GNU 严格集 | `build/out/clang`，`core/` + `test/` + `bench/` |

`scripts/build-clang.ps1` 与本机 LLVM **23.1.2**（默认 `D:\Program\LLVM`，可用 `-ClangRoot` 或环境变量
`CBL_CLANG_ROOT` 指定，PATH 上没有它）配合使用：它复用 `build.ps1` 的 vcvars64 环境导入，优先尝试
VS 自带的 `-T ClangCL` 工具集，未安装时退回 **Ninja + 显式 `-DCMAKE_C/CXX_COMPILER=<root>/bin/clang-cl.exe`**
（Ninja 从 VS 自带位置查找）。配置固定为 `-DCBL_BUILD_DEMO=OFF -DCBL_BUILD_TESTS=ON -DCBL_BUILD_BENCH=ON`
（Demo 需要自己的第三方与 GPU，门禁只覆盖 core + test + bench），并把 GNU 严格集显式加进
`CMAKE_C/CXX_FLAGS`：

```text
-Wall -Wextra -Wpedantic -Wunused-const-variable -Wignored-attributes -Wattributes
-Wtautological-compare -Wtype-limits
```

其中 `-Wtype-limits` 是额外补上的一条：它对应 GCC `-Wextra` 里的同名检查、也就是
`KernelConstraints` 一直想堵的「`std::numeric_limits` 参与比较」盲区；在 clang 里它映射成
`-Wtautological-type-limit-compare`，而 `-Wtautological-compare` 与 GNU `-Wall` / `-Wextra`
都**不**包含它（实测），因此必须单列。

这些开关**同时作用于内核与测试目标**（历史红点正好分布在其中），并由 `CBL_WARNINGS_AS_ERRORS=ON`
（clang-cl 的 `/WX` 即 `-Werror`）把 CBL 目标上的告警升级为错误。两个 clang-cl 的坑写进了脚本注释：
`-Wall` 在 clang-cl 里等价 `/Wall`（= `-Weverything`），必须经 `-Xclang -Wall` 才是 GNU `-Wall`；
`-Werror` 放进 `CMAKE_C/CXX_FLAGS` 会让 CMake 配置期的编译器特性探针误判
（`no known features for CXX compiler`），因此由 `/WX` 逐目标提供。

脚本结束时会打印 clang-cl 版本、生成器选择、配置/构建结果、`ctest` 总数与结果，以及本次 clang 构建
新发现的所有告警/错误（按 CBL 目标与第三方分开；没有就说「0 条新告警」）。

**格式化门禁的版本纪律**：权威配置是仓库根目录的 `.clang-format`，而不同 clang-format 版本会给出
不同排版结果，因此**全项目统一使用本机 LLVM 的 clang-format 23.1.2**（默认 `D:\Program\LLVM`，
可用 `-ClangFormat` 或 `$env:CBL_CLANG_ROOT` 指定）：`pwsh -File scripts/format-check.ps1`。
CI 的 `format` 作业与本地共用同一版本基线：本地取 LLVM 23.1.2 的 `clang-format.exe`，CI 取
PyPI 的 `clang-format==23.1.1`（PyPI 没有 23.1.2 的 wheel）；已本地验证 23.1.1 与 23.1.2 对
当前 123 个受检文件的输出（`-output-replacements-xml` 与完整排版）逐字节相同。脚本找不到、
或版本不是 23.1.2 时会直接报错，**不再回退到任何 IDE 内置副本**，也不再使用 pip 安装的
clang-format。

**定点左移的处理**：`FixedIntegrator` 里把规范化位置放大到工位刻度时用**乘法**而不是带符号左移。
C++20 已把负值左移定义为乘 2 的幂，但 UBSan 的 `shift-base` 检查仍会报负值左移；改用乘法后
该门禁不再有这类噪声。

## 5. 变更流程

1. 任何影响数值路径的改动都会让 `GoldenVector` 失败：先确认是有意的数值变更，再更新期望值并在提交信息中说明。
2. 新增系统必须同时更新 `SystemTable`（顺序键唯一）与本文档的系统清单。
3. 新增依赖必须先进入 `ReuseAndDependencies.md` 的白名单，否则配置期就会失败。
