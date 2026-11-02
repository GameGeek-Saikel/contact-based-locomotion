# 移动算法数学验证报告

本文件记录 `Cbl/` 纯移动内核在 2026-10 的数学验证结果、修复项与仍未声明的边界。

## 1. 结论口径

“数学完备”在本报告中指：**相对于下面显式列出的模型与定义域**，每条命题都有推导/误差界与可重复的机器证据；已发现反例已修复或转为失败关闭；域外输入不静默产生位移、速度或能量收益。

本报告**不**声称“任何可能输入都不存在算法错误”。非声明见 §7。

## 2. 模型与单位

状态：`CanonicalState` 是位移权威；`WorkingState` 保存步内高精度值与误差反馈残差。

| 量 | 量子/单位 |
|---|---|
| 位置 | 1/4096 m（工位层 1/2^24 m） |
| 速率 | 1/65536 m/s |
| 方向 | Q0.15 |
| 角速度 | 1/65536 rad/s |
| 质量 | 1 g |
| 冲量 | 1/65536 kg·m/s |
| 法向力（诊断） | 1/1024 N |
| 功率 | 1/1024 W |
| 步内 τ / 时间轴 | 1/2^20 |

接触静力模型（Stage A）：

~~~text
Σ (N_k n_k + t_k) = m g e_z
Σ r_k × (N_k n_k + t_k) = 0
N_k >= 0,  |t_k| <= mu_k N_k
minimize Σ [w_n (N_k - N_k^0)^2 + w_t |t_k|^2]
N_k^0 = m g cos(theta_k) / C
~~~

求解器见 `Cbl/Core/Contacts/Equilibrium.cpp`；动态法向入射吸收/切向修正仍由 `SolvePassivePoint` 负责，两者分开记账。

## 3. 命题账本与证据

| # | 命题 | 证据 |
|---|---|---|
| C1 | 量化/反量化往返误差 ≤q/2，饱和与符号边界闭合 | `QuantizationTest`、`KernelHardening` 的边界用例；随机性质测试留作扩展 |
| C2 | 定点 `MulDivRound/ShiftRight/IntegerSqrt` 无 UB、上界正确 | `FixedMathTest`、`KernelHardening.IntegerSquareRootHandlesTheTopOfTheRange` |
| C3 | 恒定加速度梯形积分与解析解一致；零/非法步长失败关闭 | `IntegratorTest.FreeFall...`、`KernelHardening.ZeroDelta...`、新增非零冲量零步长用例 |
| C4 | 主动能量投影 `ΔE ≤ P·dt`，制动优先、非有限拒绝 | `EnergyBudgetTest`、`SearcherAttack.EnergyLedgerIdentity...`、`NoSpeedGain...` |
| C5 | 法向支撑不再受 1/1024 N 力量子漂移影响 | `SearcherAttack.ForceQuantumDriftIsEliminatedForLightCharacters`：0.1–1e6 kg 静置 60 s 漂移均为 0 |
| C6 | 异质法线满足力/力矩平衡与摩擦锥 | `ContactEquilibrium.*`：残差 ≤5.2e-7 N / N·m，锥违反 0 |
| C7 | C≥4 使用确定性 QP，输入顺序无关 | `ContactEquilibrium.EightContactsWithOffsetComRemainBalanced`、预算按键序；`SolveContactsUsesEquilibriumModelEndToEnd` |
| C8 | 单位换算：长度/速度/力/冲量为长度^1，力矩/角冲量/能量为长度^2，角速度为长度^0 | `ContactContract.TorqueAndAngularVelocityUseDifferentLengthPowers`、`UnrealCentimeterConversionsAreExact`、`PseudoVectorRoundTrips` |
| C9 | 输入归并对同一窗排列逐位确定 | `InputMerge.FixedPointSumIsPermutationIndependentAtQuantizationBoundary`（旧实现在该元组上差 1 LSB） |
| C10 | 外部写状态后旧残差不会复活 | `KernelHardening.ResetWorkingStateDropsOldResiduals` |
| C11 | 巨大 tick/时长不触发乘法回绕或 `llround` 域错误 | `StepSchedule.HugeTicketIndices...`、`TickCountForSecondsFollowsSubmissionRate` |
| C12 | 定点路径支持持续冲量，和浮点同阶 | `Integrator.FixedSustainedImpulseMatchesTheFloatPath` |
| C13 | 非有限 decay、极小动画推进、LDF 填充不产生错误状态 | `ForcedMomentum.NonFiniteDecay...`、`FootSlip.TinyAnimation...`、`Ldf.BinaryRoundTrip...` |

## 4. 已修复的确定性缺陷

1. **零步长仍可加力**：`Step`/`StepAuthorized` 以前在 `dt = 0`/非法时仍把非零瞬时或持续冲量并入速度。现在统一失败关闭，状态与工位层逐位原样返回；定点路径原本已关闭。
2. **力量子漂移**：求解器以前把 `N_k` 先量化到 1/1024 N；0.1 kg 角色 60 s 漂移 0.267 m/s。现在求解器用未量化的 `m·g·cosθ/C`，量化只留在宿主诊断字段 `NormalForceRaw`。
3. **伪向量单位错误**：旧 `TransformPseudoVector*` 对 Unreal cm 把角速度也除以 100，把力矩只除以 100（应为 10000）。新增按量纲拆分的 API，旧接口保留但标注为长度^1 兼容接口。
4. **输入归并顺序**：浮点加法不满足结合律；反例 `(-1, -0.437, 0.937)` 的不同排列会在 1/127 边界差 1 LSB。现在用固定点整数累加后只量化一次。
5. **滑走账本**：`consumed` 与 `remaining` 不再各自舍入，剩余量由前者反算，账本精确闭合。
6. **LDF 填充**：写入端使用逐成员零化副本，padding 不进入哈希/烘焙块；读取端按字段校验。
7. **时间边界**：`GetTickCountForSeconds` 拒绝 NaN/Inf；大 tick 的 `k·P` 用商余分解避免 uint64 回绕。
8. **强制位移/脚滑**：NaN 衰减率被拒绝；动画推进小到比值 Inf 时按高侧告警而不是 Ok。
9. **运动模式包络**：`ΣF_max < m·a_target` 现在显式取 `a_target = VTargetMps / 1 s`，不再把 m/s 直接当 m/s²。
10. **QP 档落地不吸能**：`BudgetModel::Equilibrium` 以前直接以静力扳手结束，结构上吸收不了入射动量
    （v_z = −5 m/s 时 Jz 只有 13.08，统一法则是 413.08）。现在逐点补按几何接触点等分的法向入射项，
    速度为零时结果逐位不变（`ContactEquilibrium.SolveContactsAbsorbsIncidenceVelocity`）。
11. **强制位移被并入接触主动通道**：击飞冲量曾与主动冲量一起进 `BaseImpulse`，无授权时被整条丢弃、
    有授权时被功率预算缩放。现在按 §12.2 直接叠加到积分冲量（`HostBackend.ForcedImpulseIgnoresAuthorizationAndPowerBudget`）。
12. **滑动配置忽略宿主步长**：`MakeSlideConfigFromSupportPolicy` 曾硬写 1/60 s，非 60 Hz 宿主的去穿透预算
    会差整数倍。现在由调用方传入自己的 `TickDelta`。

## 5. Stage A 均衡求解器

- 位置：`Cbl/Core/Contacts/Equilibrium.h/.cpp`；接口 `SolveContactEquilibrium`。
- 变量：每点 `(N, u1, u2)`，`t = mu1 u1 e1 + mu2 u2 e2`，锥 `||u|| <= N`。
- 对偶投影梯度 + Nesterov，步长用 `trace(A W^-1 A^T)` 上界（避免幂迭代低估导致发散），固定 1024 轮上限；力/力矩残差容差 1e-6。
- 结果：合力/合力矩、逐点法向/摩擦、锥违反、迭代数、诊断位。
- 集成：`BudgetModel::Equilibrium` 走 QP，失败严格回退旧路径并置 `EquilibriumFallback`。QP 只给静力载荷，
  法向入射吸收由本层在逐点冲量上补 `m·max(0, −v_n)/N_geometry`（速度为零时不改变静力平衡）；切向相对速度
  修正仍未与 QP 的静力摩擦统一验收，因此默认仍为 `LoadShare`。

测试结果（本机 MSVC RelWithDebInfo）：

~~~text
EQ flat force=(0,0,784.8) torque=(0,0,0) residual=(0,0)
EQ hetero force=(-5.18e-7,0,784.8000005) torque=(0,-4.98e-7,0) residual=5.18e-7
EQ slope force=(-9.6e-8,0,784.8000001) torque=(0,0,0) residual=9.59e-8
EQ eight residual=(5.82e-7,5.82e-7) cone=0 iters=326
EQ infeasible residual=442.8 flags=0x4 iters=1024
~~~

不可行（μ < tanθ）场景返回 `NotConverged`，不伪造平衡。

## 6. 测试与门禁

本次直接重编译并链接（MSVC RelWithDebInfo）：

- `CBLKernelTests`：**453/453** 通过（55 个 suite）。
- `CBLAcceptanceTests`：**33/33** 通过。
- 新增 `EquilibriumSolverTest` 8 条；更新 `ContactContractTest`、`InputMergeTest`、`IntegratorTest`、`KernelHardeningTest`、`StepScheduleTest`、`ForcedMomentumTest`、`CouplingTest`、`LdfTest`、`SearcherAttackTest`。
- `cmake --preset dev` 配置通过；`Cbl/Core/Contacts/Equilibrium.cpp` 与 `Test/Contact/EquilibriumSolverTest.cpp` 已进入生成的 `build.ninja`。
- `cbl_abi_c_test.c` 以 C 编译器独立编译通过；`Equilibrium.cpp`、`Solve.cpp`、`FixedIntegrator.cpp`、`InputMerge.cpp` 以 clang-cl 23.1.2 `/W4 /WX` 独立编译通过；`format-check` 与 `lint-source-patterns` 均通过。

正常门禁命令仍为：

~~~cmd
pwsh -File Build\cbl.ps1 -Task all
Build/build-clang.ps1 -Action All
pwsh -File Build/lint-source-patterns.ps1
pwsh -File Build/format-check.ps1
~~~

当前 DSH 沙箱下 Ninja 无法完成子进程（连 `cmd /c exit 0` 都挂起），因此本机验证用 CMake 生成的编译命令直接调用 `cl.exe`/`link.exe`；CMake 源列表已同步，需在正常 CI/终端重跑上述门禁确认。

## 7. 非声明与残余风险

1. **默认路径仍是 LoadShare**：Stage A QP 已验证并可选；法向入射吸收已并入 QP 档，但切向动态修正
   仍未与 QP 静态载荷统一验收；默认切换前必须重跑全部验收与 Demo。
2. **全速度级 LCP 未实现**：S19 的“互补”在本报告指静力载荷的非负/主动集/固定顺序；逐点动态层只保证“接近才吸收、分离不吸收”。全局速度互补未声明。
3. **角动量/力矩驱动未实现**：`YawRate` 不被接触力矩更新；S18 的力矩平衡是静力扳手平衡，不是 3D 刚体动力学。
4. **定点接触 QP 未实现**：定点路径已补持续冲量，但 `StepWithContacts` 仍只有浮点路径；跨平台接触逐位一致未声明。
5. **单位往返**：Unreal cm 的力矩/角冲量按长度^2 换算，1/10000 在 1/2^24 原始域除不尽；往返误差至多一个宿主扭矩量子（10000 原始单位），这是量化误差而非比例错误。
6. **输入切批**：同一窗排列逐位一致；拆成多次 `MergeInputSnapshot` 调用时每次各自量化，不承诺与整窗相同。
7. **域外质量/坐标**：求解器用 double 精确力，但 `NormalForceRaw` 诊断仍会在约 ±2.097e6 N 饱和；超出推荐质量/坐标范围的宿主输入仍应在外层校验。
