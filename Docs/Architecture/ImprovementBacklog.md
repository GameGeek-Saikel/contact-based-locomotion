# 架构改进 backlog

范围：仅基于 `Docs/` 中的目标架构文档与论文，不包含实现细节或实验数据。
状态：open。ID 作为稳定的 issue key 使用。

## 规则

- P0 全部关闭前，不开始 PCMF 的性能或质量实现。
- 一行只有在关闭条件可从文档、契约或 gate 复现时才可关闭。
- 修复时同步更新该行链接的文档，避免文档与 backlog 分叉。

## P0：实现前必须解决

| ID | 领域 | 问题 | 改进动作 | 关闭条件 | 证据 | 状态 |
|---|---|---|---|---|---|---|
| P0-01 | 时序/计划 | `Plan N*` 在 kernel step 前就需要，但 planner 消费的是 post-step query。draft、commit、有效期、applied/proposed 都没有定义。 | 定义两槽 plan：`PlanDraft` 与 `CommittedPlan`。增加 `PlanValidFrom/To`、`AppliedPlanId`、`ProposedPlanId`。区分 refresh 与 change，只有 commit 才允许释放 anchor。 | tick N 能从 N-1 已 commit 的 plan 唯一执行；refresh 不递增 phase epoch，不触发 predictor fallback。 | [FramePipeline.md](FramePipeline.md#L14-L20)、[ContactPlan.md](ContactPlan.md#L9-L26)、[PhaseModel.md](PhaseModel.md#L21) | 待办 |
| P0-02 | 预测/接触 | 延迟文档把“预测新接触”列为 non-goal，但论文又允许 plan-confirmed 接触预测；`no force hole` 与 one-tick hole 也冲突。 | 定义三态接触：`Confirmed`、`PlanConfirmedSpeculative`、`UnpredictedTransition`。允许有界预接触力斜坡。把绝对 gate 改成 hole rate、hole impulse、hole duration。 | 目标步态的 hole 指标低于声明阈值；或者把 0-tick 主张明确限定在稳定支撑期。 | [Latency.md](Latency.md#L168-L169)、[论文](../Paper/cbl-kernel-en.tex#L615-L632)、[AnimationSystemReview.md](AnimationSystemReview.md#L54) | 待办 |
| P0-03 | 所有权/可见位移 | PCMF root、pose correction、display grounding、`--rm` 都能移动可见根；没有残差把 display root 约束到 canonical body。 | 明确 canonical proxy 与 display root 两层。增加 `DisplayRootResidual`、累计 ledger、每 tick/每 plant 上限。把 `--rm` 标为非目标调试路径。 | 每 tick 与每 plant 的可见根残差在限内；replay 包含 residual；`--rm` 不进入 authority、replay、acceptance。 | [MotionAdaptation.md](MotionAdaptation.md#L145-L170)、[AnimationRuntime.md](../Implementation/AnimationRuntime.md#L105)、[README.md](../../README.md#L15) | 待办 |
| P0-04 | 接触模型 | 默认 `N_k = mg/C cos(theta)` 在 4+ 接触或异质法向下不满足力/力矩平衡；QP 是可选；contact torque 不进入角动量。 | 3+ 接触或法向差异大时自动启用 equilibrium QP；不收敛则 fail closed；统一 static/dynamic 摩擦锥；实现 contact torque，或明确把 yaw 标为非物理有账通道。 | 多接触、异质法向、斜坡、台阶的 force/torque residual 达标；claim 文案与模型能力一致。 | [Kernel.md](Kernel.md#L64-L70)、[论文](../Paper/cbl-kernel-en.tex#L351)、[论文](../Paper/cbl-kernel-en.tex#L392)、[论文](../Paper/cbl-kernel-en.tex#L890-L893) | 待办 |
| P0-05 | 能量/制动 | 文档规则在 `L < 0` 且 `KE >= B` 时返回零冲量，等于高速时禁止制动；与 brake grant、quick-stop 冲突。 | 允许负能量冲量通过；明确 `B` 的符号和物理含义；为再生回收单独设 sink 和上限；增加最大速度急停与下坡制动用例。 | 高速制动可用；制动后能量 ledger 单调不增；brake grant 行为符合文档。 | [NumericModel.md](../Reference/NumericModel.md#L86-L107) | 待办 |
| P0-06 | 契约 | 契约位置是 `12.4 fixed m`，数值模型是 `1/4096 m`。缺 plan schedule、foothold candidates、contact frame、skeleton ID、field epoch；v2 仅 C++。 | 统一 fixed-point 表；增加 `SupportSchedule`、`FootholdCandidates`、`ContactFrame`、`SkeletonId`、`FieldEpoch`、`PlanValidFrom/To`；提供 C wrapper 或明确 C++-only 边界。 | 8 肢、多点足最坏情况可往返不溢出；`1/4096 m` 支持 45 mm slip gate；跨引擎契约测试通过。 | [ContractV2.md](ContractV2.md#L20-L27)、[NumericModel.md](../Reference/NumericModel.md#L11)、[ContactPlan.md](ContactPlan.md#L25-L26) | 待办 |

## P1：让原型可信与可规模化

| ID | 领域 | 问题 | 改进动作 | 关闭条件 | 证据 | 状态 |
|---|---|---|---|---|---|---|
| P1-01 | 稳定性 | force→phase→foot velocity→force、predictor-corrector、phase warp 形成三个闭环；只有 low-pass/deadband，没有增益、延迟或无源性裕度。 | 建立离散时间 plant 模型；定义环路增益和延迟上限；给 prediction debt 一个单调能量函数；加入 anti-windup 与 debt 饱和。 | 力阶跃、预测误差阶跃、低摩擦、接触丢失下无自激；1-tick 延迟环路仍有裕度。 | [MotionAdaptation.md](MotionAdaptation.md#L202-L212)、[Latency.md](Latency.md#L105-L107) | 待办 |
| P1-02 | 支撑几何 | 目标取最低支撑，参考取最高可达支撑；多点足 frame 不在契约；hard anchor 又可能在 hard infeasible 时释放。 | 用 support polytope/contact frame 代替单平面；明确约束优先级；把 anchor 释放变成显式事件；增加 contact frame/gradient 字段。 | 台阶边缘、脊线、跨步无浮空/穿模；每次 anchor 释放都有 reason 和 gate。 | [MotionAdaptation.md](MotionAdaptation.md#L165-L176)、[grounding-and-slopes.md](../Research/grounding-and-slopes.md#L125-L154) | 待办 |
| P1-03 | 数据/覆盖 | 20 cycles 不够覆盖 8 向 walk/jog/run；约 30 维控制空间只有 20 个 anchor；95% coverage 没有误差阈值。 | 明确 cycle 是否方向无关；若方向相关则提高预算或使用组合式 field；coverage 改为“重建误差超阈值 cell 比例”；声明 quality delta 数值。 | coverage/error gate 可数值复现；8 向步态在声明范围内；20 cycles 仍通过或正式修改预算。 | [MotionAdaptation.md](MotionAdaptation.md#L18)、[UALAssetMap.md](../Animation/UALAssetMap.md#L20-L44)、[AnimationSystemReview.md](AnimationSystemReview.md#L20-L21) | 待办 |
| P1-04 | 性能/规划 | 15 µs 阶段表没有 planner；20–40 tick plan 只使用 0.2 s 间隔的 6 个轨迹样本；冲刺时 0.2 s 已超过一个踏面。 | 单列 planner 预算；定义重规划周期、候选数、probe 数、height-field 分辨率；在 plan horizon 内重采样轨迹。 | p95 预算包含 planner；楼梯/冲刺落脚点分辨率足够；无 per-tick 超预算。 | [PerformanceBudget.md](../Reference/PerformanceBudget.md#L38-L63)、[ContactPlan.md](ContactPlan.md#L18-L38)、[Kernel.md](Kernel.md#L130) | 待办 |
| P1-05 | LOD/延迟 | mid 30 Hz pose、far 15–30 Hz，但 predictor 只预测 1 tick；跳过的 tick 会 report age >1 并 fallback。 | 引入 plan lease；区分 `Report` 与 `Plan`；committed plan 在 `[N, N+k)` 内有效；按 tier 声明预测能力。 | 30/15 Hz LOD 角色仍保持 plan 有效；fallback 在声明预算内。 | [PerformanceBudget.md](../Reference/PerformanceBudget.md#L84-L88)、[Latency.md](Latency.md#L169) | 待办 |
| P1-06 | 确定性 | replay 没有 host probe/snapshot、field epoch、job schedule；complex QP 不是 bitwise。 | 定义 replay bundle；固定 host 查询顺序、几何版本、浮点模式；`FieldEpoch` 进入契约和 replay；跨平台 bitwise 只声明到 fixed-point 路径。 | 同一 bundle 可复现；跨平台声明与实际路径一致。 | [ClaimBoundary.md](ClaimBoundary.md#L53-L56)、[FramePipeline.md](FramePipeline.md#L72)、[FieldAsset.md](FieldAsset.md#L72-L75) | 待办 |
| P1-07 | 相位/模式 | pattern 集合把 gait、方向、地形混在一个离散维度；contact window 有两个 source of truth。 | 拆成 contact regime × direction/aim × terrain adaptation；定义兼容/组合表；window 只保留一个 producer。 | “楼梯上转弯行走”有明确组合规则；pattern 数量可控；contact window 只定义一次。 | [PhaseModel.md](PhaseModel.md#L38)、[MotionAdaptation.md](MotionAdaptation.md#L89-L92) | 待办 |
| P1-08 | Slip gate | derate 公式、grace 长度、per-plant/current 组合规则缺失；toe/heel roll reset 可隐藏累计拖拽；没有闭环 controller。 | 给出 derate 公式与 grace；增加 roll-inclusive 累计 slip；明确 slip controller 的 actuator/authority，或声明仅报告。 | gate 可复现；roll 不重置累计；controller 或 report-only 行为明确。 | [SlipMetric.md](SlipMetric.md#L40-L49) | 待办 |
| P1-09 | 信任边界 | kernel geometry-free，host 决定 support、surface velocity、load transfer；契约只校验有限值、单位、范围，不校验物理一致性。 | 明确 host trusted 或校验 host evidence；增加 support reach、footprint、surface velocity、load share 检查；host probe hash 进入 replay。 | 错误 host 不能无界注入支撑/能量，或信任假设与适用范围被明确写入文档。 | [Kernel.md](Kernel.md#L87)、[grounding-and-slopes.md](../Research/grounding-and-slopes.md#L210-L213) | 待办 |
| P1-10 | 能量账本 | lift work、yaw `dL = tau dt`、collision slide 只是记账标签；没有源、汇、累计和 actuator 上限。 | 增加 `EnergyLedger` 与 `AngularMomentumLedger`；height 增加 actuator power budget；yaw 增加 reaction 或标为非物理；slide 记录耗散。 | 累计 ledger 闭合；lift work 有来源；超预算会 fail/fallback；acceptance 检查累计值。 | [ClaimBoundary.md](ClaimBoundary.md#L19-L23)、[论文](../Paper/cbl-kernel-en.tex#L127)、[论文](../Paper/cbl-kernel-en.tex#L892) | 待办 |

## P2：生产化与边界清理

| ID | 领域 | 问题 | 改进动作 | 关闭条件 | 证据 | 状态 |
|---|---|---|---|---|---|---|
| P2-01 | 网络/回滚 | Status 说 network 未实现，但 Coupling 已描述 reconcile/rollback。 | 定义 wire format、client prediction、rollback bundle；或从架构范围移除。 | 有可执行的网络模型，或文档不再暗示已支持。 | [Status.md](Status.md#L26)、[Coupling.md](Coupling.md#L109) | 待办 |
| P2-02 | 外部权威 | montage、clamber、ragdoll、vehicle 只有一段 handoff 描述。 | 定义 authority token、freeze/resume 状态机、事件窗口、state/teleport correction。 | handoff 可回放、可测试、无静默位移。 | [Coupling.md](Coupling.md#L109) | 待办 |
| P2-03 | 热重载 | 原子 swap 已定义，但 staggered jobs/pose buffer 的 lifetime 没有规则。 | 增加 `FieldEpoch` handshake、refcount/quiesce、旧 field 回收；`FieldEpoch` 进入契约和 replay。 | swap 期间无 use-after-free、无混合 field 决策。 | [FieldAsset.md](FieldAsset.md#L72-L75) | 待办 |
| P2-04 | 作者管线 | LDF → field build → coverage/validation 未连通；contact annotation 无 schema/provenance。 | 定义 annotation schema、build provenance、validation 命令；把 tool 纳入 gate。 | 能从 LDF 一步生成并验证 field；失败可定位。 | [Kernel.md](Kernel.md#L101)、[FieldAsset.md](FieldAsset.md#L39-L46) | 待办 |
| P2-05 | 非人形 | 六腿是 static stance slice；动态 gait、phase pattern、retarget 未定义。 | 给出 tripod/hexapod pattern、phase offsets、retarget 验证；单独 field prior。 | 六腿角色能走、能转、能上下坡，且不依赖 species branch。 | [论文](../Paper/cbl-kernel-en.tex#L241-L243) | 待办 |
| P2-06 | 轨迹奇点 | `P/(m v_k)` 与 `a_turn dt / v_k` 在 v=0 无定义。 | 增加 `v_eps`/standstill 分支；定义零速转向与起步。 | 静止、低速、反向起步均无 NaN/无穷加速。 | [MotionAdaptation.md](MotionAdaptation.md#L117-L125) | 待办 |
| P2-07 | 置信度/空后端 | `PhaseConfidence` 无校准/阈值来源；null backend 没有 plan 来源。 | 定义 confidence estimator、校准、阈值；定义 null plan 或 host plan fallback。 | confidence gate 可复现；null backend 能驱动完整 tick。 | [Animation.md](Animation.md#L89)、[PhaseModel.md](PhaseModel.md#L74) | 待办 |

## 执行顺序

| 阶段 | 目标 | 包含项 | 产出 |
|---|---|---|---|
| S0 | 让规范可执行、契约可传输 | P0-01 至 P0-06 | 修订后的 tick 图、plan 生命周期、contract v2、claim 文案 |
| S1 | 让物理与原型可信 | P1-01 至 P1-03、P1-09 | 稳定性论证、支撑几何、coverage gate、host 信任模型 |
| S2 | 让 crowd、数据、确定性成立 | P1-04 至 P1-08、P1-10 | planner 预算、LOD plan lease、replay bundle、能量账本 |
| S3 | 生产化 | P2-01 至 P2-07 | 网络/外部权威、热重载、作者管线、非人形、ABI |

前三个 P0 是架构阻断项。P0-06 应与它们一起落地，因为 plan、display-root、contact-frame 字段都由这三个问题引入。
