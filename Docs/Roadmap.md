# 路线图与待办

> **适用范围**：全仓库唯一的未完成事项清单：阶段门槛、规范待补条款、待定项与未决技术问题。
> **权威性**：计划性——只列**未完成**的事。
> **状态**：M0 已完成；M1–M4 未开始，条目按「能独立验收」的粒度排列。
> **最后核对**：2026-09-29，逐条对照工作树代码与 [ImplementationNotes.md](ImplementationNotes.md)。
> **相关文档**：阶段验收现状 [Testing.md](Testing.md)、实现冻结语义 [ImplementationNotes.md](ImplementationNotes.md)、文档入口 [00-index.md](00-index.md)。
> **维护约定**：完成一项就把该条从本文删除，并把结果写进规范正文或 [ImplementationNotes.md](ImplementationNotes.md)。

## 1. 阶段与退出门槛

门槛的**规范条文**在 [CBL架构实现规范.md](../CBL架构实现规范.md) §17；本表是它的跟踪视图（只标注做没做），
不改写条文本身。

| 阶段 | 交付物 | 退出门槛 | 状态 |
|---|---|---|---|
| M0 内核 | `Cbl/` 全模块 + 无引擎测试台 | 搜索器攻击测试通过；一致性 D1–D5 全过；三档连跳数值复现 | ✅ 已完成（证据见 [Testing.md](Testing.md) §4） |
| M1 宿主接入 | 单宿主 Backend，替换速度模型，沿用现有动画 | 实机测出 A-1–A-4；位移层增量 ≤ +50% | ⬜ 未开始 |
| M2 接口对接 | 接通 §13.1 的四类感知量 + 脚滑 CI 指标 | 距离比指标报警生效；每角色总预算达标；P0–P3 分级生效 | ⬜ 未开始 |
| M3 非人形切片 | 六足与指定多肢体垂直切片 | 同一数据格式、零分支代码；推腿转向为涌现；四条硬约束生效 | ⬜ 未开始 |
| M4 数据规范 | LDF（Locomotion Description Format，移动描述格式）schema + 烘焙工具 + 编辑工具 | 同一 LDF 源文件可烘焙为不同宿主的运行时表 | ⬜ 未开始 |

范围外项（跨机器一致性、定点化之外的网络同步与回滚）由对应层在 `Cbl/` 之上叠加。

## 2. 规范待补条款

规范正文尚未给出正式条款、而实现已经冻结的条目。每条都应改写为规范正文的一段可验收
条款；行为现状见 [ImplementationNotes.md](ImplementationNotes.md)。

本节**只用普通条目**，不使用复选框：按维护约定，完成一项就从本文删除，留下未完成的条目本身
即表示未完成。凡是行为已由实现冻结、并在 [ImplementationNotes.md](ImplementationNotes.md) 有对应条目的，都在本条
末尾注明「行为已冻结（ImplementationNotes §n）」——去掉标注就是本条可以删除的信号。

### 数值与时间

- §15.1 需要显式 `OwnerKind::None`（纯旋转 act、纯速度帽 act 的归属）。
- §15.1 需要显式 `budgetScope`（`Own` / `SharedAir` / `VMaxOnly` / `None`），对应 §8.1 的 `budget` 三态。
- §4 步骤 5.7 的 `SlideConfig` 需要「恒定物理步长」字段（`StepsPerSecond` 的倒数，不是提交率 tick 的时长）。
- §4 步骤 5.7 / §16.4 的 `ApplyTeleport` 需要写明「宿主给终点结论、内核只做确定性应用」。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §11）。

### 接触、预算与求解

- §9.4 需要补**力量子**（1/1024 N）与其量程。
- §9.4 需要补**迟滞**语义（参与集两帧确认、无持久状态、上限 2）。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §9）。
- §9.4 需要确认两种法向力模型的语义（`StaticallyDeterminate` 每点承担全重 / `LoadShare` 按份额分摊、余数按 `ContactKey` 升序补齐）。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §2 明确了 `N_k` 是力预算；两种模型本身由 `ContactBudget` 的单元测试锁定）。
- §9.4 / §9.9 需要澄清**摩擦锥量纲**（力还是冲量；本仓库按冲量口径）。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §7）。
- §9.4 的 `perPoint` 需要含表面速度；§9.9 需要**执行器上限表**（`ThrustLimit`，上限 ≤ 0 表示不限）。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §8）。
- §7.1 需要写明**功率预算只约束主动发力**，不约束接触 / 支撑反力（`JActive` / `JPassive` 的正式条款）。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §8）。
- §15.2 的 `ContactWrench` 需要给出力矩参考点（本仓库取调用方给出的质心）。
- §16.3 需要按实现修订依赖方向：`Contacts/Solve` → `Physics` + `Locomotion`。
- §9.3 / §4 步骤 5.7 需要写明 `contactOffset`、物理半径与扫掠半径三者关系。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §3）。
- §9.14 / §15.2 需要写明 `SupportContext::Up` 的「全零 = 精确 +Z」语义。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §5）。
- §9.4 需要写明**配重模型方向感知**（背向 up 的法线被剔除）。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §6）。
- §7.1 / §4 步骤 5.5 需要写明**非有限输入一律拒绝**的语义。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §4）。
- §9.7 需要 `SupportQuality` 的四值判定谓词与无状态迟滞语义（`Confirmed` / `Retained`）。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §9，其中「无状态迟滞」与支撑帧的两帧上限）。
- §9.4 需要接触聚合的权重公式（严格凸组合，保证聚合法线落在接触锥内）。
- §6.1 / §15.2 需要材质摩擦表与 `OneWay` 门控的宿主义务（缺失时中性占位 μ ≡ 1.0）。行为已冻结（`ContactBudget.OneWayGateUsesRelativeVelocity` 与同套件的材质摩擦表用例）。
- §4 步骤 5.7 需要写明台阶的 **45° 硬几何规则**（与 `MaxSlopeCosRaw` 无关）。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §10）。

### 宿主接入与不变量

- §4 步骤 5.7 需要写明「容纳扫掠是位置层非穿透的唯一保证」这一接入前提。行为已冻结（[ImplementationNotes.md](ImplementationNotes.md) §2 后果段）。
- §7.5 / §18 S6 的判据与力量子的关系需要写清（轻角色下 1/1024 N 的量化漂移；阈值是否质量相关）。
- §7.5 的「无外部冲量」与动态表面的关系需要写清（摩擦做功属 §7.4 的 `ΣW_ext`）。
- 开发计划 §3 的 **N1–N21 不变量**需要在规范正文或附录给出定义；覆盖清单见 [HostIntegration.md](HostIntegration.md) §7，术语表已登记为「计划中」。
- 开发计划 §3 的 **D13 / N19–N21**（对等耦合三档）需要正式条款：位置可推演、速度不可。行为已冻结（`PeerCoupling` 与 `HostInvariant` 的端到端用例，见 [HostIntegration.md](HostIntegration.md) §7）。

## 3. 待定项

| # | 待定项 |
|---|---|
| B1 | 键鼠玩家空中 A/D 的反馈形态：仅动画反馈，或给极小 `SteeringAuthority` |
| B2 | 定点内核的适用范围：全路径，或仅竞技路径（跨平台逐位一致性已由 CI 的三系统黄金向量比对保证） |
| B3 | 姿态稳定契约的收敛策略：动画侧主导，或物理侧主导 |
| B4 | 接触 QP（二次规划）的下采样率取值 |
| B5 | LDF schema 的版本演进策略 |
| B6 | 前摇默认档位取值 |
| B7 | 移动技巧的说明文档层级 |
| B8 | 跳跃 `t_max` 的项目默认值：0 或 0.1 s |
| B9 | 搜索器攻击测试的搜索算法与预算（当前为确定性 (1+1) 爬山、352 次评估） |
| B10 | `alpha` 在非玩家角色上的默认取值 |

## 4. 未决技术问题

- **接触 QP 与下采样**：规范 §9.9 给 C ≥ 4 的接触点留了「最小二乘 + 锥约束」的能力上限与 20 Hz 下采样；
  内核当前只实现 C ≤ 3 一栏的 O(C) 直接加总 + 逐点锥投影，C 较大时仍走同一确定性路径。
  是否引入 QP、若引入取什么下采样率，见待定项 B4。
- **回放格式版本字段**：回放帧目前没有 version 字段 / 文件头；组件编号一旦需要删除就必须先引入格式版本。

## 5. 尚未实现的能力

| 能力 | 归属 | 说明 |
|---|---|---|
| `LocomotionPattern`、`TractionBlend` | M1/M2 | 运动模式数据表与地形牵引混合 α 的运行时表 |
| 介质 / 转向曲线表 | M1 | §6.3 的转向约束与介质参数尚未落成数据表 |
| `ForcedMomentum` 与账本登记 | M1 | 强制位移通道与独立账本 |
| 动画接口四类感知量 | M2 | §13.1 的感知量与 `AnimGaitState` 回馈 |
| 脚滑健康度指标接入动画侧 | M2 | 指标与 ±5% 谓词已进 CI，动画侧尚未接 |
| 六足垂直切片 | M3 | §18 S4 的推腿转向涌现 |
| `data/`（LDF schema 与烘焙）、`host/{unreal,unity,custom}`、`debug/`（探针视图与回放） | M4 | 目录尚未创建，规范 §16.2 已标为规划布局 |
| 真实引擎宿主 Backend | M1 | 参考适配器（`Demo/Host/Geometry`）已可运行，但只覆盖无引擎的参考几何 |


