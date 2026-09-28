# 实现冻结语义

> **适用范围**：规范正文没有写、而实现已经冻结的语义。
> **权威性**：约束性——这些语义由测试与 `static_assert` 锁定。
> **状态**：与工作树代码同步。
> **最后核对**：2026-09-29。
> **相关文档**：数值口径 [NumericModel.md](NumericModel.md)、依赖与自研点 [Dependencies.md](Dependencies.md)、
> ABI 契约 [CAbi.md](CAbi.md)、宿主接入 [HostIntegration.md](HostIntegration.md)。
> **维护约定**：同类语义只写一次；规范补写正式条款后把本条标记为「已进规范」，不删除。

## 1. 力量子取 1/1024 N

接触法向力 `N_k` 的量子是 1/1024 N（`Contacts::ForceFractionBits = 10`）；换算只发生在每 tick 的配置
入口，分配本身全程整数。int32 下量程约 ±2.1e6 N。

## 2. N_k 是力预算，不是冲量

`ContactBudget` 的 `N_k` 是**力**（`LoadShare` 下 `ΣN_k = m·g`）；`SolveContacts` 把它折算成冲量
`Jn_k = N_k·dt`，且**不按当前法向速度自适应**。

**后果**：静止站姿靠 `+m·g·dt` 与重力抵消速度；位置层的无穿透**只能**由容纳扫掠保证——只做接触层不做
扫掠的宿主会让角色匀速穿地。宿主侧对接见 [HostIntegration.md](HostIntegration.md) §3.6。

## 3. contactOffset、物理半径与扫掠半径

**查询半径 = 物理半径 + skin**、**扫掠半径 = 物理半径 − skin**；`Slide` 在首次触达处**再加**一次
`SkinWidth`。三者相抵后物理球恰好停在表面。

## 4. 非有限输入一律拒绝

速度、主动冲量、质量、步长、预算或执行器上限的任一分量出现 NaN / ±Inf 时，`ProjectEnergy` /
`GetEnergyDelta` 返回零，`SolveContacts` 置 `ContactSolveFlag::NonFiniteRejected` 并撤销主动通道：
整条输入被拒绝，绝不透传进工位层。回归锁在 `Robustness`。

## 5. Up 全零表示内核 +Z

`SupportContext::UpX/Y/Z` 全为 0 表示内核约定的**精确 +Z**；写 `UpZ = 32767` 表示 1.0 的近似，会让恰好
45° 的聚合坡度余弦从 23170 掉到 23169 而被误判为 `SlopeRejected`。回归锁
`HostAnalytic.RampExactly45DegreesIsAccepted`。

## 6. 配重模型方向感知

`N_k` 分配只考虑朝向参考 up 的法线（`dot(n, up) > 0`，up 全零回退内核 +Z）；背向 up（天花板、缝隙朝下）
与水平（竖直墙）的法线被剔除并置 `BudgetFlag::NormalRejected`。回归锁在 `Robustness`。

## 7. 摩擦锥按冲量口径实现

`Jn_k ≤ N_k·dt` 且 `|Jt_k| ≤ μ_k·Jn_k`（即 `μ_k·N_k·dt`）。求解器工作在冲量域；规范 §9.9 的
`|J_t| ≤ μ·N_k` 按力口径书写会差一个 `dt` 的量纲。测试断言摩擦锥恰好饱和在 `|Jt| = μ·Jn`。

## 8. JActive / JPassive 拆分

接触求解拆成 **`JActive`**（grant 授权冲量，过 §7.1 能量预算，含制动优先）与 **`JPassive`**（法向 +
摩擦约束反力，只受 `Jn ≥ 0`、`|Jt| ≤ μ·Jn` 与执行器上限）；两者之和交给不投影的
`Physics::StepAuthorized`（与 `Step` 除投影外逐位相同）。法向支撑按 α 缩放甚至归零会让角色掉穿地面。

## 9. 迟滞 = 参与集两帧确认

`HysteresisSteps ≥ 2` 时参与集的变化需要两帧确认，`≤ 1` 即关闭；支撑帧层把上限钳到 2 并置
`SupportFlag::HysteresisStepsClamped`。内核**不引入持久状态**，上一帧接触段由调用方传入。

## 10. 台阶判定用 45° 硬几何规则

命中法线的水平分量不小于垂直分量（`2·(n·u)² ≤ |n|²·|u|²`）且 `MaxStepHeight > 0` 时，沿 up 抬升
**一次**并重试；该阈值与 `SupportPolicy::MaxSlopeCosRaw` 无关（前者答「能否抬升」，后者答「能否站立」）。

## 11. TeleportEvent 由宿主给结论

`ApplyTeleport(state, TeleportEvent, world)` 需要几何世界，与内核零几何冲突；改为宿主预查询终点并把
结论（`Clear` / `Clamped` + `ClampedTo` / `Blocked`）写入事件，内核只做确定性应用：`Blocked` 绝不静默
传送，`Reset` 走一遍规范化回写。

## 12. RelockDown 只作用于速率与角速度

周期重锁（60 tick）只作用在速率与角速度上，位置不参与：位置向下重锁会产生每周期 `q_p/2` 的单向漂移。

## 13. 定点工位层不用 CNL 弹性类型

工位层用显式定标的 `scaled_integer<int64_t, power<-24>>`，不用 `elastic_scaled_integer`：弹性类型会自动
扩位，「63 位工位 + 12 位刻度」得到 75 位需求并触发 CNL 的 `set_digits` 静态断言。保护位来自刻度差
（位置 12 位、速度 8 位），中间量在 64 位内闭合。见 [Dependencies.md](Dependencies.md) §4。

## 14. 状态哈希用 XXH64

状态哈希用 XXH64，不用 `std::hash`：后者的实现随标准库变化，不能作为回放与黄金向量的基准。依赖与版本
见 [Dependencies.md](Dependencies.md) §1。

## 15. C ABI 的布局冻结与镜像零拷贝

每个镜像类型都用 `static_assert` 冻结尺寸与关键字段偏移（`CblCanonicalState` 必须 48 B）；无隐式填充由
垃圾背景填充守卫证明——镜像 / 信封在 0xCD / 0xAB 背景下逐位相同（含 5 个调用边界信封与默认快照）；
`CblCollisionSnapshot` 做「同地址、两种视图」的重解释以避免逐接触拷贝；非 MSVC 内核目标以
`-fno-strict-aliasing` 兜底严格别名；回归锁是测试里的 `memcmp == 0`。面向绑定方的契约表见
[CAbi.md](CAbi.md) §8。
