# 系统总览

系统由三个部分组成：Kernel 求解身体位移，Animation 求解姿态与接地，Coupling 负责契约、调度与账本。

| 层 | 职责 | 代码 |
|---|---|---|
| Kernel | 规范化状态、权威、冲量、摩擦、接触、collide-and-slide | `Cbl/` |
| Animation | Motion Matching、环境特征、长时程查询、过渡、根运动、脚锁、地面重基、姿态求值 | `Animation/`（已实现）；Demo 适配在 `Demo/Animation` |
| Coupling | `MotionQuery` / `MotionReport` / `MotionLedger`、固定 tick、1 tick 闩锁、降级 | `Cbl/Core/Coupling`（契约 + 调度） |

## 所有权

| 量 | 写者 | 读者 | 延迟 |
|---|---|---|---|
| 身体位置、速度、朝向 | Kernel | Animation、Coupling、渲染 | 当前 tick |
| 身体高度 | Kernel（宿主的包含层扫掠 + 地面吸附，见 [Kernel.md](Kernel.md)） | Animation、Coupling | 当前 tick |
| 接触平面、法线、摩擦 | Kernel | Animation、Coupling | 当前 tick |
| 骨架姿态、关节变换 | Animation | 渲染、形状快照、Coupling | 当前 tick |
| 脚锚、脚相位 | Animation | Kernel、Coupling | 1 tick |
| 根运动差 | Animation | Coupling | 1 tick |
| 未来轨迹 | Intent / Kernel | Animation、Coupling | 当前 tick |
| 权限模式 | Coupling | Kernel、Animation | 当前 tick |
| tick 时间 | Scheduler | 所有层 | 当前 tick |

## tick 数据流

~~~
tick N
  input -> intent -> authority
  Kernel.Step(state N-1, contact snapshot N-1) -> state N
  MotionQuery = { state N, trajectory, support planes }
  Animation.Tick(MotionQuery) -> raw pose N + MotionReport N
  Coupling.Reconcile(MotionQuery, MotionReport N, ledger)
    -> HeightRequest + PoseAdjustment
  Animation.Apply(PoseAdjustment) -> final pose N
  Coupling.Latch(MotionReport N) -> served at tick N+1
  write shape snapshot N
~~~

## 设计规则

- 每个量由单一层写入。
- 跨层数据采用 POD、固定容量、统一量化域。
- Animation 输出姿态、脚锚、根运动差；Kernel 输出身体状态与接触几何。
- Coupling 保存权限、残差、延迟与降级状态。
- 权限模式采用迟滞切换；切换 tick 写入单一权限。
- 渲染插值作用于最终姿态；gameplay 读取 tick 快照。

## 当前状态

| 部分 | 状态 |
|---|---|
| Kernel M0 | 完成 |
| Kernel M1 宿主后端 | `Cbl/Host/Backend` 已实现 |
| 动画采样器 | `Demo/Animation/AnimationPlayer`：采样、批处理、外部 local pose 写回 |
| 动画运行时 | `Animation/`：57 维 MM、轨迹预测、AABB、inertialization、脚锁、地面重基、根账本；已接入 Demo |
| 融合 Demo | 默认入口：内核力驱动位移 + 表面表（μ_s/μ_k/ρ）+ §13.6 滑移门禁（`Demo/App/AnimationLab/Lab/LabKernel.*`） |
| Coupling | 量化契约与调度已实现：`Contract.h`、`Scheduler.h`；`AnimGaitState`、`CouplingLatch`、`PoseOffsetLedger` |
| 完整 Bridge | Stage C 实现 `MotionQuery` / `MotionReport` / `MotionLedger` |

接口与数据流细节见 [Animation.md](Animation.md)、[Coupling.md](Coupling.md)、[FramePipeline.md](FramePipeline.md)。
