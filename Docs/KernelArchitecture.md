# 内核模块

Cbl 的模块、依赖与系统表。

## 模块

| 模块 | 命名空间 | 内容 |
|---|---|---|
| `Cbl/Core/Contacts` | `Cbl::Kernel::Contacts` | 快照、探针、支撑、预算、求解、对等耦合、collide-and-slide |
| `Cbl/Core/Coupling` | `Cbl::Kernel::Coupling` | 量化契约（`MotionQuery` / `MotionReport` / `MotionLedger` / `HeightRequest`）、`CouplingScheduler`、`AnimGaitState`（`MotionReport` 的 §9.13 投影，经 Bridge）、`PoseOffsetLedger`、脚滑比 |
| `Cbl/Core/Locomotion` | `Cbl::Kernel::Locomotion` | 权威、输入归并、意图、冲量档、运动模式 |
| `Cbl/Core/Physics` | `Cbl::Kernel::Physics` | 规范化状态、工位层、介质、能量预算、积分器 |
| `Cbl/Core/Replay` | `Cbl::Kernel::Replay` | XXH64、状态哈希、回放帧 |
| `Cbl/Core/Time` | `Cbl::Kernel::Time` | 物理率、提交率、tick 时钟 |
| `Cbl/Math` | `Cbl::Kernel::Math` | 量子、量化、定点算术、标量别名 |
| `Cbl/Ecs` | `Cbl::Kernel::Ecs` | 组件/系统契约 |
| `Cbl/Abi` | C 符号 | 稳定 C ABI 门面 |

公开入口：`Cbl/Cbl.h`。C ABI 入口：`Cbl/Abi/CblAbi.h`。

## 依赖

~~~
Abi        -> Contacts, Locomotion, Physics, Replay
Contacts   -> Math, Replay, Time
Contacts/Solve -> Physics, Locomotion
Contacts/Slide -> Physics, Time
Locomotion -> Contacts, Math, Physics
Ecs        -> Physics, Locomotion
Replay     -> Physics, Locomotion
Physics    -> Math, Time
Math, Time -> 内核内依赖：空
~~~

规则：

- `Cbl/` 在与引擎解耦的环境编译并运行内核测试。
- 内核链接闭包：CNL、xxHash。
- `Math/` 与 `Time/` 位于依赖底层。
- 动画运行时与 Bridge 位于 `Cbl/` 之外。

## 系统表

| 阶段 | 系统 |
|---|---|
| Input | `MergeInputSnapshot` |
| Intent | `ResolveIntent` |
| Authority | `Arbitrate` |
| Contact | `BuildContactBudget` -> `SolveContacts` -> `StepWithContacts` |
| Impulse | `ProjectEnergyBudget` -> `IntegrateMomentum` -> `RelockQuantizedState` |

执行顺序按 `(Stage, OrderKey)` 升序。
