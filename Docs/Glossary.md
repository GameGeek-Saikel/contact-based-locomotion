# 术语与缩写

> **适用范围**：全仓库文档、代码注释与提交信息中的术语、缩写、量符号与命名写法。
> **权威性**：约束性——术语用法的唯一依据；与规范正文冲突时以规范为准，并回来修正本表。
> **状态**：随文档集同步；本表只解释含义，不记录实现进度，也不复制会漂移的数字。
> **最后核对**：2026-09-28，逐条对照工作树代码与 [CBL架构实现规范.md](../CBL架构实现规范.md)。
> **相关文档**：数值口径见 [NumericModel.md](NumericModel.md)；实现留痕见 [ImplementationNotes.md](ImplementationNotes.md)；文档入口见 [00-index.md](00-index.md)。
> **维护约定**：新术语先在本表登记再使用；「常见写法」是被接受的写法，不强制改名。

## 1. 缩写与专名

表的五列沿用《C++ 开发手册》9.1 的写法：最简写法（极小作用域才可用）、常见写法（工程代码首选）、
原词、含义、使用说明。

| 最简写法 | 常见写法 | 原词 | 含义 | 使用说明 |
|---|---|---|---|---|
| CBL | CBL | Contact-Based Locomotion | 本项目名称：基于接触的移动内核 | 首次出现写全称；模块前缀为 `Cbl/`、CMake 目标前缀 `CBL::` |
| LDF | LDF | Locomotion Description Format | 移动描述格式（规范 §15.4）：Profile、曲线、材质表与运动模式构成的数据包 | 只读数据；烘焙与编辑工具属 M4 |
| ECS | ECS | Entity-Component-System | 实体-组件-系统 | 内核**不实现** ECS，只交付契约，见 [EcsContract.md](EcsContract.md) |
| ABI | ABI | Application Binary Interface | 二进制接口：类型布局、调用约定与导出符号 | 本仓库特指 C ABI 门面，见 [CAbi.md](CAbi.md) |
| MomentumState | CanonicalState | Momentum state | 规范对权威位移状态的称呼；实现类型名为 `Physics::CanonicalState`（48 字节定标整数） | 规范正文写 `MomentumState`，代码与 Docs 写 `CanonicalState`，两者指同一对象 |
| Locomotion | Locomotion | Locomotion | 位移权威授权与仲裁模块（规范 §10） | 位于 `Cbl/Core/Locomotion/`；提供 `AuthorityGrant` 与四条仲裁规则 |
| AuthorityGrant | AuthorityGrant | Authority grant | 位移权威授权：线 / 角动量归属、发力权、预算归属与门控掩码 | 一等对象；布局与字段见规范 §15.1 与 [HostIntegration.md](HostIntegration.md) |
| POD | POD | Plain Old Data | 无虚函数、可平凡复制、标准布局的纯数据 | 快照与 ABI 镜像必须是 POD，且不得有隐式填充 |
| AoS | AoS | Array of Structs | 结构体数组：一个元素的所有字段连续存放 | 受测存储形状之一，另两种是紧凑字节与分块 |
| SoA | SoA | Struct of Arrays | 数组的结构体：同名字段各自成数组 | 探针请求批次用 SoA |
| QP | QP | Quadratic Programming | 二次规划：接触点较多时求最小二乘解并施加摩擦锥约束 | 规范 §9.9 的能力上限；内核当前只做 O(C) 直接加总 + 逐点锥投影 |
| CCD | CCD | Continuous Collision Detection | 连续碰撞检测：宿主物理世界里的扫掠查询 | 宿主职责；内核零几何，只消费扫掠结果 |
| tps | tps | ticks per second | 状态提交率：每秒提交多少个状态 tick（20 / 60 / 64 / 128） | 与物理率 Hz 是两件独立的事；不要写「tick 率」 |
| Hz | Hz | Hertz | 物理更新率：每秒多少个物理步（40–240，默认 60） | 写「物理 60 Hz」，不要写「60 fps」 |
| A-1 … A-4 | — | — | 规范 §14.1 的四个性能指标 | 引用时写明是哪一条，例如「A-2 = 扫掠次数」 |
| N1 … N21 | — | — | 计划中的不变量编号（N1 无穿透、N6 无授权不加速等） | 正式定义尚未进规范正文；覆盖清单见 [HostIntegration.md](HostIntegration.md) §7 |
| P0 … P3 | PriorityTier | — | 同屏角色分级：P0 玩家与近距、P1 场内 NPC、P2 远距、P3 远景人群 | 预算数字的唯一出处是规范 §14.2 |

## 2. 量与符号

| 最简写法 | 常见写法 | 原词 | 含义 | 使用说明 |
|---|---|---|---|---|
| tau（τ） | Tau | — | 扫掠命中的时间比例 ∈ [0, 1]，量子 1/2^20 | τ = 0.25 表示命中在位移的 1/4 处；只在宿主回填与 Slide 子步里出现 |
| N_k | NormalForce_k | Normal force | 第 k 个接触点的法向力（单位 N） | 是每 tick 的**力预算**而不是冲量；求解层取 `Jn_k = N_k·dt` |
| J | Impulse | Impulse | 冲量（kg·m/s） | 与 N_k 量纲不同，不可直接比较或混写 |
| JActive | ActiveImpulse | — | 主动通道冲量：由 `AuthorityGrant` 授权，并过 §7.1 的能量预算投影（含制动优先） | 只有这条通道受功率预算约束 |
| JPassive | PassiveImpulse | — | 被动通道冲量：法向与摩擦约束反力，只受 `Jn ≥ 0`、`\|Jt\| ≤ μ·Jn` 与执行器上限 | 不受功率预算约束；把它归零会让角色穿地 |
| t_windup | WindupTime | — | 前摇时长：起跳到发力之间的时间 | 规范 §12.1 连跳三档的档位参数 |
| A_landing | LandingAbsorption | — | 落地吸收系数 ∈ [0, 1]：落地后保留水平速率的比例系数 | 保留率公式见 §12.1；实测口径见 [Testing.md](Testing.md) |
| P_air | AirPower | — | 空中功率预算档位：0 / 50 / 200 / 520 / 2000 W | §8.1 的 `budget: shared(P_air)` 即取此档 |
| q_p | PositionQuantum | — | 位置量子 1/4096 m | 全部量子与死区公式见规范附录 A 与 [NumericModel.md](NumericModel.md) |
| q_v | SpeedQuantum | — | 速率量子 1/65536 m/s | 同上 |
| dt | DeltaTime | — | 物理步长 = 1 / `StepsPerSecond`（默认 1/60 s） | 不是提交 tick 的时长；两者混用会破坏「更新率不改变移动效果」 |
| skin width | SkinWidth / contactOffset | Offset | 皮肤距离：查询半径 = 物理半径 + skin，扫掠半径 = 物理半径 − skin | 三者关系目前只在 [ImplementationNotes.md](ImplementationNotes.md) 留痕 |
| hysteresis | Hysteresis | Hysteresis | 迟滞：参与集或支撑状态的变化需连续两帧确认（`HysteresisSteps ≥ 2`），取 1 即关闭 | 内核不为此引入持久状态，上一帧接触由调用方传入 |
| Q0.15 | Q0.15 | — | 15 位小数的定点格式：raw / 2^15 ∈ [−1, 1) | 方向与摩擦系数用它；1.0 不可表示，这是「Up 全零表示 +Z」的根因 |

## 3. 写法的三条硬规则

1. **首次出现写全称**：每个文档里缩写第一次出现时给出全称，例如「状态提交率（ticks per second，tps）」。
2. **同一概念只用一个写法**：本表登记后，其余文档不再另造同义词；量符号只在公式与解释里使用。
3. **中英文与数字之间加空格**：按《C++ 开发手册》2.8.3，中文与英文、数字之间必须有空格；
   版本号与代码标识符内部不加空格（`C++20`、`PlayerController`）。

   ```text
   正确：共有 5 个元素，使用 February 作为月份
   错误：共有5个元素
   ```

## 4. 禁用词与替代写法

按《C++ 开发手册》2.8.2，文档与注释中不使用计算机行业黑话。本仓库出现过的词与替代写法：

| 禁用 | 替代 | 说明 |
|---|---|---|
| 缺省 | 默认 | 早期译法，现已不常用 |
| 鲁棒 | 健壮、稳健 | robust 的音译，含义不直观 |
| 使能 | 启用、激活 | enable 的生硬直译 |
| 句柄 | Handle、资源标识符 | 保留英文原词或改用「资源标识符」 |
| 形参 / 实参 | 参数 | 除非必须区分，统一用「参数」 |
| 例程 | 函数、子程序 | 早期术语 |
| 原语 | 统一构造、基本操作 | 按上下文选择更具体的说法 |
| 阻塞 / 非阻塞 | 同步 / 异步 | 描述等待行为时用后者 |
| 套接字 | Socket、网络连接端点 | 保留英文原词更易理解 |
| 透明 | 无感知、自动处理 | 计算机领域的「透明」与日常含义相反 |

## 5. 命名与格式（与手册一致，便于查证）

| 类别 | 写法 | 示例 |
|---|---|---|
| 类型、函数、变量、成员、常量、命名空间、文件名 | 帕斯卡命名法（PascalCase） | `CanonicalState`、`MakeCanonicalState()`、`Quanta.h` |
| 类型前缀 | **不使用**（`I` / `E` / `T` / `A` / `U` 一律禁止） | `ContactKind` 而不是 `EContactKind` |
| 布尔变量 | 语义化命名，不加 `b` 前缀 | `HasContact`、`IsGrounded` |
| 函数参数 | `In` / `Out` / `InOut` 前缀 | `InState`、`OutResult` |
| 宏 | 全大写蛇形 + 项目前缀 | `CBL_ABI_VERSION_CURRENT` |
| 缩略词 | 视为一个单词 | `StartRpc()` 而不是 `StartRPC()` |
