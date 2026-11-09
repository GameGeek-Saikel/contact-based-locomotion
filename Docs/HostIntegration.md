# 宿主接入

宿主引擎接入 Cbl 的交付物与步骤。

## 交付物

| 交付物 | 位置 | 作用 |
|---|---|---|
| CollisionSnapshot | `Cbl/Core/Contacts/Snapshot.h` | 宿主查询结果，内核只读 |
| ProbeRequestBatch | `Cbl/Core/Contacts/ProbeRequest.h` | 按探针批量查询 |
| SweepHit | `Cbl/Core/Contacts/Slide.h` | 扫掠命中：时间、点、法线、材质 |
| HostConvention | `Cbl/Core/Contacts/HostConvention.h` | 引擎坐标/单位映射 |

## 接入步骤

1. 用引擎物理世界执行 `ProbeRequestBatch`，写入 `CollisionSnapshot`。
2. 将快照、`AuthorityGrant`、`MotionIntent` 送入 `Physics::Step` 或 `Contacts::StepWithContacts`。
3. 将 `SlideCommand` 交给宿主扫掠，返回 `SweepHit`；重复直到位移完成。
4. 应用 `TeleportEvent` 与最终 `CanonicalState`。
5. 用同一份快照更新动画接触/支撑数据。

## 接触面速度（支撑脚）

支撑相的子碰撞体不是静止刚体：脚相对身体向后走。宿主可为每个探针给出
`DemoProbePosition::SurfaceVelocity`（内核系，1/2^16 m/s），`StepDemoHostCharacter` 把它
叠加到该探针本步接触的 `ContactCold::SurfaceVelocity` 上。摩擦因此作用在脚与地面的真实
滑移上，而不是把身体当成在地面上滑动；移动平台走同一个字段。没有这一项时，刚性体摩擦
会按 μ·N 持续削掉行走速度。

## 快照规则

- 快照存储：扁平热/冷池 + 每 actor 索引；两级容量截断。
- 写入顺序：按 actor ID 与 probe index 升序。
- 内容哈希：`ContentHash` 覆盖快照内容；写入顺序变化保持同一哈希。
- 容量：默认 `CollisionSnapshotT<64, 512>`，字节数由 `cbl_snapshot_bytes` 给出。
- 版本：`SchemaVersion` 校验布局。

## 引擎约定

| 引擎 | 上轴 | 前轴 | 单位 |
|---|---|---|---|
| Unity | +Y | +Z | m |
| Godot | +Y | -Z | m |
| Unreal | +Z | +X | cm |

对应构造函数：`MakeUnityConvention()`、`MakeGodotConvention()`、`MakeUnrealConvention()`。

## 参考适配器

| 目标 | 作用 |
|---|---|
| `Cbl/Host/Geometry` | 参考几何查询：地面区域、AABB、三角面、球/盒扫掠 |
| `Cbl/Host/Backend` | 与引擎解耦的宿主后端：探针 -> 快照 -> 支撑 -> 求解 -> 容纳扫掠 |

## 实现规则

- 探针查询与形状扫掠使用同一物理世界。
- 快照在物理 tick 边界提交；动画读取同一 tick 的快照。
- 移动平台表面速度写入接触点。
- 凹凸地面使用法线聚合与迟滞。
- 物理子步与内核恒定物理率解耦；内核按固定 dt 积分。
- 同机逐位一致由固定输入、固定顺序与固定浮点模式保证。
- 跨机逐位一致使用定点内核路径。

## 验证

端到端约束与覆盖清单见 `Test/Host/` 与 [Testing.md](Testing.md)。内核条款见 [CBL架构实现规范.md](../CBL架构实现规范.md) §9、§16。
