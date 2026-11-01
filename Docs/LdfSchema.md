# LDF

Locomotion Description Format：移动模式、转向、冲量档与介质的数据包。

## 三层

| 阶段 | 承载物 | 格式 | 归属 |
|---|---|---|---|
| 编辑 | LDF 源文件 | JSON | 宿主工具 |
| 烘焙 | 运行时表 | 二进制块 | `WriteLdfDocument` |
| 运行 | 只读表 | 宿主内存布局 | 宿主 |

## 数据模型

| 字段 | 类型 | 单位 | 内容 |
|---|---|---|---|
| `SchemaVersion` | uint16 | — | 等于 `LdfSchemaVersion` |
| `PatternCount` / `TurnCount` / `ProfileCount` / `MediumCount` | uint32 | — | 条目数 |
| `MassKilograms` | double | kg | 牵引校验 |
| `ThrustSumNewtons` | double | N | 全部发力点 `ΣF_max`；0 表示由模式求和 |
| `Patterns[]` | `LocomotionPattern` | §9.10 | 运动模式 |
| `Turns[]` | `TurnConstraint` | §15.3 | 转向曲线 `a(v) = A0 + A1*v + A2*v^2` |
| `Profiles[]` | `ImpulseProfile` | §8.1 | 冲量档 |
| `Media[]` | `MediumResponse` | §6.1 | 介质 |

容量：`MaxLdfPatterns = 8`、`MaxLdfTurns = 8`、`MaxLdfProfiles = 16`、`MaxLdfMedia = 8`。

## 校验

| 检查 | 标志 |
|---|---|
| 版本 | `VersionMismatch` |
| 计数 ≤ 容量 | `*CountOutOfRange` |
| 模式牵引校验 | `PatternInvalid` |
| 介质参数有限、非负 | `MediumInvalid` |
| 冲量档参数有限、非负 | `ProfileInvalid` |

首个错误返回 `Flags` + `Index`。

## 二进制块

头部 32 字节，小端：

| 偏移 | 长度 | 内容 |
|---|---|---|
| 0 | 8 | 魔数 `CBLDF1` |
| 8 | 2 | `schemaVersion` |
| 10 | 2 | 保留 |
| 12 | 4 | 载荷字节数 |
| 16 | 8 | 载荷 XXH64（seed 0） |
| 24 | 8 | 保留 |
| 32 | — | `LdfDocument` 按值字节 |

写入前执行加载期校验；读取校验魔数、版本、长度、XXH64，并再次执行加载期校验。

## 版本

1. `LdfSchemaVersion` 为唯一版本号；头部与文档内各存一份，两者一致。
2. 读端按版本号接受对应布局。
3. 破坏性变更提升版本号；宿主工具迁移并重新烘焙。
4. 同版本内新增可选字段，旧值语义一致；保留字段承载扩展。
5. 版本差异时宿主使用上一份烘焙块或内置默认表。

## 版本记录

| 版本 | 变更 | 迁移 | 影响 |
|---|---|---|---|
| 1 | 模式 / 转向 / 冲量档 / 介质 | — | — |
