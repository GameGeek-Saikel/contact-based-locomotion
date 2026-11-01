# ECS 契约

宿主引擎实现实体、原型、查询与调度；本仓库交付跨引擎契约与一致性套件。

## 交付物

| 交付物 | 位置 | 作用 |
|---|---|---|
| 组件契约 | `Cbl/Ecs/ComponentContract.h` | 编号、名字、大小、对齐、POD、单位 |
| 系统契约 | `Cbl/Ecs/SystemContract.h` | 阶段、`OrderKey`、读写位掩码、确定性标记 |
| 一致性套件 | `Test/Ecs/ConformanceKitTest.cpp` | AoS、紧凑字节、分块三种存储形状逐位一致 |

## 规则

1. `ComponentId` 按追加顺序分配；编号变更伴随回放格式版本号提升。
2. 执行顺序按 `(Stage, OrderKey)` 升序；注册顺序独立。
3. 同阶段写/写重叠的系统按 `OrderKey` 串行；读写集合独立的系统可并行。
4. 每个系统读写至少一个组件。
5. 系统标记 `Deterministic = true`；`ValidateSystemTable` 校验。
6. 接线时调用 `Ecs::ValidateComponentSchemas()` 与 `Ecs::ValidateSystemTableEntries()`。

## 接入

1. 将 `Physics::CanonicalState`（48 字节）与 `Locomotion::InputSnapshot`（8 字节）声明为宿主组件，保持字节布局。
2. 按 `SystemTable` 的 `(Stage, OrderKey)` 注册系统。
3. 按 `Reads` / `Writes` 掩码分配只读与可写视图。
4. 用一致性套件比较状态哈希。

引擎映射与坐标换算见 [HostIntegration.md](HostIntegration.md) §4。
