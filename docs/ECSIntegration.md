# ECS 接入规范

内核**不实现 ECS**：实体、原型、查询与调度由各引擎自己独立实现。本仓库只交付
跨引擎稳定的契约与验证套件。

## 1. 仓库交付的三件东西

| 交付物 | 位置 | 作用 |
|---|---|---|
| 组件契约 | `cbl/ecs/ComponentSchema.h` | 编号 → 名字、字节大小、对齐、可平凡复制、标准布局、单位 |
| 系统契约 | `cbl/ecs/SystemTable.h` | 阶段、`OrderKey`、读写位掩码、确定性标记 |
| 一致性套件 | `test/ecs/ConformanceKitTest.cpp` + `test/support/TestWorlds.h` | 同一批输入在不同存储形状下必须逐位一致 |

内核系统本身是与存储无关的纯函数：`Impulse::Step(const StepInput&) -> StepResult`。
宿主把自己的数据取出来、调用它、再写回去即可；内核不要求任何容器、句柄或原型形状。

## 2. 接入步骤

1. 把 `CanonicalState`（48 字节）与 `InputSnapshot`（8 字节）声明为宿主的组件类型，保持字节布局一致。
2. 按 `SystemTable` 的 `(Stage, OrderKey)` 注册系统，并让调度器按该顺序建立依赖边。
3. 用 `Reads` / `Writes` 掩码决定只读视图与可写视图：其余系统只能拿到只读状态。
4. 用 `Ecs::ValidateComponentSchemas()` 与 `Ecs::ValidateSystemTableEntries()` 在启动期自检。
5. 用一致性套件回归：把同一批输入喂进宿主 ECS，比较状态哈希。

## 3. 各引擎映射

| 引擎 | 其独立 ECS | 映射方式 |
|---|---|---|
| Unity DOTS | `IComponentData` / `ISystem` / job 依赖 | 组件用 `[StructLayout(LayoutKind.Sequential)]` 对齐 48/8 字节；`OrderKey` 映射到 `UpdateAfter` / `UpdateBefore`；读写掩码映射到 job 依赖与 `[ReadOnly]` |
| Unreal Mass | `FMassFragment` / `FMassProcessor` | fragment 布局对齐；processor 顺序按 `SystemTable`；只读用 `FMassFragmentView` 的 `const` 访问 |
| Godot | 自研节点 / 组件 | 直接按 `(Stage, OrderKey)` 调用纯函数；状态存 `PackedByteArray` 或自定义资源 |
| 通用（EnTT / flecs 等） | `view<Ts...>()` / 查询 | `Reads` 用 `const` 视图，`Writes` 用可变视图；顺序靠显式排序而不是注册顺序 |

**GPL 注意**：Quake 3 / Source 的碰撞滑动实现是 GPL 或私有许可，**只能参考算法、不能抄代码**。
需要直接依赖时优先 Jolt Physics（MIT）。

## 4. 组件编号规则

- `EComponentId` **只允许在 `Count` 之前追加**，不得改写或重排：编号是回放文件与宿主映射表的版本依据。
- 新增组件必须同时补 `ComponentSchemas` 条目，并在宿主侧验证布局。
- 删除组件编号需要提升回放格式版本号；回放格式当前尚无 version 字段/文件头，需先引入格式版本（未实现）。

## 5. 调度规则

1. 执行顺序 = 按 `(Stage, OrderKey)` 升序；注册顺序不影响结果（测试 `SystemTable.ScheduleIsIndependentOfRegistrationOrder`）。
2. 同一阶段内出现写/写重叠时，宿主必须按 `OrderKey` 串行执行；只有读写集合不冲突的系统才可以并行。
3. 任何新增系统必须 `bDeterministic = true`（内核不接受非确定性系统）。
4. 每个系统都必须读或写至少一个组件，避免无依赖的隐式顺序假设。
