# 宿主接入

> **适用范围**：把内核接进宿主引擎时，宿主必须提供什么、按什么顺序接线、在哪里容易踩坑。
> **权威性**：说明性——契约条款在 [CBL架构实现规范.md](../CBL架构实现规范.md) §9、§15.2；本文给可照抄的步骤与参考实现。
> **状态**：参考几何适配器与宿主一致性套件已落地（M0 / B6b）；真实引擎接入属 M1，见 [Roadmap.md](Roadmap.md)。
> **最后核对**：2026-09-29，对照 `Demo/Host/Geometry/`、`Cbl/Core/Contacts/` 与 `Test/Host/`。
> **相关文档**：C ABI 绑定 [CAbi.md](CAbi.md)、ECS 接线 [EcsContract.md](EcsContract.md)、性能预算 [PerformanceBudget.md](PerformanceBudget.md)。
> **维护约定**：接入步骤与坑写在这里；跨平台/绑定的接口契约写在 CAbi.md；两处都不复制规范条款原文。

## 本章导航

- §1 三件交付物：快照、查询请求、坐标约定（含存储组织与内容哈希）。
- §2 接入步骤：从选约定到回归的八步。
- §3 参考几何适配器：可运行的宿主侧参考实现（设计约束、API、示例、探测与扫掠写法、一条关键结论）。
- §4 三引擎映射表：Unity / Godot / Unreal 的轴置换、单位、查询 API 与伪向量。
- §5 常见坑与失败模式。
- §6 性能注记：热 / 冷路径、对齐、线程无关性与门槛纪律。
- §7 验证边界：N1–N21 哪些端到端验、哪些留在单元层。
- C ABI（C# / GDScript / Rust 绑定）单独成篇：[CAbi.md](CAbi.md)。

内核**不做几何查询**（零几何依赖）。宿主在自己的物理世界里执行 broadphase / narrowphase，
把结果整理成定容的 `CollisionSnapshot`；内核只读该快照（规范 §5.1 A5）。

## 1. 三件交付物

| 交付物 | 位置 | 作用 |
|---|---|---|
| 接触契约 | `Cbl/Core/Contacts/Types.h`、`Cbl/Core/Contacts/Snapshot.h` | 热 / 冷分区的定标整数布局、**扁平接触池 + 每 actor 索引**、两级确定性溢出与校验 |
| 查询请求 | `Cbl/Core/Contacts/ProbeRequest.h` | 宿主 broadphase 的输入：SoA（数组的结构体）探针批次（形状、半径、本步与上一步位置、Overlap / Sweep） |
| 坐标约定与支撑策略 | `Cbl/Core/Contacts/HostConvention.h`、`Cbl/Core/Contacts/Support.h` | 带符号轴置换 + 有理尺度、伪向量方向语义、支撑判定默认值 |

同一模块内的头文件可能拆分或合并，**模块目录才是稳定契约**；引用时优先写 `Cbl/Core/Contacts/`。

### 1.1 快照的存储组织

若「每 actor 预留 32 条接触」，快照会固定占 64 × 2312 B = **148 KB**，而多数 actor 每帧只有
1–4 条接触，浪费 10–30× 带宽。因此采用**两个连续池 + 一张每 actor 索引**：

```text
ActorContactIndex ActorIndex[MaxActors];   // 16 B/actor：FirstContact + ContactCount + Flags
ContactHot        HotPool[MaxContacts];    // 聚合阶段只走这里
ContactCold       ColdPool[MaxContacts];   // 与热区同索引配对
```

- 同一 actor 的接触在两个池里都是一段**连续区间**，不同 actor 的区间互不重叠；
  两个远 actor 交替写入也各自保持连续（写入器负责维护）。
- 快照是编译期模板：`CollisionSnapshotT<MaxActors, MaxContacts>`，默认别名
  `CollisionSnapshot = CollisionSnapshotT<64, 512>`（**37,928 B**，比旧值小 3.9×）。
- 宿主用 `GetSnapshotBytesFor(capacity)` 精确算内存；双缓冲时 ×2。

| 规模 | 池大小 | 字节数 |
|---|---|---|
| 64 actor × 8 条 | 512 | 37,928 B（默认） |
| 256 actor × 8 条 | 2,048 | 151,592 B |
| 1024 actor × 8 条 | 8,192 | 606,248 B |
| 256 actor（默认池） | 512 | 41,000 B |
| 1024 actor（默认池） | 512 | 53,288 B |

若必须把默认压进 32 KB：72 B/条 ⇒ 512 条光池就 36,864 B，32 KB 内最多约 432 条
（`CollisionSnapshotT<64, 432>` = 32,168 B）。默认取 512 是为了同时覆盖
「64 actor 各 8 条」与「16 actor 各 32 条」两个目标场景。

### 1.2 内容哈希与写入顺序

池段**恒按 actorId 升序排列**：新 actor 的段插到它的 id 序位置、后续段整体后移。因此给定同一逻辑内容，
**整快照的每一个字节都与写入顺序无关**——像 Unity DOTS 与 Unreal Mass 那样分块 / 多线程 / 乱序写入，
也能得到逐位相同的快照。代价是「后插入的 actor id 更小」时需要移动后续段；
**按 actorId 升序提交是零移动的常见快路径**（纯性能建议，不是正确性要求）。

`ComputeContentHash(snapshot, seed = 0)` 另外提供**与内存布局解耦**的内容摘要，口径是：

1. 前缀折叠 `SchemaVersion` / `ActorCount` / `ContactCount` / `Tick`（不含 `ContentHash` 自身）；
2. 按 **actorId 升序**遍历有效 actor，逐 actor 折叠 `(actorId, count)`；
3. 每个 actor 的接触**按 `ContactKey` 升序**折叠规范小端字节（热区 24 B + 冷区 48 B，
   不含 `Reserved` 对齐填充）；
4. **禁止**直接对整块池字节做哈希——那是布局哈希，跨容量或跨结构体会变。

结论：`ContentHash` 与内核求解结果都不随写入顺序变；由于池段本身也已按 actorId 规范化，
**整快照字节同样顺序无关**，M1 的接触日志可以直接做字节级比对。

## 2. 接入步骤

C++ 宿主只需包含 `<Cbl/Cbl.h>`：它是内核公开 API 的总入口头，一行包含全部公开模块头。
规范 §16.2 把「模块目录」定为稳定契约、把「具体头文件名」排除在契约之外，因此不要逐个包含模块头，
也不要包含 `Detail/` 下的内部头。C ABI 消费者（C# / GDScript / Rust 绑定）改为包含
`<Cbl/Abi/CblAbi.h>`，见 [CAbi.md](CAbi.md)。

1. **选约定**：按引擎选 `MakeUnityConvention()` / `MakeGodotConvention()` / `MakeUnrealConvention()`，
   或在启动期用 `ValidateConvention()` 自检自定义的 `AxisMap`（合法置换、`|det| = 1`、up 轴落到内核 Z、尺度为正）。
2. **选容量**：默认 `CollisionSnapshot` 即可；更大世界用 `CollisionSnapshotT<A, C>`，
   内存用 `GetSnapshotBytesFor(A, C)` 精确计算。
3. **凑批次**：把本 tick 需要查询的探针（`DefaultMaxActors × MaxProbesPerActor` 以内）写成
   `ProbeRequestBatch`：位置与半径是 1/2^24 定标整数，送入前经 `TransformPositionToKernel`
   （向量用 `TransformVectorToKernel`，角量用 `TransformPseudoVectorToKernel`）。
4. **跑查询**：宿主在自己的物理世界执行 `Overlap`（只在本步末端）或 `Sweep`
   （从 `PreviousPosition` 到 `Position`，回填 `Tau`）。所有位置都应带 `contactOffset` 对应的皮肤距离，
   查询结果不要穿过连续的碰撞检测。
5. **回填快照**：每条接触用 `PushActorContact(snapshot, actor, hot, cold)` 写入——它负责段增长、
   段内全序与两级溢出，返回 `ContactPushResult`：`Added` / `Replaced`（actor 内满，替换段尾最浅）/
   `Rejected`（actor 内满且新接触更浅）/ `PoolFull`（全局池满，确定性拒绝）/ `InvalidActor`。
   **并发查询的宿主建议「分块查询 → 各自暂存 → 按 actorId 升序提交」**：池段恒按 actorId 规范化，
   升序提交可避免后续段后移——这只是性能建议，不是正确性要求。
6. **复用缓冲区**：一帧结束后用 `ResetSnapshot(snapshot)` 只清「头 + 已用索引 / 池区间」，
   成本 O(已用 actor + 已用接触)，而不是 O(整个快照)。
7. **交给内核**：求解层读取时先用 `ValidateSnapshot()` 校验版本、计数与段区间；用
   `GetActorContacts(snapshot, actor)` 取 `{Hot, Cold, Count}` 连续段视图，越界返回 `nullptr` / 空段，
   不抛异常。聚合阶段只遍历热区。
8. **回归**：空快照必须对既有 `Physics::Step` 零扰动
   （`ContactContract.EmptySnapshotDoesNotPerturbImpulseStep`）。

## 3. 参考几何适配器

内核是零几何的：它只吃 `CollisionSnapshot`（宿主探针的产物）与 `SweepHit`（宿主扫掠的结果）。
`Demo/Host/Geometry/` 是一份可运行的参考实现（CMake 目标 `CBL::HostGeometry`，命名空间 `Cbl::Host::Geometry`），
把前两节的「宿主必须提供什么」从接口承诺变成可照抄的代码。它不含 GPU、SDL、glm 或任何第三方，
单独成静态库，在 `-DCBL_BUILD_DEMO=OFF` 下也能被 `Test/Host`、`Test/Acceptance` 与 `bench` 使用。

### 3.1 设计约束

| 约束 | 口径 |
|---|---|
| 存储 | 全部 POD（Plain Old Data，纯数据）定标整数（1/2^24 m、Q0.15、1/2^20 τ、1/2^16 m/s），定容数组，零分配、无异常 |
| 查询数学 | 中间量用 `double`，运算顺序固定；无超越函数（只用 `sqrt` / `fabs` 这类代数运算） |
| 坐标系 | 世界内部恒为内核系（右手、Z 上）；宿主系只在入口处经 `HostConvention` 换算 |
| 无隐式填充 | `ReferenceWorld` / `RefContactBuffer` 的对齐空洞由显式 `Reserved` 吸收，可整块 `memcmp` |
| 形状 | AABB（轴对齐包围盒）、球、胶囊、三角汤（mesh） |
| 容量 | 32 AABB / 16 球 / 16 胶囊 / 4 三角汤 / 64 三角形 / 16 材质；超容量返回 `false` 或确定性拒绝 |

### 3.2 API 一览

| 类别 | 入口 | 说明 |
|---|---|---|
| 建世界 | `AddBox` / `AddSphere` / `AddCapsule` / `AddMesh` + `AddMeshTriangle` | 内核系定标整数；`AddMesh` 返回实例下标，其后按序追加三角形 |
| 材质 | `SetMaterialFriction` | Q0.15 摩擦表，索引 = `ContactCold::Material` |
| 探测批 → 快照 | `FillSnapshotFromProbeBatch` | 末端重叠 + 扫掠补写；经 `PushActorContact` 两级溢出；置 `HasStableIds` |
| 扫掠 → SweepHit | `SweepSphere` / `SweepCapsule` | 解析球扫掠（AABB / 球 / 三角面命中）+ 三角掠边细分回退 |
| 支撑上下文 | `MakeSupportContext` | 内核 +Z（**Up 全 0 表示内核约定的精确 +Z**，Q0.15 无法表示 1.0）、角色速度、材质摩擦表指针 |
| 移动平台 | `GetPrimitiveSurfaceVelocity` | 返回 m/s，便于断言「被带走」 |
| 宿主约定入口 | `AddHostBox` / `AddHostSphere` / `AddHostCapsule` / `AddHostMesh` + `AddHostMeshTriangle` | 接受 1/2^24 宿主单位的位置与 1/2^24 宿主单位/秒的表面速度 |
| 端到端示例 | `MakeReferenceCharacterConfig` / `StepReferenceCharacter` | 探针 → 快照 → 支撑 → `StepWithContacts` → 容纳扫掠；输出位置 / 速度 / `Grounded` |

单位提醒：内核系 `Add*` 的 `InSurfaceVelocity` 直接是 `ContactCold::SurfaceVelocity` 的量子
1/2^16 m/s（别名 `KernelSurfaceVelocity`）；`AddHost*` 的表面速度是 1/2^24 宿主单位/秒
（别名 `HostSurfaceVelocity`），由 `KernelSurfaceVelocityFromHost` 一次换算到内核量子，
不要手写乘除。

### 3.3 最短端到端示例

```cpp
Cbl::Host::Geometry::ReferenceWorld world{};
AddBox(world, {0, 0, -RawMeters(1)}, {RawMeters(10), RawMeters(10), 0}, /*id*/ 1, /*mat*/ 0,
       static_cast<std::uint16_t>(SurfaceFlag::SupportCapable));

Cbl::Host::Geometry::ReferenceCharacter character{};
Physics::CanonicalStateSpec spec{};
spec.PositionZ = 0.3;
spec.MassKilograms = 80.0;
character.State = Physics::MakeCanonicalState(spec);

const ReferenceCharacterConfig config = MakeReferenceCharacterConfig(80.0, RawLength(3, 10));
const Physics::MediumResponse medium = MakeStandardGravity();
for (int step = 0; step < 600; ++step)
{
    const Physics::StepResult result =
        StepReferenceCharacter(character, world, config, Physics::ImpulseVector{}, medium, 1.0e9);
    // result.State / result.EffectiveVelocity / character.Frame.Grounded 即宿主需要的输出。
}
```

### 3.4 如何在自己的引擎里写「探测 → 快照」

```text
for each actor:
    for each probe (<= MaxProbesPerActor):
        request.ActorId / ProbeIndex / Role / ShapeKinds / Radius / Position / QueryKinds = ...
    FillSnapshotFromProbeBatch(world, batch, snapshot)          // 你的 broadphase + narrowphase 在这里
    // 或者：自己的查询 -> 自己调 PushActorContact(snapshot, actor, hot, cold)
```

顺序即契约：

1. 位置是 1/2^24 m 的定标整数，送入前必须过 `TransformPositionToKernel`；
2. 查询半径含 `contactOffset`（皮肤）：**查询半径 = 物理半径 + skin、扫掠半径 = 物理半径 − skin**
   （`Slide` 在首次触达处**再加**一次 `SkinWidth`，两者相抵后物理球恰好停在表面，
   而查询球在下一帧仍与表面重叠，接触才不会每帧丢失）。三者的关系见
   [ImplementationNotes.md](ImplementationNotes.md)；
3. 接触键：有稳定几何编号时用 `ContactKey{ProbeIndex, PrimitiveId}`；没有时用
   `MakeFallbackPrimitiveId` 对量化位置折叠。参考适配器两条路径（末端重叠与扫掠补写）
   都填被命中基本操作的稳定编号，并同时置 `HasStableIds`，因此逐脚接触标志的去抖
   能按稳定键跨帧生效；
4. 法线指向角色（自由侧）、Q0.15；穿透 1/2^24 m；τ 用 `QuantizeTau`；
5. 写入只经 `PushActorContact`：段增长、段内全序与两级溢出都在里面。

### 3.5 如何在自己的引擎里写「扫掠 → SweepHit」

```text
SweepHit Sweep(from, to, shape):
    1) 解析：把静态几何按形状半径 Minkowski 膨胀，做射线/平板或球-球二次求交，得到 tau 与法线
    2) 面命中失败（掠边/掠角）：确定性细分回退（规范允许）
    3) 回填 HasHit / Normal(Q0.15) / Tau(1/2^20) / Penetration(1/2^24) / HitPoint
```

参考适配器的误差口径（照抄时按自己的几何替换）：

| 情形 | 算法 | 防隧穿 | 最坏误差 |
|---|---|---|---|
| 球 vs AABB | 膨胀平板 + 角点精化 | 完全（薄墙 0.02 m + 8 m/s 不穿） | 无（解析） |
| 球 vs 球 | 二次求交 | 完全 | 无（解析） |
| 球 vs 三角（面命中） | 平面 ±r 平板 + 面内判断 | 完全 | 无（解析） |
| 球 vs 三角（掠边 / 掠角） | `TriangleSubdivisionSteps = 32` 段确定性细分 + 二分 | 区间内不穿 | 细分步长 = 平板区间 / 32 |
| 胶囊 | 轴线采样 `CapsuleSampleCount = 9` 个球 | 采样间距级 | 相邻采样点间距 = 轴长 / 8 |

没有解析扫掠的宿主：至少要实现「上一位置 → 本位置」的保守推进。绝不能用「末端位置做一次重叠」
代替扫掠——0.02 m 薄墙在一帧 8 m/s（0.133 m）下会被直接跳过。

### 3.7 Demo 无引擎宿主后端（M1 的可照抄接线）

`Demo/Host/Backend/`（命名空间 `Cbl::Host::Backend`，CMake 目标 `CBL::HostBackend`）是 M1 落地的
**无引擎宿主后端**：它把前两节的动作接成一条可跑的闭环，但不依赖窗口、GPU 或引擎，因此也能在
`CBL_BUILD_DEMO=OFF` 的构建里被测试与基准复用。只依赖 `CBL::Kernel` 与 `CBL::HostGeometry`。

| 入口 | 作用 |
|---|---|
| `BuildDemoHostWorld(regions, count, &dropped)` | Demo 的 Y-up 场景 → 内核 Z-up 参考世界；地面按"顶面 + 1 m 厚"的盒体给出 |
| `MakeDemoHostCharacterConfig(mass)` | 探针布局、支撑策略、求解配置、走 / 跑 / 跳三档与默认运动模式 |
| `StepDemoHostCharacter(character, config, input)` | 一个恒定物理步：多探针 → 快照 → 支撑 → 接触求解 → 积分 → 容纳扫掠 |
| `ResolveIntentFromAxes(input)` | 归一化移动轴 + 相机水平基底 → `MotionIntent`（不依赖 SDL / glm） |
| `MakeThrustGrant(power, vMax)` | 一条 `GateKind::Always` 的授权；**给出授权，求解层才会放行主动通道** |

照抄时最容易踩的三处（都是实现期踩出来的）：

1. **`ProbeRole::Containment` 的探针从不写接触**。躯干球若标成 `Containment`，角色会静默穿过地面；
   产生支撑的探针必须是 `ContactProbe`。
2. **求解层读的是 `ContactSolveInput::Config.PowerBudgetWatts`**，不是授权结构里的裸值。两处不同步时，
   "本步 0 W"会被配置里的默认预算绕过，主动通道照常发力。
3. **牵引记账会把主动加速算成摩擦消耗**（规范 §9.4 的消耗源第 1 项）。没有声明
   `Budget.RequestedAcceleration` 时，摩擦预算会正当地把主动冲量整条抵掉——那是正确行为，不是缺陷。

场景坐标映射：Demo 是 Y 上（glTF / SDL 惯例），内核是 Z 上，映射为
`内核(X, Y, Z) = Demo(X, Z, Y)`；换算用 `HostGeometry::RawMeters / RawLength` 一次量化到 1/2^24 m。

### 3.6 关键结论：N_k 是「力预算」

端到端跑通参考角色时确认了一条规范未写清、但行为已冻结的语义：`N_k` 是力预算，而不是按法向
速度自适应的约束力。后果见 [ImplementationNotes.md](ImplementationNotes.md) §2。

对接宿主只有一条结论：接触冲量只管速度，位置层无穿透由 §4 步骤 5.7 的容纳扫掠保证。
两件事都要做——只做前者，角色会匀速下坠并从地面下方穿出。

## 4. 三引擎映射表

内核坐标系恒为右手系、Z 向上（重力沿 −Z）。`kernel_i = sign(AxisMap[i]) · host_{|AxisMap[i]|−1}`。

### 4.1 Unity（`MakeUnityConvention()`）

| 项 | 值 / 做法 |
|---|---|
| 约定 | `AxisMap {1, 3, 2}`、`Up = Y`、`Left`、尺度 1/1；`det = −1`（镜像） |
| 位置 | `(x, y, z)_kernel = (hx, hz, hy)` |
| 单位 | 1 Unity 单位 = 1 m，直接送 1/2^24 定标整数 |
| 探测 | `Physics.Raycast` / `Physics.SphereCast` / `Collider.Cast`（触发器用 `QueryTriggerInteraction.Ignore`） |
| 时序 | `FixedUpdate` 默认 50 Hz；内核恒定物理率应设 60 Hz，或按闭式调度跑多个物理步 |
| 伪向量 | 角速度 / 角冲量 / 力矩必须走 `TransformPseudoVectorToKernel`（镜像下额外乘 `det`） |
| 移动平台 | 平台的 `GetPointVelocity` 写进 `ContactCold::SurfaceVelocity*` |
| ECS | `IComponentData` 用 `[StructLayout(LayoutKind.Sequential)]` 对齐 48 / 8 字节；`OrderKey` 映射到 `UpdateAfter` / `UpdateBefore` |

### 4.2 Godot（`MakeGodotConvention()`）

| 项 | 值 / 做法 |
|---|---|
| 约定 | `AxisMap {1, −3, 2}`、`Up = Y`、`Right`、尺度 1/1；`det = +1`（保手性） |
| 位置 | `(x, y, z)_kernel = (hx, −hz, hy)` |
| 单位 | 1 Godot 单位 = 1 m |
| 探测 | `PhysicsDirectSpaceState3D` 的 `intersect_shape`（重叠）/ `cast_motion`（扫掠，安全 / 不安全比例正好对应 τ） |
| 时序 | physics tick 默认 60 Hz，与内核默认物理率一致 |
| 伪向量 | `det = +1`，伪向量与普通向量同式（不要多乘符号） |
| 移动平台 | `AnimatableBody3D` / `CharacterBody3D` 的 `get_platform_velocity` 写进表面速度 |
| ECS | 自研节点 / 组件直接按 `(Stage, OrderKey)` 调用纯函数；状态存 `PackedByteArray` 或自定义资源 |

### 4.3 Unreal（`MakeUnrealConvention()`）

| 项 | 值 / 做法 |
|---|---|
| 约定 | `AxisMap {1, −2, 3}`、`Up = Z`、`Left`、尺度 1/100（1 uu = 1 cm）；`det = −1` |
| 位置 | `(x, y, z)_kernel = (hx, −hy, hz)`，单位换算 1/100 |
| 单位 | 宿主位置以 1/2^24 uu 送入；25 uu 的整数倍（0.25 m）可精确往返 |
| 探测 | `SweepSingleByChannel`（扫掠）/ `OverlapMulti`（重叠） |
| 时序 | substep ≈ 1/60 s；`UCharacterMovementComponent` 的子步要与内核恒定物理率对齐（不要用渲染帧 dt） |
| 伪向量 | `det = −1`，角量必须走伪向量换算 |
| 移动平台 | `UPrimitiveComponent::GetPhysicsLinearVelocityAtPoint` 写进表面速度 |
| ECS | `FMassFragment` / `FMassProcessor`：fragment 布局对齐；processor 顺序按 `SystemTable`；只读用 `const` 视图 |

### 4.4 三引擎公共注意

- 手性只用 `AxisMap` 表达：左手宿主必须给 `det = −1`、右手必须给 `det = +1`；
  `ValidateConvention()` 在启动期交叉校验 up 轴落点与行列式符号。
- 伪向量漏乘 `det` 的症状是「接入即出碰撞问题」：Unity / Unreal 的转向与 Godot 相反。
- 同一逻辑场景在三种约定下必须得到逐位相同的内核系世界——`Test/Host/ConventionConsistencyTest`
  就是这条回归锁（整块 `memcmp` + 状态哈希逐位一致）。
- 角速度是无量纲量：宿主长度刻度不是 1:1 时，为它单独用尺度 1/1 的约定。

## 5. 常见坑与失败模式

### 5.1 不做扫掠的宿主 ⇒ 确定性细分回退

只做「末端重叠」的宿主在高速度下必然隧穿：0.02 m 薄墙 + 8 m/s @60 Hz = 0.133 m/帧，是墙厚的 6.7 倍。
最小可行替代是确定性细分回退：把本步位移切成 K 段，逐段重叠并在首次命中处二分，K 与最坏误差 = 位移 / K。
参考适配器的三角掠边路径就是这样（K = 32），AABB / 球 / 三角面命中是解析的。

### 5.2 引擎子步与内核恒定物理率的关系

`SlideConfig::Delta` 必须是恒定物理步长（`StepsPerSecond` 的倒数），不是提交率 tick 的时长。
Unity `FixedUpdate` 50 Hz、Godot 60 Hz、Unreal substep ~1/60 s 都只是宿主查询的节奏；
总时长固定的前提下，内核应按闭式调度跑固定数量的物理步，否则「更新率 / 提交率不改变移动效果」会被破坏。

### 5.3 移动平台的表面速度

运动学平台必须给 `ContactCold::SurfaceVelocityX/Y/Z`（1/2^16 m/s）并置 `SurfaceFlag::Dynamic`；
否则摩擦会把角色按「静止地面」处理，表现为站在平台上原地打滑。参考适配器把表面速度存在图元上，
`FillSnapshotFromProbeBatch` 时回填，`MakeSupportContext` 负责角色速度。

### 5.4 凹凸地面与碎石的法线抖动

高频法线会被聚合法线放大成「净加速」与「抖动」。两条防线：聚合是严格正权重的凸组合
（`raw_k = clamp(pen, 0, SkinWidth) + 1 > 0`，聚合法线不越锥），以及两帧去抖（`HysteresisSteps`）。
参考适配器的生成器把脊 / 石子 / ±ε 噪声推进到端到端，断言水平速率与单步位移有界
（`HostAdversarial.RidgedSlopeDoesNotAccelerateOrJitter` 等）。

### 5.5 「同机一致」与「跨机一致」的边界

- 同机一致（本仓库的回归锁）：约定换算是整数的，三种宿主表达会先变成逐位相同的内核系输入，
  再进入同一段内核演算 ⇒ 结果逐位相同。适配器的查询数学用 `double`，但运算顺序固定，同一台机器可复现。
- 跨机一致：内核定点路径由构造保证逐位一致；浮点路径与宿主查询不保证跨编译器 / 跨 CPU 逐位一致。
  判据是：相同的量化接触输入 ⇒ 相同的内核输出。承诺的详细口径见 [NumericModel.md](NumericModel.md)。

## 6. 性能注记

### 6.1 热 / 冷路径

聚合阶段只遍历 `HotPool`（24 B/条），冷区（48 B/条）只在需要接触点 / 材质 / 表面速度时按同一索引取。
默认快照 64 actor / 512 接触 = 37,928 B，实际工作集只与真实接触数成正比。

### 6.2 64 字节对齐分区

`CollisionSnapshotT` 的头 40 B + 索引 16×A + 热池 24×C + 冷池 48×C 首尾相接且无填充；
热池 24 B 步长让一条缓存行装 2.67 条接触。按 actor 分块查询时，把每个 actor 的段对齐到 64 B 边界
可减少伪共享。

### 6.3 默认路径无跨 actor 归约 ⇒ 线程数无关

`SolveContacts` / `StepWithContacts` 只读写调用方给的那一个 actor 的段；快照是只读的普通内存。
因此「位移求解按角色独立并行」满足固定迭代顺序、无共享状态、快照只读三条，线程数不改变结果。
接触负载基准（`CBLKernelBench --contact-only`）在 1 / 2 / 4 / 8 线程下逐角色状态哈希逐位一致。

### 6.4 预算与基准

- 预算：位移层增量与 P0–P3 分级的唯一出处是规范 §14.2，本文不复制数字。
- 基准：`Bench/ContactLoadBench.cpp`（64 角色 × 8 探针 × 4 次扫掠 / 角色 / tick，斜坡 + 阶梯 + 碎石）。
- ctest 里注册为 `CBLKernelBenchContact`（`--contact-only`，**默认恒返回 0**，可容忍失败的 smoke）。
- 门槛纪律与宿主侧预算的完整口径、测量方法见 [PerformanceBudget.md](PerformanceBudget.md) §6。

## 7. 验证边界：N1–N21 端到端 vs 单元层

`Test/Host/` 把能端到端验的不变量都验了；其余有意留在单元层，理由是不经过宿主几何查询的路径
端到端跑一遍只是重复已经逐位锁定的结论，反而掩盖真正的失败定位点。

**规范归属**：N1–N21 目前只存在于开发计划中，尚未在规范正文或附录给出定义；
补写请求已记入 [Roadmap.md](Roadmap.md)，本节的覆盖清单就是给它准备的对齐依据。

| 不变量 | 端到端（`Test/Host`） | 说明 |
|---|---|---|
| N1 无穿透 | 是：`HostInvariant.N1NoPenetrationWhileStandingOnFlatGround` | 600 步静置，探针球心不低于地面（含 contactOffset） |
| N6 无授权不加速 | 是：`HostInvariant.N6NoUnauthorisedHorizontalAcceleration` | 无授权时水平速率不增益 |
| N10 可回放 | 是：`HostReplay.RecordedContactLogReplaysToIdenticalHashSequence` | 记录「快照 + 输入」重放，状态哈希序列逐位一致 |
| N11 法线不越锥 | 是：`HostAdversarial.RidgedSlopeDoesNotAccelerateOrJitter` | 聚合法线 Z 落在本帧单位化接触法线 Z 的 [min, max] 内 |
| N13 动态支撑 | 是：`HostAnalytic.MovingPlatformCarriesTheCharacter` 等 | 表面速度把角色带走 |
| N14 微法线噪声 | 是：`HostAdversarial.PebbleFieldEpsilonNoiseIsLipschitzStable` | 无净加速、偏差有界 |
| N15 不稳定支撑 | 是：`HostAnalytic.RampExactly45DegreesIsAccepted` / `SteepRampIsSlopeRejected` | 阈值两侧 |
| N19–N21 对等耦合 | 部分：`HostInvariant.N19ToN21PeerCouplingIsSymmetricOrderIndependentAndPositionOnly` | 用真实角色状态喂对等耦合，验对称 / 顺序无关 / 外推开关 / 失效检测；三档语义与误差上界在 `PeerCouplingTest` 单元层逐位锁定。多 actor 的网络级往返属宿主编排，不在本层 |
| 能量预算 | 是：`HostInvariant.EnergyBudgetBoundsActiveChannelKineticEnergy` | 主动通道动能增量 ≤ Σ P·dt |
| 快照段全序 / 溢出 | 否，单元层（`ContactContractTest`） | 与几何无关，端到端只是重复 |
| 仲裁 §10.3 裁决 | 否，单元层（`AuthorityArbitrationTest`） | 同上 |
| POD 逐字节 | 否，单元层（`PodPaddingTest`） | 同上 |
| 定点舍入路径 | 否，单元层（`IntegratorTest` 的定点类型化用例 / `ErrorBudgetTest`） | 端到端不引入新的舍入路径 |

N11 的实现口径提醒：`AggregateSupport` 在 `HysteresisSteps ≥ 2` 时会把上一帧的接触（`Retained`）
也纳入聚合，因此「聚合法线落在本帧接触锥内」只有在关闭迟滞（`HysteresisSteps = 1`）或把上一帧接触
一并计入时才是精确断言——`HostAdversarial` 选择前者。
