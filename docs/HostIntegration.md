# 宿主接入规范：接触契约（M0-B / B1）

内核**不做几何查询**（零几何依赖）。宿主在自己的物理世界里执行 broadphase / narrowphase，
把结果整理成定容的 `CollisionSnapshot`；内核只读该快照（规范 §5.1 A5）。本文件规定这三件
交付物的契约与坐标约定；接触的去抖、预算、力加总与调试属后续交付（B6）。

**B6b 追加**：§9 起给出一份**可运行的参考几何适配器**（`demo/src/Geometry/`）、三引擎接入映射表、
常见失败模式与性能注记；§13 明确哪些不变量能端到端验、哪些只能留在单元层。

## 1. 三件交付物

| 交付物 | 位置 | 作用 |
|---|---|---|
| 接触契约 | `cbl/contact/ContactTypes.h`、`cbl/contact/CollisionSnapshot.h` | 热/冷分区的定标整数布局、**扁平接触池 + 每 actor 索引**、两级确定性溢出与校验 |
| 查询请求 | `cbl/contact/ProbeRequest.h` | 宿主 broadphase 的输入：SoA 探针批次（形状、半径、本步与上一步位置、Overlap/Sweep） |
| 坐标约定 | `cbl/contact/HostConvention.h`、`cbl/contact/SupportPolicy.h` | 带符号轴置换 + 有理尺度、伪向量方向语义、支撑判定默认值 |

### 1.1 快照的存储组织

旧口径「每 actor 预留 32 条接触」会让快照固定占 64 × 2312 B = **148 KB**，而多数 actor
每帧只有 1–4 条接触，浪费 10–30× 带宽。现在改为**两个连续池 + 一张每 actor 索引**：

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

池段**恒按 actorId 升序排列**：新 actor 的段插到它的 id 序位置、后续段整体后移。因此给定同一
逻辑内容，**整快照的每一个字节都与写入顺序无关**——Unity DOTS 与 Unreal Mass 那样分块/多线程/乱序
写入也能得到逐位相同的快照。代价是"后插入的 actor id 更小"时需要移动后续段；**按 actorId 升序提交
是零移动的常见快路径**（纯性能建议，不是正确性要求）。

`ComputeContentHash(snapshot, seed = 0)` 另外提供**与内存布局解耦**的内容摘要，口径是：

1. 前缀折叠 `SchemaVersion` / `ActorCount` / `ContactCount` / `Tick`（不含 `ContentHash` 自身）；
2. 按 **actorId 升序**遍历有效 actor，逐 actor 折叠 `(actorId, count)`；
3. 每个 actor 的接触**按 `ContactKey` 升序**折叠规范小端字节（热区 22 B + 冷区 44 B，
   不含 `Reserved` 对齐填充）；
4. **禁止**直接对整块池字节做哈希——那是布局哈希，跨容量或跨结构体会变。

结论：`ContentHash` 与内核求解结果都不随写入顺序变；由于池段本身也已按 actorId 规范化，**整快照字节
同样顺序无关**，M1 接触日志可以直接做字节级比对。

## 2. 接入步骤

1. **选约定**：按引擎选 `MakeUnityConvention()` / `MakeGodotConvention()` /
   `MakeUnrealConvention()`，或在启动期用 `ValidateConvention()` 自检自定义的 `AxisMap`
   （合法置换、`|det| = 1`、up 轴落到内核 Z、尺度为正）。
2. **选容量**：默认 `CollisionSnapshot` 即可；更大世界用 `CollisionSnapshotT<A, C>`，
   内存用 `GetSnapshotBytesFor(A, C)` 精确计算。
3. **凑批次**：把本 tick 需要查询的探针（`DefaultMaxActors × MaxProbesPerActor` 以内）写成
   `ProbeRequestBatch`：位置与半径是 1/2^24 定标整数，送入前经 `TransformPositionToKernel`
   （向量用 `TransformVectorToKernel`，角量用 `TransformPseudoVectorToKernel`）。
4. **跑查询**：宿主在自己的物理世界执行 `Overlap`（只在本步末端）或 `Sweep`
   （从 `PreviousPosition` 到 `Position`，回填 `Tau`）。所有位置都应带 `contactOffset`
   对应的皮肤距离，查询结果不要穿过 CCD 的连续检测。
5. **回填快照**：每条接触用 `PushActorContact(snapshot, actor, hot, cold)` 写入——
   它负责段增长、段内全序与两级溢出，返回 `EContactPushResult`：
   `Added` / `Replaced`（actor 内满，替换段尾最浅）/ `Rejected`（actor 内满且新接触更浅）/
   `PoolFull`（全局池满，确定性拒绝）/ `InvalidActor`。
   **并发查询的宿主建议「分块查询 → 各自暂存 → 按 actorId 升序提交」**：池段恒按 actorId 规范化，
   升序提交可避免后续段后移。这只是性能建议，**不是正确性要求**——快照字节、`ContentHash` 与内核结果
   都已与写入顺序无关。
6. **复用缓冲区**：一帧结束后用 `ResetSnapshot(snapshot)` 只清「头 + 已用索引/池区间」，
   成本 O(已用 actor + 已用接触)，而不是 O(整个快照)。
7. **交给内核**：求解层读取时先用 `ValidateSnapshot()` 校验版本、计数与段区间；用
   `GetActorContacts(snapshot, actor)` 取 `{Hot, Cold, Count}` 连续段视图，越界返回
   `nullptr` / 空段，不抛异常。聚合阶段只遍历热区。
8. **回归**：空快照必须对既有 `Impulse::Step` 零扰动
   （`ContactContract.EmptySnapshotDoesNotPerturbImpulseStep`）。

## 3. HostConvention 三引擎映射表

内核坐标系恒为**右手系、Z 向上**（重力沿 −Z）。`AxisMap` 的定义是
`kernel_i = sign(AxisMap[i]) * host_{|AxisMap[i]|−1}`：

| 引擎 | `EUpAxis` | `EHandedness` | `AxisMap` | 位置（内核 ← 宿主） | `det` | 尺度 |
|---|---|---|---|---|---|---|
| Unity | Y | Left | `{1, 3, 2}` | `(x, y, z) = (hx, hz, hy)` | −1（镜像） | 1/1 |
| Godot | Y | Right | `{1, −3, 2}` | `(x, y, z) = (hx, −hz, hy)` | +1（保手性） | 1/1 |
| Unreal | Z | Left | `{1, −2, 3}` | `(x, y, z) = (hx, −hy, hz)` | −1（镜像） | 1/100（1 uu = 1 cm） |
| 内核自身 | Z | Right | `{1, 2, 3}` | 恒等 | +1 | 1/1 |

- 左手宿主必须给镜像置换（`det = −1`），右手宿主必须保手性（`det = +1`）；
  `ValidateConvention()` 会把这条和 up 轴落点一起校验。
- 度量换算全程整数：先轴置换（精确），再有理性缩放。除不尽时**舍入到最近、半数远离零**，
  并饱和到 int64。Unreal 的 1 uu = 1/100 m 下，25 uu 的整数倍可精确往返。
- **普通向量 vs 伪向量**：位置、速度、位移差按轴置换 + 尺度换算；角速度、角冲量、力矩是
  伪向量（轴向量），在镜像（`det = −1`）下**额外乘 det 符号**。即「普通向量按轴置换；
  伪向量（角量）额外乘 det」。漏掉这一步会让 Unity / Unreal 的转向与 Godot 相反，
  表现为「接入即出碰撞问题」。

## 4. 常见坑列表

| # | 坑 | 说明 | 状态 |
|---|---|---|---|
| 1 | `contactOffset` / `restOffset` | 查询半径与皮肤厚度的关系（`MakeSkinWidthForRadius` 取半径 10%） | B6 补齐 |
| 2 | CCD | 高速旋转/移动下的连续检测与扫掠 τ 的对齐 | B6 补齐 |
| 3 | trigger vs solid | 触发器不产生接触、不参与支撑 | B6 补齐 |
| 4 | one-way | 单向面只在 `ESurfaceFlag::OneWay` 与法线侧产生接触 | B6 补齐 |
| 5 | layer / channel | 宿主 layer 掩码决定查询能命中哪些几何 | B6 补齐 |
| 6 | kinematic vs dynamic | 运动学表面要给表面速度（`ContactCold::SurfaceVelocity*`） | B6 补齐 |
| 7 | 引擎胶囊半径与 skin | 引擎胶囊半径 + skin 与内核探针半径的换算 | B6 补齐 |
| 8 | 宿主查询需批量化 | 逐探针单独查询会打断缓存与 job 批处理；必须凑 `ProbeRequestBatch` | 见 §9–§13 |

## 5. 探针与去抖（见 §9.4、§11.4）

去抖由 `SupportPolicy::HysteresisSteps` 表达（默认 2 帧），聚合与预算共用同一份「上一帧快照」；
参考适配器的端到端套件覆盖了「噪声不产生净加速」与「关闭迟滞后的锥内断言」。

## 6. 接触预算与力加总（见 §9.6、§13）

`ContactBudget` 的法向力 `N_k` 是**力预算**（§9.4），`SolveContacts` 把它折成冲量 `N_k·dt`；
它与 §4 5.7 的容纳扫掠是**位置与速度两条独立的保证**，只做前者会让下落中的角色穿出地面。

## 7. 调试与可视化（见 §12）

热/冷分区、64 B 对齐分段与线程数无关性见 §12；`test/host` 的每个场景都可直接打印
位置 / 速度 / `Grounded` / 账本计数，Demo 侧只要把同一份世界喂给 `ReferenceWorld` 即可复用。

## 8. C ABI（B6a）

内核是 C++ API（命名空间 `Cbl::Kernel::...`、模板化快照 `CollisionSnapshotT<A, C>`）。C++ 没有稳定 ABI，
Unity `[DllImport]`、Godot GDExtension、Unreal 插件与 Rust 都绑不上。B6a 因此加了一层**薄薄的原生 C 门面**，
不重写内核：

| 交付物 | 位置 | 作用 |
|---|---|---|
| C 头文件 | `core/include/cbl/capi/CblAbi.h` | 合法 C11：POD 镜像类型、`ECblStatus`、版本/尺寸自描述、16 个 `cbl_*` 函数 |
| 转发实现 | `core/src/capi/CblAbi.cpp` | 校验 `struct_size`/指针/计数 → 映射到内核 POD → 调用既有纯函数 → 映射回 POD；`static_assert` 冻结布局 |
| C 编译单元 | `test/capi/cbl_abi_c_test.c` | 由 **C 编译器**编译的烟雾测试，证明头文件是合法 C |
| 一致性回归 | `test/capi/CblAbiTest.cpp` | C ABI vs C++ 逐位一致、错误码矩阵、快照/仲裁/符号清单 |

每个 `cbl_*` 只是既有纯函数的转发，**结果与 C++ 路径逐位一致**；不存在第二套物理。

### 8.1 版本与尺寸自检（启动期三步）

1. **查版本**：`cbl_get_abi_version()` 返回打包值 `(major<<16)|(minor<<8)|patch`；与绑定的
   `CBL_ABI_VERSION_*` 对照，或直接 `cbl_check_abi_version(CBL_ABI_VERSION_CURRENT)`。**主版本必须相同**；
   次版本/补丁号不参与拒绝，只追加的演进由 `struct_size` 兜底。
2. **查 struct_size**：每个**调用边界**结构体首字段是 `size_t struct_size`（调用方填 `sizeof`），库内校验
   `struct_size >= 期望值`，不匹配返回 `ECblStatus_StructSizeMismatch`，**绝不按错误尺寸读取**。
   嵌套的镜像类型（如 `CblCanonicalState`）不带 `struct_size`，尺寸用 `cbl_get_struct_size(kind)` 查询。
3. **空接触回归**：用默认输入跑一次 `cbl_step`，把 `cbl_hash_state` 的结果与构建期发布的黄金常量对照；
   开发期可直接与 C++ `Impulse::Step` 对拍。

```c
#include <cbl/capi/CblAbi.h>
#include <string.h>

static int cbl_startup_check(void)
{
    CblStepInput input;
    CblStepResult result;
    if (cbl_check_abi_version(CBL_ABI_VERSION_CURRENT) != ECblStatus_Ok) { return -1; }
    if (cbl_get_struct_size(ECblStructKind_CanonicalState) != sizeof(CblCanonicalState)) { return -1; }
    if (cbl_get_struct_size(ECblStructKind_ContactSolveInput) != sizeof(CblContactSolveInput)) { return -1; }

    memset(&input, 0, sizeof(input));
    memset(&result, 0, sizeof(result));
    input.struct_size = sizeof(input);
    result.struct_size = sizeof(result);
    input.Delta.Numerator = 1U;
    input.Delta.Denominator = 60U;
    input.Medium.Gravity = 9.81;
    if (cbl_step(&input, &result) != ECblStatus_Ok) { return -1; }
    return (cbl_hash_state(&result.State, 0U) == CBL_GOLDEN_EMPTY_STEP_HASH) ? 0 : -1;
}
```

### 8.2 错误码表

错误**只经返回值**传递（没有 `cbl_last_error()`、没有 errno 式全局）：

| 返回码 | 触发条件 |
|---|---|
| `ECblStatus_Ok` | 成功 |
| `ECblStatus_NullArgument` | 必需指针为空（输入/输出/计数/结果指针） |
| `ECblStatus_StructSizeMismatch` | `struct_size` 小于本库期望值 |
| `ECblStatus_AbiVersionMismatch` | `cbl_check_abi_version` 的主版本不一致 |
| `ECblStatus_CountOutOfRange` | 计数/下标超上限（仲裁 > 32、支撑接触 > 32、快照 actor 越界） |
| `ECblStatus_BufferTooSmall` | 仲裁输出缓冲容量 < 候选数 |
| `ECblStatus_InvalidArgument` | 内核逐条校验拒绝（细节看 `cbl_arbitrate_ex` 的 `FirstError`） |
| `ECblStatus_InternalError` | 预留：不应发生 |

无错误通道的例外只有两个：`cbl_hash_state` / `cbl_hash_snapshot` 空指针返回 `0`，
`cbl_get_struct_size` 未知 kind 返回 `0`。

### 8.3 无全局状态

ABI **不维护任何跨调用的可变状态**。因此内核对「无共享可变状态 ⇒ 线程安全、可并发」的价值原样保留：
只要调用方不共享同一份输入/输出缓冲区，任意线程可以并发调用任意 `cbl_*` 函数。快照是宿主提供的普通内存，
两个线程写同一份快照属于数据竞争，与内核无关。

### 8.4 绑定示例

**C#（Unity / .NET）**——结构体用 `[StructLayout(LayoutKind.Sequential)]` 逐字段对齐，函数用 `[DllImport]`：

```csharp
[StructLayout(LayoutKind.Sequential)]
internal struct CblStepResult
{
    public UIntPtr struct_size;    // x64 上 8 字节
    public CblCanonicalState State;
    public CblWorkingState Working;
    public CblVelocityVector EffectiveVelocity;
}

[DllImport("CBLKernel", CallingConvention = CallingConvention.Cdecl)]
internal static extern int cbl_step(ref CblStepInput input, ref CblStepResult result);

[DllImport("CBLKernel", CallingConvention = CallingConvention.Cdecl)]
internal static extern ulong cbl_hash_state(ref CblCanonicalState state, ulong seed);
```

**Godot GDExtension（C++）**——GDExtension 的 C/C++ 代码可以直接包含 CblAbi.h 并调用，无需额外绑定层：

```cpp
#include <cbl/capi/CblAbi.h>

void StepCharacter(const CblStepInput& in, CblStepResult& out)
{
    if (cbl_step(&in, &out) != ECblStatus_Ok) { return; }
    // out.State.PositionX 等单位是 1/4096 m，送入引擎前除以 CBL_POSITION_SCALE。
}
```

**Unreal 插件（C++）**——把内核编成静态库直接链接，或加载 DLL 后取同一组 `cbl_*` 导出：

```cpp
void* Handle = FPlatformProcess::GetDllHandle(TEXT("CBLKernel.dll"));
using StepFn = int (*)(const CblStepInput*, CblStepResult*);
StepFn Step = reinterpret_cast<StepFn>(FPlatformProcess::GetDllExport(Handle, TEXT("cbl_step")));
CblStepResult Result{};
Result.struct_size = sizeof(CblStepResult);
Step(&Input, &Result);   // Unreal 的 1 uu = 1 cm，送入前按 HostConvention 换算
```

### 8.5 哪些东西不属于 ABI

- **模板快照容量**：`CollisionSnapshotT<A, C>` 的任意实例化不是 ABI 的一部分；ABI 只固定默认容量别名
  `CollisionSnapshotT<64, 512>`（`CblCollisionSnapshot`，37,928 B）。更大世界请以宿主侧容量自行分配，
  或等待后续版本追加容量参数化的入口。
- **内核内部类型与实现细节**：CNL 定标标量、`ActorContacts` 视图、算法中间量都不出现在 ABI 里。
- **池的物理写入顺序**：快照字节与 `ContentHash` 已与写入顺序无关，因此它不是 ABI 合约的一部分。
- **函数指针回调**：当前没有宿主回调；内核不做几何查询，也不需要分配器回调。

### 8.6 ABI 设计决定（留痕）

- **版本**：ABI 0.1.0，`cbl_get_abi_version()` 打包 `(major<<16)|(minor<<8)|patch`；`cbl_check_abi_version` **只要求主版本相同**，次/补丁宽松（只追加的演进由 `struct_size` 兜底）。
- **`struct_size` 只在调用边界信封**（`CblStep{Input,Result}` / `CblContactSolve{Input,Result}` / `CblArbitrationReport`）；POD 镜像不带（`CblCanonicalState` 必须 48 B），嵌套类型用 `cbl_get_struct_size(kind)` 自检；校验用 `>=` 以接受更新的绑定。
- **快照无 `struct_size`**：默认容量 `CblCollisionSnapshot` 与 `CollisionSnapshotT<64,512>` 逐位一致（37,928 B），尺寸由 `cbl_snapshot_bytes` 给出，内容由 `SchemaVersion` 校验。
- **C 枚举不作结构体字段**（C enum 通常是 `int`，会破坏布局）：镜像字段一律用固定宽度整数，值域枚举单独 `typedef` 供传值。
- **导出宏条件**：`CBL_API` 的 `visibility("default")` 只在非 Windows 且定义 `CBL_ABI_SHARED` 时展开（否则 clang-cl 报 `-Wignored-attributes` ⇒ `/WX` 失败）；默认静态库为空，该行以 `// CBL-ALLOW:` 通过 KernelConstraints。
- **快照零拷贝**：`capi` 对 `CblCollisionSnapshot` 做「同地址、两种视图」重解释以避免逐接触 38 KB 拷贝；布局由 `static_assert` 逐字段冻结，非 MSVC 内核目标以 `-fno-strict-aliasing` 兜底严格别名，回归锁是测试里的 `memcmp == 0`。
- **错误码映射**：`Arbitrate` 的 `NullInput→NullArgument`、`CountOverflow→CountOutOfRange`、`BufferTooSmall→BufferTooSmall`、逐条校验拒绝→`InvalidArgument`（细节在 `cbl_arbitrate_ex` 的 `FirstError`）。
- **额外两个函数**：`cbl_check_abi_version`（否则 `AbiVersionMismatch` 不可达）与 `cbl_arbitrate_ex`（暴露内核 `ArbitrationReport`：冲突位 / 剔除计数 / 首错）；`cbl_aggregate_support` 把内核的静默钳制变成显式 `CountOutOfRange`，把 precondition 显式化。

---

## 9. 参考几何适配器（M0-B / B6b 交付物 1）

内核是零几何的：它只吃 `CollisionSnapshot`（宿主探针的产物）与 `SweepHit`（宿主扫掠的结果）。
本节给出一份可运行的参考实现（`demo/src/Geometry/`），把本文档前八节的「宿主必须提供什么」从
接口承诺变成可照抄的代码。它不含 GPU、SDL、glm 或任何第三方，单独成静态库 `CBLReferenceGeometry`，
在 `-DCBL_BUILD_DEMO=OFF` 下也能被 `test/host` 使用。

### 9.1 设计约束

| 约束 | 口径 |
|---|---|
| 存储 | 全部 POD 定标整数（1/2^24 m、Q0.15、1/2^20 τ、1/2^16 m/s），定容数组，零分配、无异常 |
| 查询数学 | 中间量用 `double`，运算顺序固定；无超越函数（只用 `sqrt` / `fabs` 这类代数运算） |
| 坐标系 | 世界内部恒为内核系（右手、Z 上）；宿主系只在入口处经 `HostConvention` 换算 |
| 无隐式填充 | `ReferenceWorld` / `RefContactBuffer` 的对齐空洞由显式 `Reserved` 吸收，可整块 `memcmp` |
| 形状 | AABB、球、胶囊、三角汤（mesh） |
| 容量 | 32 AABB / 16 球 / 16 胶囊 / 4 三角汤 / 64 三角形 / 16 材质；超容量返回 `false` 或确定性拒绝 |

### 9.2 API 一览

| 类别 | 入口 | 说明 |
|---|---|---|
| 建世界 | `AddBox` / `AddSphere` / `AddCapsule` / `AddMesh` + `AddMeshTriangle` | 内核系定标整数；`AddMesh` 返回实例下标，其后按序追加三角形 |
| 材质 | `SetMaterialFriction` | Q0.15 摩擦表，索引 = `ContactCold::Material` |
| 探测批 → 快照 | `FillSnapshotFromProbeBatch` | 末端重叠 + 扫掠补写；经 `PushActorContact` 两级溢出；置 `HasStableIds` |
| 扫掠 → SweepHit | `SweepSphere` / `SweepCapsule` | 解析球扫掠（AABB / 球 / 三角面命中）+ 三角掠边细分回退 |
| 支撑上下文 | `MakeSupportContext` | 内核 +Z（**Up 全 0 表示内核约定的精确 +Z**，Q0.15 无法表示 1.0；见规范 §16.6）、角色速度、材质摩擦表指针 |
| 移动平台 | `GetPrimitiveSurfaceVelocity` | 返回 m/s，便于断言「被带走」 |
| 宿主约定入口 | `AddHostBox` / `AddHostSphere` / `AddHostCapsule` / `AddHostMesh` + `AddHostMeshTriangle` | 接受 1/2^24 宿主单位的位置与 1/2^24 宿主单位/秒的表面速度 |
| 端到端示例 | `MakeReferenceCharacterConfig` / `StepReferenceCharacter` | 探针 → 快照 → 支撑 → `StepWithContacts` → §4 5.7 容纳扫掠；输出位置 / 速度 / `Grounded` |

单位提醒：内核系 `Add*` 的 `InSurfaceVelocity` 直接是 `ContactCold::SurfaceVelocity` 的量子
1/2^16 m/s；`AddHost*` 的表面速度是 1/2^24 宿主单位/秒，先换算再降到 1/2^16。

### 9.3 最短端到端示例

```cpp
ReferenceWorld world{};
AddBox(world, {0, 0, -RawMeters(1)}, {RawMeters(10), RawMeters(10), 0}, /*id*/ 1, /*mat*/ 0,
       static_cast<std::uint16_t>(ESurfaceFlag::SupportCapable));

ReferenceCharacter character{};
State::CanonicalStateSpec spec{};
spec.PositionZ = 0.3;
spec.MassKilograms = 80.0;
character.State = State::MakeCanonicalState(spec);

const ReferenceCharacterConfig config = MakeReferenceCharacterConfig(80.0, RawLength(3, 10));
const Impulse::MediumResponse medium = MakeStandardGravity();
for (int step = 0; step < 600; ++step)
{
    const Impulse::StepResult result =
        StepReferenceCharacter(character, world, config, Impulse::ImpulseVector{}, medium, 1.0e9);
    // result.State / result.EffectiveVelocity / character.Frame.Grounded 即宿主需要的输出。
}
```

### 9.4 如何在自己的引擎里写「探测 → 快照」

```text
for each actor:
    for each probe (<= MaxProbesPerActor):
        request.ActorId / ProbeIndex / Role / ShapeKind / Radius / Position / QueryKind = ...
    FillSnapshotFromProbeBatch(world, batch, snapshot)          // 你的 broadphase + narrowphase 在这里
    // 或者：自己的查询 -> 自己调 PushActorContact(snapshot, actor, hot, cold)
```

顺序即契约：

1. 位置是 1/2^24 m 的定标整数，送入前必须过 `TransformPositionToKernel`；
2. 查询半径含 contactOffset（皮肤）：**查询半径 = 物理半径 + skin、扫掠半径 = 物理半径 − skin**
   （`Slide` 在首次触达处**再加**一次 `SkinWidth`，两者相抵后物理球恰好停在表面，而查询球在下一帧仍
   与表面重叠，接触才不会每帧丢失）。三者关系已记入规范 §16.6 待补；
3. 接触键：有稳定几何编号时用 `ContactKey{ProbeIndex, PrimitiveId}`；没有时用
   `MakeFallbackPrimitiveId` 对量化位置折叠（参考适配器在扫掠补写路径就是这么做的）；
4. 法线指向角色（自由侧）、Q0.15；穿透 1/2^24 m；τ 用 `QuantizeTau`；
5. 写入只经 `PushActorContact`：段增长、段内全序与两级溢出都在里面。

### 9.5 如何在自己的引擎里写「扫掠 → SweepHit」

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
| 球 vs 三角（掠边/掠角） | `TriangleSubdivisionSteps = 32` 段确定性细分 + 二分 | 区间内不穿 | 细分步长 = 平板区间 / 32 |
| 胶囊 | 轴线采样 `CapsuleSampleCount = 9` 个球 | 采样间距级 | 相邻采样点间距 = 轴长 / 8 |

没有解析扫掠的宿主：至少要实现「上一位置 → 本位置」的保守推进。绝不能用「末端位置做一次重叠」
代替扫掠——0.02 m 薄墙在一帧 8 m/s（0.133 m）下会被直接跳过。

### 9.6 关键发现：B5 的 N_k 是「力预算」，不是自适应约束

端到端跑通参考角色时暴露出一条规范未写清、但行为已冻结的语义：`ContactBudget` 的 `N_k` 是
规范 §9.4 的力（`LoadShare` 下 `ΣN_k = m·g`），`SolveContacts` 把被动法向冲量取成
`Jn_k = N_k·dt`（受执行器上限与摩擦锥），它不按当前法向速度自适应。后果：

- 静止站姿每 tick 得到 `+m·g·dt` 的向上冲量，与重力 `-m·g·dt` 的动量恰好抵消；
- 但积分器的「步首冲量取整步位移」约定会让位置每 tick 多出 `½·g·dt²` 的净上移；
- 更关键的是：已在下落的身体不会被这个冲量拉回（它每 tick 只移除 `g·dt` 的速度），
  因此「无穿透」的位置层保证只能来自 §4 步骤 5.7 的容纳扫掠（每 tick ≤ `MaxRecoverySpeed·dt` 的去穿透）。

参考角色因此两件事都做：B5 管速度（接触冲量），B4 管位置（collide-and-slide）。宿主接入时不要只做 B5，
否则角色会以恒定速度下坠并从地面下方穿出。该「宿主必须实现/调用扫掠层」的接入前提已记入规范 §16.6 待补。

---

## 10. 三引擎映射表（M0-B / B6b 交付物 4）

内核坐标系恒为右手系、Z 向上（重力沿 −Z）。`kernel_i = sign(AxisMap[i]) · host_{|AxisMap[i]|−1}`。

### 10.1 Unity（`MakeUnityConvention()`）

| 项 | 值 / 做法 |
|---|---|
| 约定 | `AxisMap {1, 3, 2}`、`Up = Y`、`Left`、尺度 1/1；`det = −1`（镜像） |
| 位置 | `(x, y, z)_kernel = (hx, hz, hy)` |
| 单位 | 1 Unity 单位 = 1 m，直接送 1/2^24 定标整数 |
| 探测 | `Physics.Raycast` / `Physics.SphereCast` / `Collider.Cast`（触发器用 `QueryTriggerInteraction.Ignore`） |
| 时序 | `FixedUpdate` 默认 50 Hz；内核恒定物理率应设 60 Hz，或按闭式调度跑多个物理步 |
| 伪向量 | 角速度 / 角冲量 / 力矩必须走 `TransformPseudoVectorToKernel`（镜像下额外乘 `det`） |
| 移动平台 | 平台的 `GetPointVelocity` 写进 `ContactCold::SurfaceVelocity*` |

### 10.2 Godot（`MakeGodotConvention()`）

| 项 | 值 / 做法 |
|---|---|
| 约定 | `AxisMap {1, −3, 2}`、`Up = Y`、`Right`、尺度 1/1；`det = +1`（保手性） |
| 位置 | `(x, y, z)_kernel = (hx, −hz, hy)` |
| 单位 | 1 Godot 单位 = 1 m |
| 探测 | `PhysicsDirectSpaceState3D` 的 `intersect_shape`（重叠）/ `cast_motion`（扫掠，安全/不安全比例正好对应 τ） |
| 时序 | physics tick 默认 60 Hz，与内核默认物理率一致 |
| 伪向量 | `det = +1`，伪向量与普通向量同式（不要多乘符号） |
| 移动平台 | `AnimatableBody3D` / `CharacterBody3D` 的 `get_platform_velocity` 写进表面速度 |

### 10.3 Unreal（`MakeUnrealConvention()`）

| 项 | 值 / 做法 |
|---|---|
| 约定 | `AxisMap {1, −2, 3}`、`Up = Z`、`Left`、尺度 1/100（1 uu = 1 cm）；`det = −1` |
| 位置 | `(x, y, z)_kernel = (hx, −hy, hz)`，单位换算 1/100 |
| 单位 | 宿主位置以 1/2^24 uu 送入；25 uu 的整数倍（0.25 m）可精确往返 |
| 探测 | `SweepSingleByChannel`（扫掠）/ `OverlapMulti`（重叠） |
| 时序 | substep ≈ 1/60 s；`UCharacterMovementComponent` 的子步要与内核恒定物理率对齐（不要用渲染帧 dt） |
| 伪向量 | `det = −1`，角量必须走伪向量换算 |
| 移动平台 | `UPrimitiveComponent::GetPhysicsLinearVelocityAtPoint` 写进表面速度 |

### 10.4 三引擎公共注意

- 手性只用 `AxisMap` 表达：左手宿主必须给 `det = −1`、右手必须给 `det = +1`；
  `ValidateConvention()` 在启动期交叉校验 up 轴落点与行列式符号。
- 伪向量漏乘 `det` 的症状是「接入即出碰撞问题」：Unity / Unreal 的转向与 Godot 相反。
- 同一逻辑场景在三种约定下必须得到逐位相同的内核系世界——`test/host/ConventionConsistencyTest`
  就是这条回归锁（整块 `memcmp` + 状态哈希逐位一致）。
- 角速度是无量纲量：宿主长度刻度不是 1:1 时，为它单独用尺度 1/1 的约定。

---

## 11. 常见坑与失败模式

### 11.1 不做扫掠的宿主 ⇒ 确定性细分回退

只做「末端重叠」的宿主在高速度下必然隧穿：0.02 m 薄墙 + 8 m/s @60 Hz = 0.133 m/帧，是墙厚的 6.7 倍。
最小可行替代是确定性细分回退：把本步位移切成 K 段，逐段重叠并在首次命中处二分，K 与最坏误差 = 位移/K。
参考适配器的三角掠边路径就是这样（K = 32），AABB / 球 / 三角面命中是解析的。

### 11.2 引擎子步与内核恒定物理率的关系

`SlideConfig::Delta` 必须是恒定物理步长（`PhysicsConfig::StepsPerSecond` 的倒数），不是提交率
tick 的时长。Unity `FixedUpdate` 50 Hz、Godot 60 Hz、Unreal substep ~1/60 s 都只是宿主查询的节奏；
总时长固定的前提下，内核应按闭式调度跑固定数量的物理步（`Time::GetPhysicsStepsForTick`），否则
「更新率 / 提交率不改变移动效果」会被破坏。

### 11.3 移动平台的表面速度

运动学平台必须给 `ContactCold::SurfaceVelocityX/Y/Z`（1/2^16 m/s）并置 `ESurfaceFlag::Dynamic`；
否则摩擦会把角色按「静止地面」处理，表现为站在平台上原地打滑。参考适配器把表面速度存在图元上，
`FillSnapshotFromProbeBatch` 时回填，`MakeSupportContext` 负责角色速度。

### 11.4 凹凸地面 / 碎石的法线抖动

高频法线会被聚合法线放大成「净加速」与「抖动」。两条防线：聚合是严格正权重的凸组合
（`raw_k = clamp(pen,0,SkinWidth)+1 > 0`，N11 的法线不越锥），以及两帧去抖（`HysteresisSteps`）。
参考适配器的 `test/host/AdversarialGeometryTest` 把生成器的脊 / 石子 / ±ε 噪声推进到端到端，
断言水平速率与单步位移有界。

### 11.5 「同机一致」与「跨机一致」的边界

- 同机一致（本仓库的回归锁）：约定换算是整数的，三种宿主表达会先变成逐位相同的内核系输入，再进入
  同一段内核演算 ⇒ 结果逐位相同。适配器的查询数学用 `double`，但运算顺序固定，同一台机器可复现。
- 跨机一致：内核定点路径（`FixedStep` / `FixedIntegrator`）由构造保证逐位一致；浮点路径与宿主
  查询不保证跨编译器 / 跨 CPU 逐位一致。判据是：相同的量化接触输入 ⇒ 相同的内核输出。

---

## 12. 性能注记

### 12.1 热 / 冷路径

聚合阶段只遍历 `HotPool`（24 B/条），冷区（48 B/条）只在需要接触点 / 材质 / 表面速度时按同一索引取。
默认快照 64 actor / 512 接触 = 37,928 B，实际工作集只与真实接触数成正比。

### 12.2 64 字节对齐分区

`CollisionSnapshotT` 的头 40 B + 索引 16×A + 热池 24×C + 冷池 48×C 首尾相接且无填充；热池 24 B 步长
让一条缓存行装 2.67 条接触。按 actor 分块查询时，把每个 actor 的段对齐到 64 B 边界可减少伪共享。

### 12.3 默认路径无跨 actor 归约 ⇒ 线程数无关

`SolveContacts` / `StepWithContacts` 只读写调用方给的那一个 actor 的段；快照是只读的普通内存。
因此「位移求解按角色独立并行」满足固定迭代顺序、无共享状态、快照只读三条，线程数不改变结果。接触负载
基准（`CBLKernelBench --contact-only`）在 1/2/4/8 线程下逐角色状态哈希逐位一致。

### 12.4 实测与门槛

- 预算：规范 §14.2 的 P0 每角色 ≤ 0.15 ms/tick（含多形状扫掠 + 8 探针 + 仲裁 + 力加总）。
- 基准：`bench/ContactLoadBench.cpp`（64 角色 × 8 探针 × 4 次扫掠/角色/tick，斜坡 + 阶梯 + 碎石）。
- 门槛纪律：永远打印实测；默认从不失败，只有显式传入 `--enforce-contact-gate` 且实测 > 3× 预算 时
  返回非零。CI 机器噪声大、CPU 代差可达一个数量级，默认硬失败会把「机器慢」误报成「代码退化」。
- ctest 里注册为 `CBLKernelBenchContact`（`--contact-only`，可容忍失败的 smoke）。

---

## 13. 验证边界：N1–N21 端到端 vs 单元层

`test/host/` 把能端到端验的不变量都验了；其余有意留在单元层，理由是不经过宿主几何查询的路径
端到端跑一遍只是重复已经逐位锁定的结论，反而掩盖真正的失败定位点。

**规范归属**：N1–N21 目前只存在于计划中，尚未在规范正文或附录给出定义；该补写请求已记入
规范 §16.6 待补，本节的覆盖清单就是给它准备的对齐依据。

| 不变量 | 端到端（`test/host`） | 说明 |
|---|---|---|
| N1 无穿透 | 是：`HostInvariant.N1NoPenetrationWhileStandingOnFlatGround` | 600 步静置，探针球心不低于地面（含 contactOffset） |
| N6 无授权不加速 | 是：`HostInvariant.N6NoUnauthorisedHorizontalAcceleration` | 无 grant 时水平速率不增益 |
| N10 可回放 | 是：`HostReplay.RecordedContactLogReplaysToIdenticalHashSequence` | 记录「快照 + 输入」重放，状态哈希序列逐位一致 |
| N11 法线不越锥 | 是：`HostAdversarial.RidgedSlopeDoesNotAccelerateOrJitter` | 聚合法线 Z 落在本帧单位化接触法线 Z 的 [min, max] 内 |
| N13 动态支撑 | 是：`HostAnalytic.MovingPlatformCarriesTheCharacter` 等 | 表面速度把角色带走 |
| N14 微法线噪声 | 是：`HostAdversarial.PebbleFieldEpsilonNoiseIsLipschitzStable` | 无净加速、偏差有界 |
| N15 不稳定支撑 | 是：`HostAnalytic.RampExactly45DegreesIsAccepted` / `SteepRampIsSlopeRejected` | 阈值两侧 |
| N19–N21 对等耦合 | 部分：`HostInvariant.N19ToN21…` 用真实角色状态喂 `SolvePeerCoupling` 验对称 / 顺序无关 / 外推开关 / 失效检测；三档语义与误差上界在 `PeerCouplingTest` 单元层逐位锁定 | 多 actor 的网络级往返属宿主编排，不在本层 |
| 能量预算 | 是：`HostInvariant.EnergyBudgetBoundsActiveChannelKineticEnergy` | 主动通道动能增量 ≤ Σ P·dt |
| 快照段全序 / 溢出 | 否，单元层（`ContactContractTest`） | 与几何无关，端到端只是重复 |
| 仲裁 §10.3 裁决 | 否，单元层（`AuthorityArbitrationTest`） | 同上 |
| POD 逐字节 | 否，单元层（`PodPaddingTest`） | 同上 |
| 定点舍入路径 | 否，单元层（`FixedGoldenVectorTest` / `ErrorBudgetTest`） | 端到端不引入新的舍入路径 |

N11 的实现口径提醒：`AggregateSupport` 在 `HysteresisSteps ≥ 2` 时会把上一帧的接触（`Retained`）
也纳入聚合，因此「聚合法线落在本帧接触锥内」只有在关闭迟滞（`HysteresisSteps = 1`）或把上一帧接触
一并计入时才是精确断言——`HostAdversarial` 选择前者。


