# 宿主接入规范：接触契约（M0-B / B1）

内核**不做几何查询**（零几何依赖）。宿主在自己的物理世界里执行 broadphase / narrowphase，
把结果整理成定容的 `CollisionSnapshot`；内核只读该快照（规范 §5.1 A5）。本文件规定这三件
交付物的契约与坐标约定；接触的去抖、预算、力加总与调试属后续交付（B6）。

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
| 8 | 宿主查询需批量化 | 逐探针单独查询会打断缓存与 job 批处理；必须凑 `ProbeRequestBatch` | B6 补齐 |

## 5. 探针与去抖（B6 补齐）

## 6. 接触预算与力加总（B6 补齐）

## 7. 调试与可视化（B6 补齐）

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

