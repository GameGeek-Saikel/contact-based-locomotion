# C ABI 参考

> **适用范围**：从 C#、GDScript、Rust 或任何非 C++ 语言调用内核时使用的稳定 C 二进制接口。
> **权威性**：约束性——布局、错误码与版本规则是硬契约，改动必须提升版本号并回归 `CblAbi` 测试。
> **状态**：M0（B6a）已落地；16 个 `cbl_*` 函数与 31 个镜像类型全部由测试锁定。
> **最后核对**：2026-09-28，对照 `core/include/cbl/Abi/CblAbi.h`、`core/src/Abi/CblAbi.cpp` 与 `test/capi/`。
> **相关文档**：宿主接线步骤 [HostIntegration.md](HostIntegration.md)、依赖与许可 [Dependencies.md](Dependencies.md)。
> **维护约定**：新增导出函数必须同时补 `CBL_ABI_FUNCTIONS` 与本文的函数表；布局改动必须补 `static_assert` 并更新版本号。

## 1. 为什么需要它

内核是 C++ API（命名空间 `Cbl::Kernel::...`、模板化快照 `CollisionSnapshotT<A, C>`）。
C++ 没有稳定 ABI，Unity 的 `[DllImport]`、Godot GDExtension、Unreal 插件与 Rust 都绑不上。
因此仓库加了一层**薄的原生 C 门面**，不重写内核：

| 交付物 | 位置 | 作用 |
|---|---|---|
| C 头文件 | `core/include/cbl/Abi/CblAbi.h` | 合法 C11：POD（Plain Old Data，纯数据）镜像类型、`ECblStatus`、版本 / 尺寸自描述、16 个 `cbl_*` 函数 |
| 转发实现 | `core/src/Abi/CblAbi.cpp` | 校验 `struct_size` / 指针 / 计数 → 映射到内核 POD → 调用既有纯函数 → 映射回 POD；`static_assert` 冻结布局 |
| C 编译单元 | `test/capi/cbl_abi_c_test.c` | 由 **C 编译器**编译的烟雾测试，证明头文件是合法 C |
| 一致性回归 | `test/capi/CblAbiTest.cpp` | C ABI 与 C++ 逐位一致、错误码矩阵、快照 / 仲裁 / 符号清单（`SymbolTableIsComplete` 断言恰好 16 个符号） |

每个 `cbl_*` 只是既有纯函数的转发，**结果与 C++ 路径逐位一致**；不存在第二套物理。

## 2. 版本与尺寸自检（启动期三步）

1. **查版本**：`cbl_get_abi_version()` 返回打包值 `(major<<16)|(minor<<8)|patch`；与绑定的
   `CBL_ABI_VERSION_*` 对照，或直接调用 `cbl_check_abi_version(CBL_ABI_VERSION_CURRENT)`。
   **主版本必须相同**；次版本与补丁号不参与拒绝，只追加的演进由 `struct_size` 兜底。
2. **查 struct_size**：每个**调用边界**结构体首字段是 `size_t struct_size`（调用方填 `sizeof`），
   库内校验 `struct_size >= 期望值`，不匹配返回 `ECblStatus_StructSizeMismatch`，
   **绝不按错误尺寸读取**。嵌套的镜像类型（如 `CblCanonicalState`）不带 `struct_size`，
   尺寸用 `cbl_get_struct_size(kind)` 查询（`ECblStructKind` 共 31 个合法 kind）。
3. **空接触回归**：用默认输入跑一次 `cbl_step`，把 `cbl_hash_state` 的结果与构建期发布的黄金常量对照；
   开发期可直接与 C++ `Physics::Step` 对拍。

```c
#include <cbl/Abi/CblAbi.h>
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

## 3. 函数表

| 组 | 函数 | 说明 |
|---|---|---|
| 自描述 | `cbl_get_abi_version` / `cbl_check_abi_version` / `cbl_get_struct_size` | 版本打包值、主版本校验、镜像类型尺寸查询 |
| 容量 | `cbl_snapshot_bytes` / `cbl_default_snapshot_bytes` | 按容量算快照字节数；默认容量别名（37,928 B） |
| 积分 | `cbl_step` / `cbl_step_authorized` / `cbl_step_with_contacts` | 无接触步进、已授权（不投影）步进、接触求解 + 步进 |
| 接触 | `cbl_solve_contacts` / `cbl_aggregate_support` | 冲量求解（主动 / 被动两通道）、支撑聚合 |
| 权威 | `cbl_arbitrate` / `cbl_arbitrate_ex` | 仲裁；`_ex` 额外返回 `ArbitrationReport`（冲突位 / 剔除计数 / 首错） |
| 快照 | `cbl_reset_snapshot` / `cbl_push_actor_contact` | 只清已用范围；写入一条接触（含两级溢出） |
| 哈希 | `cbl_hash_state` / `cbl_hash_snapshot` | 状态哈希与内容哈希（空指针返回 0） |

## 4. 错误码

错误**只经返回值**传递（没有 `cbl_last_error()`、没有 errno 式全局）：

| 返回码 | 触发条件 |
|---|---|
| `ECblStatus_Ok` | 成功 |
| `ECblStatus_NullArgument` | 必需的指针为空（输入 / 输出 / 计数 / 结果指针） |
| `ECblStatus_StructSizeMismatch` | `struct_size` 小于本库期望值 |
| `ECblStatus_AbiVersionMismatch` | `cbl_check_abi_version` 的主版本不一致 |
| `ECblStatus_CountOutOfRange` | 计数 / 下标超上限（仲裁 > 32、支撑接触 > 32、快照 actor 越界） |
| `ECblStatus_BufferTooSmall` | 仲裁输出缓冲容量 < 候选数 |
| `ECblStatus_InvalidArgument` | 内核逐条校验拒绝（细节看 `cbl_arbitrate_ex` 的 `FirstError`） |
| `ECblStatus_InternalError` | 预留：不应发生 |

无错误通道的例外只有两个：`cbl_hash_state` / `cbl_hash_snapshot` 空指针返回 `0`，
`cbl_get_struct_size` 未知 kind 返回 `0`。

## 5. 无全局状态

ABI **不维护任何跨调用的可变状态**，因此内核对「无共享可变状态 ⇒ 线程安全、可并发」的价值原样保留：
只要调用方不共享同一份输入 / 输出缓冲区，任意线程可以并发调用任意 `cbl_*` 函数。
快照是宿主提供的普通内存，两个线程写同一份快照属于数据竞争，与内核无关。

## 6. 绑定示例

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

**Godot GDExtension（C++）**——GDExtension 的 C/C++ 代码可以直接包含 `CblAbi.h` 并调用，无需额外绑定层：

```cpp
#include <cbl/Abi/CblAbi.h>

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

## 7. 哪些东西不属于 ABI

- **模板快照容量**：`CollisionSnapshotT<A, C>` 的任意实例化不是 ABI 的一部分；ABI 只固定默认容量别名
  `CollisionSnapshotT<64, 512>`（`CblCollisionSnapshot`，37,928 B）。更大世界请在宿主侧自行分配。
- **内核内部类型与实现细节**：CNL 定标标量、`ActorContacts` 视图、算法中间量都不出现在 ABI 里。
- **池的物理写入顺序**：快照字节与 `ContentHash` 已与写入顺序无关，因此它不是 ABI 合约的一部分。
- **函数指针回调**：当前没有宿主回调；内核不做几何查询，也不需要分配器回调。

## 8. 布局与常量是怎么锁住的

| 机制 | 做法 |
|---|---|
| 尺寸与偏移 | 每个镜像类型都有 `static_assert` 冻结尺寸与关键字段偏移（`CblCanonicalState` 必须 48 B） |
| 无隐式填充 | 垃圾背景填充守卫：31 个镜像 / 信封（含 5 个调用边界信封与 37,928 B 快照）在 0xCD / 0xAB 背景下逐位相同 |
| `struct_size` 的作用域 | 只在调用边界信封（`CblStep{Input,Result}` / `CblContactSolve{Input,Result}` / `CblArbitrationReport`）；POD 镜像不带，用 `cbl_get_struct_size(kind)` 自检；校验用 `>=` 以接受更新的绑定 |
| 快照 | 默认容量 `CblCollisionSnapshot` 与 `CollisionSnapshotT<64, 512>` 逐位一致，尺寸由 `cbl_snapshot_bytes` 给出，内容由 `SchemaVersion` 校验 |
| 枚举字段 | C 枚举通常是 `int`，会破坏布局：镜像字段一律用固定宽度整数，值域枚举单独 `typedef` 供传值 |
| 导出宏 | `CBL_API` 的 `visibility("default")` 只在非 Windows 且定义 `CBL_ABI_SHARED` 时展开（否则 clang-cl 报 `-Wignored-attributes` ⇒ `/WX` 失败）；默认静态库为空 |
| 快照零拷贝 | 对 `CblCollisionSnapshot` 做「同地址、两种视图」重解释以避免逐接触 38 KB 拷贝；布局由 `static_assert` 逐字段冻结，非 MSVC 内核目标以 `-fno-strict-aliasing` 兜底严格别名，回归锁是测试里的 `memcmp == 0` |
| 错误码映射 | `Arbitrate` 的 `NullInput→NullArgument`、`CountOverflow→CountOutOfRange`、`BufferTooSmall→BufferTooSmall`、逐条校验拒绝 → `InvalidArgument`（细节在 `cbl_arbitrate_ex` 的 `FirstError`） |
| 版本 | ABI 0.1.0；`cbl_check_abi_version` 只要求主版本相同，次 / 补丁宽松，只追加的演进由 `struct_size` 兜底 |
| 额外两个函数 | `cbl_check_abi_version`（否则 `AbiVersionMismatch` 不可达）与 `cbl_arbitrate_ex`（暴露内核 `ArbitrationReport`） |
