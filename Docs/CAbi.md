# C ABI

Cbl 的稳定 C 二进制接口。

## 文件

| 文件 | 作用 |
|---|---|
| `Cbl/Abi/CblAbi.h` | C11 头文件：POD 镜像、`CblStatus`、版本/尺寸自描述、`cbl_*` 函数 |
| `Cbl/Abi/CblAbi.cpp` | 校验 `struct_size` / 指针 / 计数；映射到内核 POD；调用纯函数 |
| `Test/Capi/cbl_abi_c_test.c` | C 编译器烟雾测试 |
| `Test/Capi/CblAbiTest.cpp` | C ABI 与 C++ 逐位一致、错误码矩阵、符号表 |

## 启动检查

1. `cbl_check_abi_version(CBL_ABI_VERSION_CURRENT)` 校验主版本。
2. `cbl_get_struct_size(kind)` 校验镜像类型尺寸。
3. 默认输入运行 `cbl_step`，用 `cbl_hash_state` 对照 `CBL_GOLDEN_EMPTY_STEP_HASH`。

## 函数

| 组 | 函数 |
|---|---|
| 自描述 | `cbl_get_abi_version` / `cbl_check_abi_version` / `cbl_get_struct_size` |
| 容量 | `cbl_snapshot_bytes` / `cbl_default_snapshot_bytes` |
| 积分 | `cbl_step` / `cbl_step_authorized` / `cbl_step_with_contacts` |
| 接触 | `cbl_solve_contacts` / `cbl_aggregate_support` |
| 权威 | `cbl_arbitrate` / `cbl_arbitrate_ex` |
| 快照 | `cbl_reset_snapshot` / `cbl_validate_snapshot` / `cbl_push_actor_contact` |
| 哈希 | `cbl_hash_state` / `cbl_hash_snapshot` |

## 错误码

| 返回码 | 条件 |
|---|---|
| `CblStatus_Ok` | 成功 |
| `CblStatus_NullArgument` | 必需指针为空 |
| `CblStatus_StructSizeMismatch` | `struct_size` 小于库期望值 |
| `CblStatus_AbiVersionMismatch` | 主版本差异 |
| `CblStatus_CountOutOfRange` | 计数/下标超上限 |
| `CblStatus_BufferTooSmall` | 仲裁输出缓冲小于候选数 |
| `CblStatus_InvalidArgument` | 内核逐条校验标记为 `InvalidArgument`；`cbl_validate_snapshot` 读到版本/计数/段区间不自洽的快照 |
| `CblStatus_InternalError` | 内部错误 |

## 绑定示例

~~~csharp
[StructLayout(LayoutKind.Sequential)]
internal struct CblStepResult
{
    public UIntPtr struct_size;
    public CblCanonicalState State;
    public CblWorkingState Working;
    public CblVelocityVector EffectiveVelocity;
}

[DllImport("CBLKernel", CallingConvention = CallingConvention.Cdecl)]
internal static extern int cbl_step(ref CblStepInput input, ref CblStepResult result);
~~~

## 快照校验

内核读取快照时按**池容量**兜底：`ContactCount` 超出 `CblCollisionSnapshot` 的容量、或某 actor 的
`FirstContact + ContactCount` 越出池尾时，该段按空段处理（`GetActorContacts` 返回空视图、
`cbl_hash_snapshot` 跳过该段），不会越界读取。这是防御，不是校验：宿主应在提交快照前调用
`cbl_validate_snapshot` 并断言 `CblStatus_Ok`，否则"段被静默清空"会表现为接触丢失而不是配置错误。

## 布局规则

| 规则 | 实现 |
|---|---|
| 调用边界结构体首字段 | `size_t struct_size` |
| 嵌套镜像类型 | 尺寸由 `cbl_get_struct_size(kind)` 查询 |
| 枚举字段 | 固定宽度整数 |
| 快照 | `CblCollisionSnapshot` 与 `CollisionSnapshotT<64, 512>` 逐位一致，37,928 B |
| 版本 | ABI 0.3.0；主版本一致即可，次/补丁通过 `struct_size` 兼容 |
| 导出宏 | `CBL_API` 在共享库构建展开，静态库为空 |
| 错误传递 | 返回值；`cbl_arbitrate_ex` 通过 `FirstError` 给出细节 |

## ABI 范围

| 覆盖 | 位置 |
|---|---|
| 默认快照容量 | `CblCollisionSnapshot` |
| 调用边界信封 | `CblStep*` / `CblContactSolve*` / `CblArbitrationReport` |
| 状态与工位层 | `CblCanonicalState` / `CblWorkingState` |
| 内核内部类型 | C++ 头文件 `Cbl/Cbl.h` |
