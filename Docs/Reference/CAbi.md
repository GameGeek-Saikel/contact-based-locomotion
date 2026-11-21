# C ABI

The stable C binary interface for CBL.

## Files

| File | Purpose |
|---|---|
| `Cbl/Abi/CblAbi.h` | C11 header: POD mirrors, `CblStatus`, version and size self-description, `cbl_*` functions |
| `Cbl/Abi/CblAbi.cpp` | Validates `struct_size`, pointers, and counts; maps to kernel POD types; calls pure functions |
| `Test/Capi/cbl_abi_c_test.c` | C compiler smoke test |
| `Test/Capi/CblAbiTest.cpp` | Bitwise equality with C++, error-code matrix, symbol table |

## Startup checks

1. Call `cbl_check_abi_version(CBL_ABI_VERSION_CURRENT)` to check the major version.
2. Call `cbl_get_struct_size(kind)` for each mirror type you use and compare it with `sizeof`.
3. Run `cbl_step` with default input twice and confirm that `cbl_hash_state` returns the same value.

## Functions

| Group | Functions |
|---|---|
| Self-description | `cbl_get_abi_version`, `cbl_check_abi_version`, `cbl_get_struct_size` |
| Capacity | `cbl_snapshot_bytes`, `cbl_default_snapshot_bytes` |
| Time integration | `cbl_step`, `cbl_step_authorized`, `cbl_step_with_contacts` |
| Contacts | `cbl_solve_contacts`, `cbl_aggregate_support` |
| Authority | `cbl_arbitrate`, `cbl_arbitrate_ex` |
| Snapshot | `cbl_reset_snapshot`, `cbl_validate_snapshot`, `cbl_push_actor_contact` |
| Hashing | `cbl_hash_state`, `cbl_hash_snapshot` |

`CBL_ABI_FUNCTIONS(X)` is the single list of exported symbols. Add every new `cbl_*` function there. The symbol-table test and binding generators read this list.

## Status codes

| Code | Condition |
|---|---|
| `CblStatus_Ok` | Success |
| `CblStatus_NullArgument` | A required pointer is null |
| `CblStatus_StructSizeMismatch` | `struct_size` is smaller than the library expects |
| `CblStatus_AbiVersionMismatch` | Major versions differ |
| `CblStatus_CountOutOfRange` | A count or index exceeds its limit |
| `CblStatus_BufferTooSmall` | The arbitration output buffer is smaller than the candidate count |
| `CblStatus_InvalidArgument` | Kernel validation rejected the input; `cbl_validate_snapshot` found an inconsistent version, count, or segment range |
| `CblStatus_InternalError` | Internal failure |

## Binding example

```csharp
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
```

## Snapshot validation

When the kernel reads a snapshot, it bounds each actor segment by the pool capacity. If `ContactCount` exceeds the capacity of `CblCollisionSnapshot`, or an actor's `FirstContact + ContactCount` runs past the pool end, the kernel treats that segment as empty. `GetActorContacts` returns an empty view and `cbl_hash_snapshot` skips the segment; the kernel does not read out of bounds.

This is a defensive fallback, not validation. Call `cbl_validate_snapshot` before you submit a snapshot and assert `CblStatus_Ok`. Otherwise a malformed segment appears as lost contact instead of a configuration error.

## Layout rules

| Rule | Implementation |
|---|---|
| First field of a call-boundary struct | `size_t struct_size` |
| Nested mirror types | Query the size with `cbl_get_struct_size(kind)` |
| Enum fields | Fixed-width integers |
| Snapshot | `CblCollisionSnapshot` matches `CollisionSnapshotT<64, 512>` bit for bit: 37,928 B |
| Crowd snapshot | Per-character in crowd mode; the 64-actor/512-contact default is a world default, not a 100-character budget |
| PCMF boundary | `MotionQuery`/`MotionReport` are C++ backend types; the PCMF is not part of the stable C ABI until a C wrapper is added |
| Pose transport | Caller-owned fixed-capacity pose buffer; no cross-library pose handle |
| Version | ABI 0.3.0. The major version must match; minor and patch changes use `struct_size` |
| Export macro | `CBL_API` expands for shared builds and is empty for static builds |
| Error reporting | Return value; `cbl_arbitrate_ex` reports details through `FirstError` |

## ABI coverage

| Coverage | Type |
|---|---|
| Default snapshot capacity | `CblCollisionSnapshot` |
| Call-boundary envelopes | `CblStep*`, `CblContactSolve*`, `CblArbitrationReport` |
| State and working layers | `CblCanonicalState`, `CblWorkingState` |
| Kernel-internal types | C++ headers under `Cbl/Cbl.h` |

Type kinds are stable: `CblStructKind_Count` is a sentinel, and `cbl_get_struct_size` returns 0 for it.

Motion contract capacities, validation, and determinism scope are in [Motion contract](../Architecture/Contract.md). The C ABI remains the kernel step/contact/arbitrate/snapshot/hash surface; it does not imply that the PCMF backend is C-ABI-stable.
