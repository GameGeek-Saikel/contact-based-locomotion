# C ABI

The C surface for hosts that do not compile C++: the baked bank, the committed directive, the plant blob, and one drive
step. The bank, plant set, drive memory, and facing state are opaque fixed-size blobs; the directive, loads, intent, and
result summary are explicit. The ABI is matched by struct size, not by a compatibility shim.

## 1. Types

| Type | Role |
|---|---|
| `CblDriveDirective` | The committed active IDs, Q16 weights, contact indices, release ticks, plan window |
| `CblDriveLoad` | One per-limb normal load and friction pair |
| `CblDriveIntent` | Direction, facing, magnitude, turn, ground normal, support duty, external impulse, delta, tick |
| `CblDriveCoreInput` | Canonical state, fixed working state, bank bytes, directive, plant blob, memory blob, facing blob, loads, intent |
| `CblDriveCoreResult` | State, working, applied directive, plant blob, memory, facing, support force, per-limb summary, ledger, flags |
| `CblDriveClose` | One plant close: limb, flags, plant id, undelivered impulse, transmission |
| `CblFixedWorkingState` | The 96-byte 1/2^24 working layer |
| `CblDriveLimbSummary` | Plant id, contact index, clock, remaining and delivered impulse, load, traction, lambda, transmission |
| `CblDriveLedger` | Twelve work rows and the closure flags |

The bank is opaque: `cbl_drive_bank_bytes()` returns its byte size, and a host passes the baked bytes; it includes the
character strength block (`max_force_bw`, `force_rise_time`). The plant set, drive memory, and facing state are fixed-size
byte blobs sized by `CBL_DRIVE_PLANT_SET_BYTES`, `CBL_DRIVE_MEMORY_BYTES`, and `CBL_DRIVE_FACING_BYTES`. The host owns
all of them. `CblDriveIntent.SupportDuty` is the action's loaded-stance fraction; zero disables the strength support.
The memory blob carries the ramped support force across ticks.

`CblDriveCoreResult.CloseCount` and `Closes[]` report the plants that closed this tick, including the
`ImpulseShort` / `WindupMiss` flags and the undelivered impulse. `PlantFlags` is the aggregate close mask.

## 2. Entry points

```c
uint32_t cbl_drive_bank_bytes(void);
CblStatus cbl_drive_bank_validate(const void* bank, uint32_t size);

uint32_t cbl_drive_plant_set_bytes(void);
CblStatus cbl_drive_plant_set_init(void* plants, uint32_t size, uint32_t limb_count);

CblStatus cbl_drive_step(const CblDriveCoreInput* input, CblDriveCoreResult* output);
```

`cbl_drive_step` is the only body writer. It reads the baked bank, the committed directive, the load, and the
per-tick intent; it returns the new state, the plant blob, the drive memory, the facing blob, the per-limb summary, and
the work ledger. It never reads a clip name, never parses text, and never allocates.

The host sets `StructSize` on both blocks before the first call. The input `StructSize` must be at least
`sizeof(CblDriveCoreInput)`; the output `StructSize` must be at least `sizeof(CblDriveCoreResult)`. The bank pointer
must reference at least `cbl_drive_bank_bytes()` bytes.

## 3. Status codes

| Code | Meaning |
|---|---|
| `CblStatus_Ok` | The call completed |
| `CblStatus_NullArgument` | A required pointer is null |
| `CblStatus_StructSizeMismatch` | A caller block is smaller than the compiled layout |
| `CblStatus_CountOutOfRange` | A limb count exceeds `CBL_DRIVE_MAX_LIMBS` |
| `CblStatus_BufferTooSmall` | A bank or plant buffer is too small |
| `CblStatus_InvalidArgument` | The bank, directive, state, or input fails validation |
| `CblStatus_InternalError` | Reserved for a failed internal invariant |

A failing call leaves the body unchanged. A closure mismatch is a result flag, not a failed call: the step returns
`CblStatus_Ok` and sets the flag in `CblDriveLedger.Flags` and `CblDriveCoreResult.Flags`.

## 4. Layout rules

- Every explicit struct has a fixed size; the opaque blobs are at least the compiled kernel type and are checked at
  compile time.
- The bank bytes are the baked `DriveBank`; a host obtains them from the bake tool, not by hand-authoring fields.
- A reserved field is zero on write and ignored on read.
- The in-memory blocks use the host byte order; they are not a wire format. A wire format is a separate concern.
- The plant, memory, and facing blobs must be carried from one call to the next. Losing them resets the plants and the
  transition brake memory.

## 5. Error handling

The ABI is `noexcept` and never throws. A non-finite input fails closed through the kernel with `InvalidInput`; the
C call returns `CblStatus_InvalidArgument`. An invalid directive fails before the step and leaves the body unchanged. A
bank that fails validation is rejected before the step; the first tick does not run with a partial bank.

## 6. What the ABI does not expose

The ABI does not expose the PCMF, the pose, the animation database, or the coupling scheduler. Those are C++ layers.
Input merging and collision evidence remain host duties; the host passes the merged intent and the per-limb load to
`cbl_drive_step`.

## Related documents

- [Drive bank](LdfSchema.md): the bank the ABI carries.
- [Motion contract](../Architecture/Contract.md): the directive and the plant.
- [Host integration](HostIntegration.md): the host loop.
- [Kernel architecture](KernelArchitecture.md): the modules behind the ABI.
