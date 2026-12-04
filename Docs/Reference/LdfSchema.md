# Drive bank

The baked, read-only binary the kernel reads. The bank is produced from the two authoring documents: the project
config and the locomotion profile. It has no text, no asset names, and no pointers; every row is fixed-capacity and
byte-comparable.

## 1. What the bank contains

| Block | Content |
|---|---|
| Header | Magic, format tag, counts, content hash |
| Character | Mass, turn limits, and the ground-strength capability |
| Rows | One row per animation, part, and contact index: identifiers, timing, quantized impulse, curve samples, friction demand, limb channel |
| Media | Gravity, buoyancy, damping, static and kinetic friction per medium |
| Externals | Preset impulse, offset, onset, duration, curve samples |
| Policy | Stop speed, slip limit, step height, slope cosine, tick rate, steps per second |

A value that is not in the bank does not exist at run time. The kernel never parses TOML and never reads a name.

## 2. Layout

```text
Header
  Magic                  fixed 8 bytes, identifies a CBL drive bank
  Format                 fixed tag, the current layout
  RowCount               authored rows
  MediaCount             media rows
  ExternalCount          external presets
  ContentHash            hash of the payload, used by replay and validation
  Reserved               zero

Character
  MassGram               uint32, 1 g
  TurnLatAccelRaw        int32, 1/1024 m/s^2
  PivotYawRateRaw        int32, 1/65536 rad/s
  MaxForceBodyWeights    double, body-weight force ceiling; 0 disables
  ForceRiseSeconds       double, first-order loading time, s

Row[RowCount]
  AnimId                 uint32, nonzero, numeric
  PartId                 uint16, nonzero, numeric
  LimbChannel            uint8, 0..MaxLimbs-1
  ContactIndex           uint8, 0..MaxContactIndices-1
  StanceTicks            uint16, positive
  OnsetTicks             uint16, < StanceTicks
  ImpulseX               int32, 1/65536 kg m/s
  ImpulseY               int32, 1/65536 kg m/s
  ImpulseZ               int32, 1/65536 kg m/s; zero on a contact row
  CurveSamples[17]       int32, Q16 signed cumulative; sample i at s = i / 16
  FrictionQ16            uint32, Q16.16 demand
  Flags                  uint16, reserved for row diagnostics

Media[MediaCount]
  GravityMps2, Buoyancy, LinearDragPerSecond, QuadraticDragPerMeter
  MuStatic, MuKinetic

External[ExternalCount]
  ImpulseX/Y/Z, OffsetX/Y/Z
  OnsetTicks, DurationTicks
  CurveSamples[17]
  Flags

Policy
  StopSpeed, SlipLimit, MaxStepHeight, MaxSlopeCos
  TickRate, StepsPerSecond
```

The current format tag is 2. The fields are stored in a fixed order with explicit padding; the loader validates the
sizes before reading. The exact byte offsets are frozen by static assertions in the implementation.

## 3. Row identity and order

A row is identified by `(AnimId, LimbChannel, ContactIndex)`. The bank is sorted by that key, then by `PartId`. The
resolver binary-searches the key; a missing row contributes zero and is not an error, because an animation need not
carry every limb or contact index.

`AnimId` and `PartId` are numeric. The bake assigns them from the binding in a deterministic order; the mapping from
the authoring name to the numeric id is a bake artifact and never enters the kernel. Two animations may share a numeric
part id only if the binding maps them to the same part and limb channel.

## 4. Curve samples

The authored shape is sampled at bake time into `CurveSamples[0..16]`:

```text
sample[i] = round(Q16 * G(i / 16))       i = 0..16
```

`G` is the signed cumulative from [Locomotion profile](../Reference/LocomotionProfile.md). `sample[0] = 0`;
`sample[16]` is the row's net share, in `(0, 65536]`. The curve may rise above `sample[16]` and fall back, and it
may end on a plateau: the runtime delivers the signed delta between adjacent samples, so the final sample does not have
to be the maximum. The runtime interpolates between samples:

```text
x = s * 16
i = floor(x)
f = x - i
G(s) = sample[i] + round(f * (sample[i+1] - sample[i]))
```

The last tick of a plant takes the remaining net, so the sampled curve cannot drift the total. The sampling step is a
bake decision, not a runtime knob; it is frozen by the format tag.

## 5. Bake validation

The bake rejects the bank when:

- the header magic or format tag is wrong, or the payload length does not match the counts;
- a count exceeds its capacity;
- a row identifier is zero, a limb channel is out of range, or a contact index exceeds `MaxContactIndices`;
- a stance tick is zero, or the onset is not strictly below it;
- an impulse component is non-finite or the up component is nonzero on a contact row;
- a curve sample lies outside `[-1, 1]`, `sample[0] != 0`, or `sample[16] <= 0`;
- a friction demand is zero or not finite;
- the character mass or turn limits are invalid, or `max_force_bw` / `force_rise_time` is negative or non-finite;
- a media or policy value is out of range;
- two rows share a key;
- the content hash does not match.

A bank that fails validation is rejected as a whole. There is no partial load and no silent truncation.

## 6. Runtime use

The kernel reads the bank once at assembly. Per tick it reads the committed `DriveDirective` and looks up the active
rows. It never mutates the bank and never allocates. The bank's content hash is recorded in the replay bundle, so a
replay can prove it used the same rows.

## 7. Capacities

| Constant | Value |
|---|---|
| `MaxDriveRows` | 256 |
| `MaxDriveLimbs` | 8 |
| `MaxContactIndices` | 4 |
| `MaxDriveMedia` | 8 |
| `MaxDriveExternals` | 8 |
| `MaxCurveIntervals` | 16 |

A count above capacity is a bake error, not a clamp.

## Related documents

- [Locomotion profile](LocomotionProfile.md): the authored rows.
- [Project config](ProjectConfig.md): the character, world, and animation/part binding.
- [Drive model](../Architecture/DriveModel.md): the row resolution and the plant.
- [Motion contract](../Architecture/Contract.md): the directive that addresses the bank.
