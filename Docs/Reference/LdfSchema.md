# LDF schema

The Locomotion Description Format describes locomotion patterns, turns, impulse profiles, and media responses.

## Layers

| Stage | Carrier | Format | Owner |
|---|---|---|---|
| Authoring | LDF source file | JSON | Host tools |
| Bake | Baked table | Binary block | `WriteLdfDocument` |
| Runtime | Read-only table | Host memory layout | Host |

## Data model

`LdfDocument` is a POD type. Field order follows the declaration:

| Field | Type | Unit | Content |
|---|---|---|---|
| `SchemaVersion` | `uint16` | - | Equal to `LdfSchemaVersion` |
| `Reserved0` | `uint16` | - | Reserved |
| `PatternCount` | `uint32` | - | Pattern count |
| `TurnCount` | `uint32` | - | Turn count |
| `ProfileCount` | `uint32` | - | Impulse profile count |
| `MediumCount` | `uint32` | - | Medium count |
| `MassKilograms` | `double` | kg | Character mass for traction validation |
| `ThrustSumNewtons` | `double` | N | `sum(F_max)` over all force points; 0 means derive the sum from the patterns |
| `Turns[]` | `TurnConstraint` | - | Turn curve `a(v) = A0 + A1*v + A2*v^2` |
| `Profiles[]` | `ImpulseProfile` | - | Impulse profiles |
| `Patterns[]` | `LocomotionPattern` | - | Locomotion patterns |
| `Media[]` | `MediumResponse` | - | Media responses |
| `Reserved1` | `uint32` | - | Reserved |

Capacity: `MaxLdfPatterns = 8`, `MaxLdfTurns = 8`, `MaxLdfProfiles = 16`, `MaxLdfMedia = 8`. A count above capacity is a load error, not a silent truncation.

## Sub-schemas

The binary block above is the container; the authored sub-schemas are:

| Sub-schema | Fields |
|---|---|
| `LocomotionPattern` | regime, balance/posture/angular freedom, target speed, force/power envelope, traction, contact gate, support policy, pattern id |
| `TurnConstraint` | `A0/A1/A2`, pivot acceleration/speed, yaw-rate cap |
| `ImpulseProfile` | force cap, charge, hold, target speed, release, budget owner, phase mask |
| `MediumResponse` | gravity, buoyancy, drag, friction, resistance |
| `Gait` | phase offsets, duty, stride, support polygon, contact pattern |
| `ForceSite` | limb, force, direction, windup, follow-through, brake, slip limit |
| `Style` | stride, clearance, pelvis, arm swing, torso lean, style anchors |

Per-limb force sites are LDF data, not host tuning. The PCMF field asset (basis/coefficients/anchors/coverage/checksum) is specified in [Field asset](../Architecture/FieldAsset.md); the container above does not store the field asset.

## Validation

`ValidateLdfDocument` checks in order: version, the four capacities, each pattern, each medium, then each impulse profile. It returns the first failing flag and its index.

| Check | Flag |
|---|---|
| Version | `VersionMismatch` |
| Pattern count | `PatternCountOutOfRange` |
| Turn count | `TurnCountOutOfRange` |
| Profile count | `ProfileCountOutOfRange` |
| Medium count | `MediumCountOutOfRange` |
| Pattern traction | `PatternInvalid` |
| Medium parameters are finite and non-negative | `MediumInvalid` |
| Impulse profile parameters are finite and non-negative | `ProfileInvalid` |

## Binary block

The header is 32 bytes, little-endian:

| Offset | Length | Content |
|---|---|---|
| 0 | 8 | Magic `CBLDF1` followed by two zero bytes |
| 8 | 2 | `SchemaVersion` |
| 10 | 2 | Reserved |
| 12 | 4 | Payload size in bytes |
| 16 | 8 | XXH64 of the payload, seed 0 |
| 24 | 8 | Reserved |
| 32 | - | `LdfDocument` bytes |

`WriteLdfDocument` runs load-time validation before writing. `ReadLdfDocument` checks the magic, version, payload size, and XXH64, then runs load-time validation again.

## Version rules

1. `LdfSchemaVersion` is the only schema version. The header and the document each carry it, and both values must match.
2. The reader accepts the layout for its version.
3. A breaking change increments the version. Host tools migrate the source and bake it again.
4. Optional fields may be added within a version when existing values keep their meaning. Reserved fields carry extensions.
5. On a version mismatch, the host uses the previous baked block or its built-in default table.
