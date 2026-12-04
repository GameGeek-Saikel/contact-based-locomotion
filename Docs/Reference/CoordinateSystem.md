# Coordinate system

The project frame is **L**: left-handed, `+X` forward, `+Y` right, `+Z` up. Gravity is `-Z`.
A yaw of 0 faces `+X`; a positive yaw turns toward `+Y` (right).

| Quantity | Value |
|---|---|
| Forward | `(1, 0, 0)` |
| Right | `(0, 1, 0)` |
| Up | `(0, 0, 1)` |
| Yaw axis | `+Z` |
| Gravity | `(0, 0, -g)` |

At yaw `t`: forward `(cos t, sin t, 0)`, right `(-sin t, cos t, 0)`.

## Cross products

L is left-handed, so the algebraic cross product and the physical cross product differ by a sign.

- A cross product used as a **physical axial quantity** (torque, angular momentum, angular velocity)
  uses the left-hand rule, `a x b = (a_z b_y - a_y b_z, a_x b_z - a_z b_x, a_y b_x - a_x b_y)`.
  In an L chart this is the physical result; it is the negative of the standard formula.
- A cross product used to build an **algebraic rotation axis** (shortest-arc from-to rotation, basis
  construction) keeps the standard formula, because the quaternion and matrix algebra act on the
  chart coordinates.
- Semantic axes are never derived by a bare cross. Use forward, right, and up from the yaw functions.

## Hosts

| Host | Host up | Host handedness | Kernel map |
|---|---|---|---|
| Unreal | `+Z` | left | identity, 1 uu = 1 cm |
| Unity | `+Y` | left | `(kernel X, Y, Z) = (host Z, host X, host Y)` |
| Godot | `+Y` | right | `(kernel X, Y, Z) = (-host Z, host X, host Y)` |
| Kernel | `+Z` | left | identity |

The host conventions live in `Cbl/Core/Contacts/HostConvention.h`; the kernel map is validated at
load time through `ValidateConvention`.

## Rendering

OpenGL clip space is right-handed. The view basis for an L world is

```
right = normalize(up x forward)
up    = normalize(forward x right)
z     = -forward
```

and the model import mirrors glTF's Y-up frame into L. The mirrored import and the mirrored view
compose to an orientation-preserving transform, so triangle winding and back-face culling are
unchanged.

## Status

The host-convention tables, the coupling rotation, the equilibrium torque, the PCMF model axes
(reference skeleton, planner, solve, aim), the animation bridge, the host model offsets, the PCML
body loop, the Z-up camera, the pure-physics lab, the UAL retarget, and the fused/PCMF renderer
(Z-up camera, L scene mesh, L avatar model matrix) are L. The fused, physics, and animation layers
render and simulate in L.

The borrowed animation runtime (`Demo/Reference/Animation`) is kept as an **asset-space island**:
glTF clips, the skinned player, and the internal MotionQuery/MotionReport stay Y-up, and the bridge
converts them to the L project world. Converting the runtime internals to L would be a semantic
rewrite of the borrowed library (a reflection, not a rotation) and is deliberately out of scope.
The internal reference runtime therefore remains Y-up end to end.

The coordinate work is complete within that scope: the suite has no coordinate-caused failures.
The visual check produced two last fixes. The infinite terrain trail built its slope and stairs
along the old +Y forward; they now run along +X with upward winding, and the PCML test checks
`z = tan(30) * x`. The course mesh needed its own axis map: its zones run along Demo +X, so the
render transform is `(x, z, y)` for the course and `(-z, x, y)` for the infinite scene. With that,
the fused course puts its stairs and ramp on the L forward axis. The debug overlays had the same
leftover: anchor lines, contact-force arrows, the aim arrow, and foothold markers were still built
on the old Y vertical; they now use +Z.

Three drive-quality probes remain in [known failures](../Testing/KnownFailures.md); they predate
the coordinate migration and are the next work item.
