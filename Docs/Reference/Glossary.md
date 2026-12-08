# Glossary

| Term | Meaning |
|---|---|
| Bank | The baked `Drive::Bank`: character, rows, media, externals, and policy |
| Contact index | The per-part contact segment within one animation |
| Directive | The committed block that names active animations, weights, indices, and release ticks |
| Drive row | One signed contact impulse for one animation, limb, and contact index |
| Enable tick | The first tick whose plant clock reaches the onset |
| Foothold | The planned surface point and normal for the next stance |
| Grounding | The host stage that anchors feet, writes body height, and solves the legs |
| Host | The engine or demo that supplies geometry, probes, clip pose, and rendering |
| Impulse shortfall | Authored net minus delivered net at a plant close |
| Knee plane | The plane through hip, knee, and ankle; its rotation about the hip--ankle axis is the swivel angle |
| Limb channel | The kernel index of a limb, 0..7; the demo uses 0 (left) and 1 (right) |
| Macro plane | The continuous nosing plane used for the pelvis on a fast stair gait |
| Onset | The delay after the first loaded tick before delivery starts |
| Plant | One continuous confirmation of one limb's contact, with one clock and one window |
| PCMF | Physics-coupled motion field; pose, phase, plan, and proposed directive |
| Pole | An authored knee-side hint used to choose the knee plane |
| Pure physics | The supported demo layer: one clip, kernel body, host grounding |
| Resolved row | The per-limb blend of the active rows for one contact index |
| Shape | The signed cumulative curve over the delivery window |
| Support plane | The surface a planted or landing foot rests on |
| Swivel angle | The rotation of the knee plane about the hip--ankle axis |
| Transmission | Delivered net over authored net for one plant |
| Transition brake | The kernel's one-gravity deceleration on no input or a direction change |
| Studio | The CBL Parameter Studio in `Tools` |
| Support duty | The fraction of an action's cycle with at least one loaded plant |
| Work quantum | 1/1024 J; the resolution of the energy ledger |
