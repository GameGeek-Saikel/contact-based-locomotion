# Glossary

| Term | Meaning |
|---|---|
| Bank | The baked `Drive::Bank`; character, rows, media, externals, and policy |
| Contact index | The per-part contact segment within one animation |
| Directive | The committed block that names active animations, weights, indices, and release ticks |
| Drive row | One signed contact impulse for one animation, limb, and contact index |
| Enable tick | The first tick whose plant clock reaches the onset |
| Grounding | The host stage that anchors feet, writes body height, and solves the legs |
| Host | The engine or demo that supplies geometry, probes, clip pose, and rendering |
| Impulse shortfall | Authored net minus delivered net at a plant close |
| LDF | The legacy name for the drive bank document; current code uses `Drive::Bank` |
| Limb channel | The kernel index of a limb, 0..7; the demo uses 0 (left) and 1 (right) |
| Onset | The delay after the first loaded tick before delivery starts |
| Plant | One continuous confirmation of one limb's contact, with one clock and one window |
| PCMF | Physics-coupled motion field; pose, phase, plan, and proposed directive |
| Pure physics | The supported demo layer: one clip, kernel body, host grounding |
| Resolved row | The per-limb blend of the active rows for one contact index |
| Shape | The signed cumulative curve over the delivery window |
| Transmission | Delivered net over authored net for one plant |
| Transition brake | The kernel's one-gravity deceleration on no input or a direction change |
| PCMF backend | The pose solver used by the fused and animation layers |
| Studio | The CBL Parameter Studio in `Tools` |
| Support duty | The fraction of an action's cycle with at least one loaded plant |
| Work quantum | 1/1024 J; the resolution of the energy ledger |
