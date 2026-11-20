# Research

External evidence and design reference for CBL. The notes compare published methods, engine behavior, and production practice. Conclusions are stated as design rules; equations, constants, and units keep the form used by the cited source.

| Document | Contents |
|---|---|
| [Motion matching and learned motion matching](motion-matching.md) | Database and features, search structures, environment-aware and long-horizon queries, learned networks |
| [Animation engineering](animation-engineering.md) | Code and data displacement, simulated bones, foot lock, inertialization, stairs, root motion authoring, engine timing |
| [AAA locomotion and motion matching](aaa-locomotion-and-mm.md) | Directional clip libraries, Lyra animation spec, foot sliding, asset licenses, clean-room boundaries |
| [Animation industry bugs](animation-industry-bugs.md) | Published Motion Matching failures, design scenario matrix, verification matrix |
| [Grounding and slopes](grounding-and-slopes.md) | Ground primitives, embed-then-lift, slope and stair contact |

## Conventions

- Engine-specific behavior names the engine and version where the source does.
- Feature dimensions, parameter names, and defaults are quoted from the cited implementation.
- A design conclusion describes a requirement. It does not report implementation status.
- These notes document borrowed techniques and external evidence. They are not CBL contributions; see [Borrowed components](../Reference/BorrowedComponents.md).
