<h1 align="center">Contact-Based Locomotion (CBL)</h1>

<p align="center">
  <strong>English</strong>
  &nbsp;·&nbsp;
  <a href="./README.zh-CN.md">简体中文</a>
</p>

CBL is an engine-agnostic locomotion core for 3D games, built on one explicit
pipeline: **state → intent → impulse → contact gating → integration**.
Displacement authority is a first-class object with explicit grant, revoke and
stack operations; every frame's linear momentum ownership, angular momentum
ownership, thrust authority and budget ownership is read from an
`AuthorityGrant`.

## Documentation

| Document | Contents |
|---|---|
| [`CBL架构实现规范.md`](./CBL架构实现规范.md) | Full specification: layering, data structures, algorithms, timing, budgets, acceptance criteria |

## Status

This repository is being bootstrapped. The specification is complete; the C++
implementation has not started.

| Phase | Deliverable | State |
|---|---|---|
| M0 | `core/` kernel + engine-free test bench | Not started |
| M1 | Host integration (single backend) | Not started |
| M2 | Animation interface + foot-slide CI metric | Not started |
| M3 | Non-humanoid vertical slice (hexapod) | Not started |
| M4 | LDF schema + bake/edit tooling | Not started |

## License

[MIT](./LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
