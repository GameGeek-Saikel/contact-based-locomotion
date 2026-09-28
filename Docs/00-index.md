# 文档索引

> **适用范围**：CBL 仓库全部文档的入口与阅读路线。
> **权威性**：说明性——只负责指路，不含任何规范条款；条款一律以 [CBL架构实现规范.md](../CBL架构实现规范.md) 为准。
> **状态**：与当前文档集同步；M0 已完成，M1–M4 见 [Roadmap.md](Roadmap.md)。
> **最后核对**：以工作树为准（对照目录与文件）。
> **相关文档**：术语与缩写见 [Glossary.md](Glossary.md)；规范见 [CBL架构实现规范.md](../CBL架构实现规范.md)。
> **维护约定**：新增文档必须登记到本文件的三张表里；删改文档时同步更新指向它的链接。

## 1. 阅读顺序

按身份选路线，不必通读：

1. **第一次接触本项目**：[../README.zh-CN.md](../README.zh-CN.md) 或 [../README.md](../README.md)（五分钟上手；中文 / English）→ [CBL架构实现规范.md](../CBL架构实现规范.md) §1–§5（为什么这样分层）。
2. **要写内核代码**：规范 §6–§12 → [KernelArchitecture.md](KernelArchitecture.md)（模块与依赖）→ [NumericModel.md](NumericModel.md)（数值口径）→ [Testing.md](Testing.md)（怎么验）。
3. **要接宿主（Unity / Unreal / Godot / 自研）**：[HostIntegration.md](HostIntegration.md) → [CAbi.md](CAbi.md)（走 C ABI 时）→ [EcsContract.md](EcsContract.md)（接 ECS 时）。
4. **要查一个数字或一条规则的出处**：[Glossary.md](Glossary.md) 查术语 → 规范正文查条款 → [ImplementationNotes.md](ImplementationNotes.md) 查「规范没说、实现已定」的留痕。

## 2. 文档的权威级别

| 级别 | 含义 | 文档 |
|---|---|---|
| 规范性 | 唯一规范：条款冲突时以它为准 | [CBL架构实现规范.md](../CBL架构实现规范.md) |
| 约束性 | 对特定范围有强制力（术语、依赖白名单、ABI 契约、ECS 契约） | [Glossary.md](Glossary.md)、[Dependencies.md](Dependencies.md)、[CAbi.md](CAbi.md)、[EcsContract.md](EcsContract.md) |
| 说明性 | 解释现状、方法与边界，可随实现更新 | [00-index.md](00-index.md)、[KernelArchitecture.md](KernelArchitecture.md)、[NumericModel.md](NumericModel.md)、[HostIntegration.md](HostIntegration.md)、[Testing.md](Testing.md)、[BuildGates.md](BuildGates.md)、[PerformanceBudget.md](PerformanceBudget.md) |
| 记录性 | 只记录已经发生的事实与决定，不回改历史 | [ImplementationNotes.md](ImplementationNotes.md) |
| 参考性 | 只作外部参照，不产生本项目条款 | [Research/IndustryPractice.md](Research/IndustryPractice.md) |
| 计划性 | 未完成事项的唯一清单，不含已实现内容 | [Roadmap.md](Roadmap.md) |

## 3. 我想做 X → 读 Y

| 我想…… | 读 |
|---|---|
| 知道某条规则为什么这么定 | [CBL架构实现规范.md](../CBL架构实现规范.md) §1–§5 |
| 查一个字段、量子或默认值 | 规范 §15、附录 A |
| 查某个术语或缩写 | [Glossary.md](Glossary.md) |
| 知道内核有哪些模块、谁依赖谁 | [KernelArchitecture.md](KernelArchitecture.md)、规范 §16.2–§16.3 |
| 搞清楚量化误差与定点承诺 | [NumericModel.md](NumericModel.md) |
| 把内核接进自己的引擎 | [HostIntegration.md](HostIntegration.md) |
| 从 C# / GDScript / Rust 调用内核 | [CAbi.md](CAbi.md) |
| 接自己的 ECS 与调度器 | [EcsContract.md](EcsContract.md)、规范 §16.5 |
| 新增一个第三方依赖 | [Dependencies.md](Dependencies.md) |
| 跑测试、看套件与实测 | [Testing.md](Testing.md) |
| 跑 clang 门禁 / 格式化 / 消毒器 | [BuildGates.md](BuildGates.md) |
| 知道「规范沉默时实现怎么做的」 | [ImplementationNotes.md](ImplementationNotes.md) |
| 领一件事做 / 查未决问题 | [Roadmap.md](Roadmap.md) |
| 看动画层预算与测量方法 | [PerformanceBudget.md](PerformanceBudget.md) |
| 找业界做法的出处 | [Research/IndustryPractice.md](Research/IndustryPractice.md) |

## 4. 文档之间的引用约定

- 术语第一次出现在任一文档时写全称，之后可用简称；全称与简称以 [Glossary.md](Glossary.md) 为准。
- 会漂移的数字（用例数、基准耗时）不写死在文档里：用例数以 `ctest -N` 的输出与 CI 的门禁断言为准，
  实测数字写在 [Testing.md](Testing.md)；预算数字只在规范 §14，其它文档一律引用，不复制数值。
- 未完成事项只写在 [Roadmap.md](Roadmap.md)；已固化的实现选择只写在 [ImplementationNotes.md](ImplementationNotes.md)。
