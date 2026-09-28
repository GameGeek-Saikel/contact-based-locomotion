# 依赖与复用

> **适用范围**：`Cbl/`（内核）及其测试允许使用的第三方与自研点登记。
> **权威性**：约束性——依赖白名单由配置期静态检查强制执行，违反即配置失败。
> **状态**：白名单当前只有 CNL 与 xxHash 两项，均在配置期拉取；变更流程见 §5。
> **最后核对**：2026-09-29，对照 `CMake/CBLDependencies.cmake` 与 `CMake/CheckKernelConstraints.cmake`。
> **相关文档**：内核依赖方向 [KernelArchitecture.md](KernelArchitecture.md)。
> **维护约定**：新增依赖必须先改本文第 1 节并通过检查，否则构建会被拒绝；偏离计划的选择记入 [ImplementationNotes.md](ImplementationNotes.md)。

**复用顺序**：C++20 标准库 → 经认证的第三方库 → 参考实现（不能直接依赖则按算法重写并注明出处）→ 自研（必须登记理由）。

## 1. 依赖白名单

| 依赖 | 用途 | 版本 / 提交 | 许可 | 形式 |
|---|---|---|---|---|
| C++ 标准库 | 有理数（`std::ratio`）、位运算（`<bit>`）、`std::gcd`、`std::numeric_limits` | C++20 | — | 编译器自带 |
| CNL（Compositional Numeric Library） | 定标整数与量化算术 | 提交 `7b6172f3d657` | Boost Software License 1.0 | 头文件库，配置期拉取（`GIT_TAG` 钉到提交） |
| xxHash | 稳定状态哈希（XXH64） | `v0.8.4` | BSD-2-Clause | 单头文件 + `xxh3.h`，配置期拉取 |

**为什么配置期拉取**：仓库只保留本项目自己的代码，不复制上游源码。上游源码一律在配置期由
`FetchContent` 拉取、版本以 tag 或 commit 钉死；升级只需改 `CMakeLists.txt` 里的地址与版本，
不会出现「入库副本与上游悄悄分叉」。白名单由 `cbl_add_kernel_constraint_check` 在配置期校验：
内核目标一旦链接白名单之外的库就直接报错。

**禁止源码入库**：任何第三方源码都不得复制进仓库，`ThirdParty/` 这类目录不允许重建。需要第三方
代码时只有一种做法——声明依赖（仓库地址 + 钉死的版本），由构建系统在**构建树**里拉取。即便是
本项目自己生成的代码（如 glad 的 OpenGL 加载器）也遵循同一条规矩：生成命令记录在
`Demo/CMakeLists.txt`，产物只出现在构建树。

### 1.1 Demo 与测试的第三方

内核白名单之外，Demo 与测试还会用到下列组件。它们只编译进 Demo 或测试目标，不进内核；内核目标
链接它们会被 `cbl_add_kernel_constraint_check` 拒绝。上游源码同样一律在配置期拉取，仓库不保存。

| 组件 | 版本 | 许可 | 用途 |
|---|---|---|---|
| [SDL 3](https://github.com/libsdl-org/SDL) | `release-3.4.16` | Zlib | 窗口、输入、OpenGL 上下文 |
| [glm](https://github.com/g-truc/glm) | `1.0.3` | MIT | 向量、矩阵、四元数 |
| [cgltf](https://github.com/jkuhlmann/cgltf) | `v1.15` | MIT | glTF 2.0 解析 |
| [stb](https://github.com/nothings/stb) | `2c980bb` | MIT / Unlicense（双许可） | PNG 写出（`stb_image_write`） |
| [glad](https://github.com/Dav1dde/glad) | `v0.1.36`（生成器） | MIT（生成器与产物）+ Apache-2.0（Khronos 规范内容） | OpenGL 入口点加载 |
| [Dear ImGui](https://github.com/ocornut/imgui) | `v1.92.9b` | MIT | 调试 HUD |
| [GoogleTest](https://github.com/google/googletest) | `v1.18.0` | BSD-3-Clause | 单元测试，不进产物 |
| [Universal Animation Library](https://quaternius.com) | — | CC0 1.0 | 角色模型与 43 条动画，随仓库分发于 `Demo/Assets/` |

**全部为宽松许可**（MIT / BSD / Zlib / Boost 1.0 / Apache-2.0 / CC0），没有 copyleft（GPL / LGPL /
AGPL / SSPL），不会要求本项目以相同许可开源自身代码。保留声明的方式有两条：

- **内核侧**：安装树随 CNL 与 xxHash 的许可文件一并分发，见 `CMake/CBLDependencies.cmake`；
- **发布二进制时**：任何包含上述代码的产物（例如静态链接了 SDL3 / glm / cgltf / stb / glad / ImGui 的
  `CBLDemo.exe`）都必须随附对应的版权声明与许可文本。本仓库只分发本项目源码与 CC0 资产。

## 2. 标准化替代（已落实）

| 需求 | 采用 | 替代掉的自研 |
|---|---|---|
| 有理数步长 | `std::ratio`（20/60/64/128 tps，ticks per second，状态提交率）+ `std::gcd` 约分 | 自写有理数算术 |
| 定标整数、舍入、饱和 | CNL `scaled_integer` | 自写 `MulDiv`、饱和加减、乘积移位 |
| 位扫描 / 字节序 | 尚未使用 `<bit>`（当前实现用显式小端字节循环） | — |
| 稳定哈希 | xxHash XXH64 | 自写 FNV-1a |
| 测试框架 | GoogleTest（仓库既有） | — |

## 3. 自研点登记（必须给出理由）

| 自研点 | 为什么不能复用 | 缓解 |
|---|---|---|
| 规范化状态的字段划分与量子（位置 int64、速率 int32、方向 Q0.15） | 没有库定义「速率与方向分离」的状态表示；这是规范 §6.2 的约定 | 量子取自规范附录 A；`static_assert` 冻结 48 字节布局；黄金向量回归锁 |
| 误差反馈残差（工位层残差回灌） | 库提供算术，不提供积分策略；噪声整形是算法而不是库 | 结构极简（位置 3 + 速度 3 个残差），配死区与偏差测试 |
| 状态哈希的字段序与折叠方式 | 哈希库给算法不给契约 | 显式字段序 + 小端（格式版本号尚未引入） |
| 回放帧格式 | 无通用标准（Quake demo、Factorio replay 均为私有格式） | 24 字节定长帧、显式小端、字节往返测试 |
| 整数方向归一化（整数平方根 + 整数舍入） | 库（含 CNL）未提供「方向归一化」；浮点实现会破坏定点路径的逐位可复现性 | 全程整数，测试断言模长误差 ≤ 2 个量子 |
| 定点工位层算术基本操作（`MulDivRound` / `MulShiftRound` / `ShiftRightRound` / `ShiftRightFloor` / `IntegerSqrt` / `FromScaledDouble`） | CNL 的 128 位类型建立在 `__int128` 上（MSVC 没有该扩展），而内核的刻度选择（位置与速度都是 2^-24）让所有中间量在 64 位内闭合，无需宽整数 | 语义与 `Cbl/Math/Quantization.h` 一致（舍入到最近、远离零、溢出饱和），逐条单测覆盖 |

**算法参考的许可边界**：Quake 3 / Source 的碰撞滑动实现是 GPL 或私有许可，
**只能参考算法、不能抄代码**。需要直接依赖时优先 Jolt Physics（MIT）。

## 4. 已记录的偏离

- **工位层不用 CNL 弹性类型**：`elastic_scaled_integer` 从状态量子放大到更细刻度时会自动扩位，
  「63 位工位 + 12 位刻度」得到 75 位需求并触发 CNL 的 `set_digits` 静态断言。改用显式定标的
  `scaled_integer<int64_t, power<-24>>`（位置与速度同为 2^-24）；保护位来自刻度差而非弹性位数
  （位置 12 位、速度 8 位）。理由与影响见 [ImplementationNotes.md](ImplementationNotes.md)。
- **定点路径跨平台比对已在 CI**：`GoldenVector.ScriptedHashesAreStable` 在 ubuntu / windows / macos
  上比对同一硬编码哈希，因此「跨平台逐位一致」不再是仅靠构造论证的承诺。

## 5. 变更流程与依赖缺陷政策

1. **新增依赖**：先在本文件第 1 节登记（用途、版本、许可、形式），再改 `CMake/CBLDependencies.cmake`；
   配置期检查会拒绝白名单之外的目标。
2. **复现缺陷**：把失败用例缩到最小，写进 `Test/` 或临时探针。
3. **记录缺陷**：在本文件追加一条「依赖缺陷」记录（库名、版本、现象、复现、结论）。
4. **处置缺陷**：优先升级到已修复版本；否则打局部补丁并固定版本；只有在无法修补且无替代实现时才自研，并写明理由。
5. **复核**：任何处置都要重新跑静态约束检查与全部内核测试，见 [Testing.md](Testing.md)。
