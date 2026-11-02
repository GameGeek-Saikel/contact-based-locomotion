# 依赖

Cbl 的第三方白名单与复用规则。

## 内核白名单

| 依赖 | 用途 | 版本 | 许可 | 形式 |
|---|---|---|---|---|
| C++ 标准库 | `std::ratio`、`<bit>`、`std::gcd`、`numeric_limits` | C++20 | 编译器 | 头文件 |
| CNL | 定标整数与量化算术 | `7b6172f3d657` | Boost 1.0 | 头文件库，配置期拉取 |
| xxHash | XXH64 状态哈希 | `v0.8.4` | BSD-2-Clause | 单头文件，配置期拉取 |

依赖声明：仓库记录地址与钉死版本，`FetchContent` 在构建树拉取源码。配置期检查 `cbl_add_kernel_constraint_check` 校验内核链接闭包。

## Demo 与测试依赖

| 组件 | 版本 | 许可 | 用途 |
|---|---|---|---|
| SDL3 | `release-3.4.16` | Zlib | 窗口、输入、OpenGL 上下文 |
| glm | `1.0.3` | MIT | 向量/矩阵/四元数 |
| cgltf | `v1.15` | MIT | glTF 2.0 |
| stb | `2c980bb` | MIT / Unlicense | PNG 写出 |
| glad | `v0.1.36` | MIT / Apache-2.0 | OpenGL 加载器生成 |
| Dear ImGui | `v1.92.9b` | MIT | 调试 HUD |
| GoogleTest | `v1.18.0` | BSD-3-Clause | 单元测试 |
| Universal Animation Library | — | CC0 1.0 | 角色模型与 43 条动画 |

Demo 与测试依赖编译进对应目标。内核测试目标通过配置期依赖检查。

## 动画运行时

`Animation/` 只依赖 C++20 标准库，不依赖 glm/SDL/内核；`Bridge/MotionCoupling` 只依赖 `Animation/Types.h` 与 `Cbl/Core/Coupling` 的只读契约。没有新增第三方依赖。

## 复用顺序

1. C++20 标准库。
2. 白名单第三方库。
3. 参考实现：按算法重写并注明出处。
4. 自研：登记理由与测试。

## 自研点

| 自研点 | 理由 | 测试 |
|---|---|---|
| CanonicalState 字段与量子 | 规范 §6.2 的速率/方向分离表示 | 48 字节布局断言、黄金向量 |
| 误差反馈残差 | 积分策略属于内核算法 | 死区、偏差、回放 |
| 状态哈希字段序 | 哈希库提供算法，字段序由本仓库定义 | 小端、字节往返 |
| 回放帧格式 | 定长 24 字节、显式小端 | 字节往返 |
| 整数方向归一化 | 定点路径逐位复现 | 模长误差 ≤ 2 量子 |
| 定点工位算术 | 64 位闭合；CNL 128 位类型在 MSVC 路径上由本仓库替代 | 舍入、饱和、溢出 |

## 变更流程

1. 在依赖表登记：用途、版本、许可、形式。
2. 更新 `CMake/CBLDependencies.cmake`。
3. 配置期检查通过。
4. 运行 `CBLKernelTests` 与依赖缺陷用例。
