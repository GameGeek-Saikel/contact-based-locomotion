<h1 align="center">Contact-Based Locomotion（CBL）</h1>

<p align="center">
  <img src="Docs/Assets/debug-view.png" alt="CBL 测试场景：骨架与足端接触探针" width="100%"/>
</p>

<p align="center">
  <a href="./README.md">English</a>
  &nbsp;·&nbsp;
  <strong>简体中文</strong>
</p>

<p align="center">
  <img alt="language" src="https://img.shields.io/badge/language-C%2B%2B20-blue"/>
  <img alt="license" src="https://img.shields.io/badge/license-MIT-green"/>
  <img alt="graphics" src="https://img.shields.io/badge/renderer-OpenGL%203.3%20core-orange"/>
  <img alt="status" src="https://img.shields.io/badge/kernel-M0%20complete-brightgreen"/>
</p>

> **适用范围**：仓库门面：项目定位、当前进度、文档入口、构建与运行方式、编码规范与第三方许可。
> **权威性**：说明性——状态与数字以 [Docs/Testing.md](Docs/Testing.md) 与 [Docs/Roadmap.md](Docs/Roadmap.md) 为准。
> **状态**：内核 M0 已完成并通过退出门槛；M1–M4 未开始。
> **最后核对**：2026-09-28，对照工作树（commit c051f74）。
> **相关文档**：文档入口 [Docs/00-index.md](Docs/00-index.md)、术语 [Docs/Glossary.md](Docs/Glossary.md)。
> **维护约定**：本页只做入口与索引，不复制会随代码变化的数字。

**本页导航**：五分钟上手 · 当前进度 · 文档 · 架构 · 仓库结构 · 构建 · 运行测试场景 · 3D 测试场景 · 调试可视化 · 测试 · 编码规范 · 第三方 · 许可证

CBL 是一套引擎无关的 3D 游戏移动内核，建立在一套显式流水线上：
**状态 → 意图 → 冲量 → 接触门控 → 积分**。位移权（Authority）是一等对象，具备显式的授予、回收与
叠加操作；每帧的线动量归属、角动量归属、发力权与预算归属，都从 `AuthorityGrant` 读取。
内核不依赖任何引擎，也完全不触碰图形 API：`Cbl/` 必须在不含引擎的环境下编译并跑完全部测试。

本仓库包含**规范文档**、**C++20 工程框架**、**引擎无关内核**、**参考宿主几何适配器**，
以及用于观测移动行为的 **3D 测试场景**。内核 M0 已完成并通过退出门槛；M1–M4 尚未开始
（见[当前进度](#当前进度)）。

## 五分钟上手

1. **今天已经能跑什么**：定标量化的规范化状态、恒定物理率调度、浮点与定点两条积分器、
   权威仲裁、接触契约、支撑聚合、接触预算、冲量求解、对等耦合、collide-and-slide、
   稳定 C ABI，以及参考几何适配器——全部有通过的测试覆盖。
2. **构建并测试**（Windows，已验证）：`scripts\build.cmd -Action All`。
3. **看它动起来**：`scripts\run-demo.cmd` 打开 3D 测试场景。
4. **接下来读什么**：[`Docs/00-index.md`](./Docs/00-index.md) 提供阅读路线；
   [术语表](./Docs/Glossary.md) 解释下文出现的每个缩写。

## 当前进度

| 阶段 | 交付物 | 状态 |
|---|---|---|
| — | 规范与文档集 | 已完成 |
| — | 工程框架、编码规范门禁、测试台、CI | 已完成 |
| — | 3D 测试场景（地形、角色、动画、调试可视化） | 已完成 |
| M0 | 引擎无关内核：量化状态、恒定物理率、浮点与定点积分器、ECS 契约、权威仲裁、接触契约、支撑聚合、接触预算、冲量求解、对等耦合、collide-and-slide、C ABI、参考几何适配器、验收套件 | **已完成**（退出门槛通过） |
| M1 | 宿主接入（单后端）、A-1～A-4 实测 | 未开始 |
| M2 | 动画接口（四类感知量）+ 脚滑 CI 指标 | 未开始 |
| M3 | 非人形垂直切片（六足） | 未开始 |
| M4 | LDF schema + 烘焙 / 编辑工具 | 未开始 |

确切的用例条数、验收证据与尚未达成的退出门槛条目写在
[`Docs/Testing.md`](./Docs/Testing.md) 与 [`Docs/Roadmap.md`](./Docs/Roadmap.md)；
本页不复制会随代码变化的数字。

## 文档

| 文档 | 内容 | 权威级别 |
|---|---|---|
| [`CBL架构实现规范.md`](./CBL架构实现规范.md) | 完整规范：分层、数据结构、算法、时序、预算与验收标准 | **规范性** |
| [`Docs/00-index.md`](./Docs/00-index.md) | 阅读路线、各文档的权威级别、「我想做 X → 读 Y」 | 说明性 |
| [`Docs/Glossary.md`](./Docs/Glossary.md) | 术语、缩写与量符号 | 约束写法 |
| [`Docs/KernelArchitecture.md`](./Docs/KernelArchitecture.md) | 模块图（新的 `Math/Physics/Contacts/Locomotion/Replay/Ecs/Time/Abi` 布局）、依赖方向、不变量、分阶段状态 | 说明性 |
| [`Docs/NumericModel.md`](./Docs/NumericModel.md) | 量子、三层表示、误差模型、浮点与定点各自的承诺 | 说明性 |
| [`Docs/EcsContract.md`](./Docs/EcsContract.md) | ECS 三件交付物与硬规则 | 约束性 |
| [`Docs/Dependencies.md`](./Docs/Dependencies.md) | 依赖白名单、标准化替代、自研点登记、缺陷政策 | 约束性 |
| [`Docs/HostIntegration.md`](./Docs/HostIntegration.md) | 快照契约、接入步骤、参考适配器、三引擎约定、常见坑 | 说明性 |
| [`Docs/CAbi.md`](./Docs/CAbi.md) | 稳定 C ABI：自检、错误码、绑定示例、布局冻结方式 | 约束性 |
| [`Docs/Testing.md`](./Docs/Testing.md) | 运行方式、套件与用例数、验收矩阵、误差预算实测、CI 作业 | 说明性 |
| [`Docs/BuildGates.md`](./Docs/BuildGates.md) | 本地 clang-cl 门禁、格式化门禁、消毒器门禁与已知坑 | 说明性 |
| [`Docs/ImplementationNotes.md`](./Docs/ImplementationNotes.md) | 「规范沉默、实现已定」的决定与被修正的历史口径 | 记录性 |
| [`Docs/Roadmap.md`](./Docs/Roadmap.md) | 阶段退出门槛、规范待补条款、未决问题 | 计划性 |
| [`Docs/PerformanceBudget.md`](./Docs/PerformanceBudget.md) | 宿主侧动画 / 内存预算与测量方法 | 说明性 |
| [`Docs/Research/IndustryPractice.md`](./Docs/Research/IndustryPractice.md) | 业界做法与参考值（明确非规范性） | 参考性 |

## 架构

```
输入  →  意图         Input / IntentResolver
              ↓ MotionIntent
          状态权威     状态层仲裁 → AuthorityGrant
              ↓ AuthorityGrant
          冲量求解     冲量 → 接触门控 → 预算 → 积分 → collide-and-slide
              ↓ MomentumState + ContactSet
          动画耦合     接收四类感知量，回吐 AnimGaitState（延迟 1 tick）
```

| 模块 | 职责 |
|---|---|
| `InputCapture` | 采样、去噪、时间戳、设备归一化 |
| `IntentResolver` | 归并、量化、参照系变换、缓冲 |
| `StateAuthority` | 状态层、仲裁、权限授予 |
| `ImpulseSolver` | 冲量、门控、预算、积分、扫掠 |
| `ContactSystem` | 探针、去抖、快照、力加总 |
| `AnimationCoupling` | 感知量输入、`AnimGaitState` 输出 |
| `DataLayer` | `LDF` 移动描述包（只读查询） |

这是**规范层面**的分解；代码层面是下面仓库结构里的八个内核模块，两者的对应关系见
[`Docs/KernelArchitecture.md`](./Docs/KernelArchitecture.md)。

## 仓库结构

```
Cbl/           引擎无关内核（M0 已完成，无引擎依赖）；包含根就是仓库根
  Core/        移动控制本体
    Contacts/  接触契约、快照、探针请求、宿主坐标约定、支撑帧、
               接触预算、冲量求解、对等耦合、collide-and-slide
    Locomotion/ 权威授权与仲裁、输入快照
    Physics/   规范化状态与状态算子、工位层、介质、能量预算、两条积分器
    Replay/    稳定哈希、状态哈希、回放帧
    Time/      提交率配置、物理率调度、tick 时钟
  Math/        量子表、量化、定点算术、标量别名（通用数值，不认识「移动」）
  Ecs/         组件与系统契约
  Abi/         稳定 C ABI 门面
Demo/          参考宿主 + 3D 测试场景：SDL3 + OpenGL 3.3 core + cgltf
  Host/Geometry/ 参考几何适配器：无 GPU、无第三方的探测与扫掠，由测试与基准共用
  Assets/      CC0 角色资产与动画库（43 条动画、65 个关节）
  src/
    Animation/ 骨骼动画求值
    Asset/     glTF 2.0 加载为 CPU 侧资产数据
    Core/      命令行、SDL3 窗口、帧输入、截图、Demo 装配与主循环
    Debug/     即时模式线绘制器、角色调试视图、ImGui HUD
    Math/      基于 glm 的向量 / 四元数 / 矩阵别名
    Render/    网格、顶点布局、着色器、蒙皮模型、PNG 写出
    Scene/     相机、测试场景、场景碰撞
    Shaders/   GLSL 源码
  ThirdParty/
    glad/      生成的 OpenGL 加载器（已入库，构建无需 Python）
Test/          测试套件（用例数见 Docs/Testing.md）
Bench/         内核微基准（CBL_BUILD_BENCH=ON）
CMake/         共享 CMake 辅助函数与包配置
Docs/          文档集与文档资源
Scripts/       构建与运行脚本
Tools/         预留给独立的工具程序
ThirdParty/    内核依赖源码（CNL 定点、xxHash）—— 内部保留上游目录结构
Build/         构建产物（不进版本控制）
Host/          （规划中）unreal / unity / custom 真实引擎适配层
Data/          （规划中）LDF schema 与烘焙工具
Debug/         （规划中）探针视图与回放
```

`Host/`、`Data/`、`Debug/` 下的真实引擎适配层与工具**当前尚不存在**，已标注为规划中。
`Cbl/` 是会被安装、有 ABI 承诺的内核；`Demo/Host/Geometry` 是参考宿主实现，
不参与安装，但测试与基准都在用它。

## 构建

### 环境要求

| 项 | 说明 |
|---|---|
| CMake | 3.24 或更高。`CMakePresets.json` 用 schema 版本 5，其下限正是 3.24，与根 `CMakeLists.txt` 的 `cmake_minimum_required` 一致 |
| C++ 编译器 | C++20；已验证 MSVC 19.51+，GCC/Clang 预期可用 |
| Ninja | 可选，但预设使用它 |
| GPU 驱动 | 支持 OpenGL 3.3 core；用 `--gl auto` 会请求 4.6 并在失败时回退到 3.3 |
| 网络 | 配置阶段需要一次，用于拉取 Demo 依赖 |

Demo 的第三方依赖在配置阶段拉取，因此首次配置需要几分钟：
**SDL3**（窗口、输入、GL 上下文）、**glm**（数学）、**cgltf**（glTF 解析）、**stb**（PNG 编码）、
**Dear ImGui**（调试 HUD）、**GoogleTest**（仅测试）。**glad**（OpenGL 加载器）是生成产物但已入库，
因此构建不需要 Python。内核本身只依赖两个白名单第三方（**CNL** 定标算术、**xxHash** 哈希），
源码已入库，构建内核无需联网。

### Windows（已验证）

参考机器的工具链装在 Visual Studio BuildTools 内、不在 `PATH` 上，
因此 `Scripts/build.ps1` 会先导入 `vcvars64` 环境再驱动 CMake：

```cmd
scripts\build.cmd -Action All
```

`build.cmd` 是个薄包装，用 `-ExecutionPolicy Bypass` 调用 PowerShell——部分机器的执行策略为
`AllSigned`，会拒绝加载未签名的脚本。该覆盖只作用于这一次进程，不改变系统级策略。
要直接调用 PowerShell 脚本：

```powershell
pwsh -ExecutionPolicy Bypass -File Scripts/build.ps1 -Action All
```

若网络无法访问 GitHub 的 HTTPS，可改走 SSH 拉取依赖。这一点对**首次**配置尤其重要，因为只有
配置阶段需要联网：

```cmd
scripts\build.cmd -Action All -SshGit
```

git 已配置为「失败而非等待」：传输速率低于 1 KB/s 持续十秒即中止，因此主机不可达会直接报错，
而不是看起来像卡死。这里选定的仓库地址会存进 `CMakeCache.txt`，后续构建直接复用。

### 手动 CMake

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

### 配置项

| 配置项 | 默认值 | 含义 |
|---|---|---|
| `CBL_WARNINGS_AS_ERRORS` | `ON` | 把编译器警告提升为错误 |
| `CBL_DISABLE_EXCEPTIONS` | `ON` | 内核目标关闭 C++ 异常 |
| `CBL_BUILD_TESTS` | `ON` | 构建测试套件 |
| `CBL_BUILD_DEMO` | `ON` | 构建 3D 测试场景 |
| `CBL_BUILD_KERNEL` | `ON` | 构建引擎无关内核库（`CBLKernel`） |
| `CBL_BUILD_BENCH` | `OFF` | 构建内核微基准（`CBLKernelBench`，需要 `CBL_BUILD_KERNEL`）并注册接触负载 smoke 测试 |
| `CBL_CHECK_HEADER_SELF_CONTAINMENT` | 预设中为 `ON` | 逐个单独编译公开头文件（手册 2.2.1） |
| `CBL_INSTALL` | `ON` | 导出 CMake 包配置，供宿主 `find_package(CBL)` |
| `CBL_DISABLE_RTTI` | `ON` | 在内核目标上关闭 RTTI（手册 5.2） |
| `CBL_STRICT_FP` | `ON` | 钉死浮点纪律：关闭 FMA 收缩与快速数学 |
| `CBL_SDL3_REPOSITORY` / `CBL_SDL3_TAG` | HTTPS / `release-3.4.16` | SDL3 源 |
| `CBL_GOOGLETEST_REPOSITORY` / `CBL_GOOGLETEST_TAG` | HTTPS / `v1.18.0` | GoogleTest 源 |
| `CBL_CGLTF_REPOSITORY` / `CBL_CGLTF_TAG` | HTTPS / `v1.15` | cgltf 源 |
| `CBL_GLM_REPOSITORY` / `CBL_GLM_TAG` | HTTPS / `1.0.3` | glm 源 |
| `CBL_STB_REPOSITORY` / `CBL_STB_TAG` | HTTPS / 固定提交 | stb 源 |
| `CBL_IMGUI_REPOSITORY` / `CBL_IMGUI_TAG` | HTTPS / `v1.92.9b` | Dear ImGui 源 |

## 运行测试场景

先完成构建（见[构建](#构建)），然后直接启动可执行文件：

```bash
Build/out/dev/Demo/CBLDemo.exe
```

或使用便捷启动脚本——它会**先构建再启动**，并转发额外参数。之所以先构建，是为了避免源文件
改动后仍静默启动旧可执行文件。

`run-demo.cmd` **刻意不做配置**：配置阶段要下载依赖，把一次数分钟的下载藏在双击之后看起来
就像卡死。请先配置一次（`scripts\build.cmd -Action All -SshGit`），之后启动脚本只负责构建。
若构建目录尚未配置，它会明确说明并让窗口保持打开。

```cmd
scripts\run-demo.cmd
scripts\run-demo.cmd --anim Sprint_Loop --cam-distance 4
```

可执行文件在构建期就把资产目录写死进去，因此可以从任意工作目录启动。
SDL3 采用静态链接，除 MSVC 运行库外不需要额外的运行时 DLL。

### 操作

| 输入 | 轨道模式（默认） | 自由模式 |
|---|---|---|
| 左键 / 右键拖动 | 绕注视点旋转——拖动期间捕获光标，旋转无上限 | 自由转头 |
| 中键拖动 | 平移注视点 | — |
| 滚轮 | 缩放 | 调整飞行速度 |
| `W` / `A` / `S` / `D` | — | 前 / 左 / 后 / 右 |
| `Q` / `E` | — | 下降 / 上升 |
| `Shift` | — | 加速（3 倍） |
| `F` | 切到自由模式 | 切回轨道模式 |
| `Esc` | 退出 | 退出 |

切到自由模式时会继承当前眼位与视线方向，因此画面不会跳变；
切回轨道模式会恢复此前的构图。手感可用 `--look-sensitivity`、`--pan-sensitivity`、`--invert-y` 调整。

**值得一试的动画：** `Walk_Loop`、`Jog_Fwd_Loop`、`Sprint_Loop`、`Crouch_Fwd_Loop`、
`Jump_Start`、`Jump_Loop`、`Jump_Land`、`Roll`、`Swim_Fwd_Loop`、`Dance_Loop`。
执行 `--list-anims` 可查看全部 43 条。

| 参数 | 含义 |
|---|---|
| `--width` / `--height` | 窗口尺寸（默认 1280x720） |
| `--frames <n>` | 渲染 n 帧后退出；`0` 表示持续运行 |
| `--hidden` | 以隐藏窗口运行（无人值守冒烟验证） |
| `--no-vsync` | 关闭垂直同步 |
| `--screenshot <路径>` | 退出前把最后一帧写成 PNG |
| `--gl <主>.<次>` | 指定 GL 版本；默认 `3.3`；`auto` 表示自 4.6 向下回退 |
| `--model <路径>` | 载入其它 glTF/GLB 模型 |
| `--anim <名称>` | 初始动画（默认 `Walk_Loop`）；`none` 保持绑定姿势 |
| `--anim-speed <倍数>` | 动画播放倍速 |
| `--list-anims` | 列出模型内全部动画后退出 |
| `--cam-distance <n>` | 观察距离（默认 9） |
| `--look-sensitivity <度/像素>` | 旋转灵敏度（默认 0.35） |
| `--pan-sensitivity <倍率>` | 中键平移灵敏度（默认 1.0） |
| `--invert-y` | 反转垂直旋转方向 |
| `--camera-mode <orbit\|fly>` | 初始相机模式（默认 `orbit`） |
| `--debug <列表>` | 调试可视化，逗号分隔：`skeleton,joints,axes,probes,trails,all` |
| `--no-debug` | 关闭全部调试可视化 |
| `--debug-depth-test` | 让调试图元参与深度测试（默认画在最上层） |

示例——无人值守抓取一帧动画画面：

```bash
Build/out/dev/Demo/CBLDemo.exe --frames 50 --hidden --no-vsync --cam-distance 3.4 --screenshot shot.png
```

## 3D 测试场景

场景全部程序化生成，用途是让后续阶段能真正检验移动行为：

| 地形 | 用途 |
|---|---|
| 四种材质分区（沥青 / 湿滑草地 / 沙地 / 冰面） | 地形牵引混合 α、材质响应（规范 §6.3、§9.6） |
| 6 级台阶 | 抬步与逐脚地面判定（规范 §9.7） |
| 斜坡 | 斜坡处理与顺坡重力分量 |
| 矮墙与立柱 | 跨越与障碍规避 |
| 高台 | 落地吸收与落差（规范 §12.1） |
| 窄梁 | 平衡约束（规范 §9.12） |

场景同时登记了一份最小碰撞表示（地面分区 + 轴对齐盒体），
使足端探针能够向下投射射线并回报命中点、法线与表面材质。

## 调试可视化

角色调试视图是动画接口（规范 §13.1）的观测面：足端探针对应逐脚接触标志，
探针命中点即着力点，探测到的平面即逐脚地面平面；
足端轨迹则是脚滑健康度指标（规范 §13.6）的雏形。

| 元素 | 说明 |
|---|---|
| 骨架 | 65 段骨骼，青色，跟随动画姿态 |
| 关节 | 65 个黄色十字 |
| 姿态轴 | 可选，只画在关键节点（`root`、`pelvis`、`spine_03`、`Head`、`ball_l/r`） |
| 足端探针 | 自 `ball_l`/`ball_r` 向下 0.8 m 射线；命中点十字、按材质着色的射线与法线箭头；未命中画红线 |
| 足端轨迹 | 每足 360 点环形缓冲（约 6 秒 @60fps） |

## 测试

```bash
ctest --test-dir Build/out/dev --output-on-failure
```

测试分两半。一半是工具链与编码规范门禁（C++20 语言级别、固定宽度整数尺寸、紧凑数据块布局、
以 `std::optional` 作为可恢复错误通道、带显式底层类型的强类型枚举）；另一半覆盖整个内核：
量化与误差上界、规范化状态不变量、恒定物理率调度、能量预算投影、逐项精确分解 + 梯形位移、
组件与系统契约、存储无关一致性、回放 / 回滚确定性、宿主侧端到端一致性，以及黄金向量回归锁。

**用例条数、验收矩阵与误差预算实测都在 [`Docs/Testing.md`](./Docs/Testing.md)**，
CI 作业清单也在那里。本地门禁（MSVC、clang-cl、clang-format、消毒器）与已知坑见
[`Docs/BuildGates.md`](./Docs/BuildGates.md)。

## 编码规范

C++ 代码遵循项目《C++ 开发手册》，其中与引擎无关的章节对 `Cbl/` 具有约束力：

| 规则 | 设定 |
|---|---|
| 语言标准 | ISO/IEC 14882:2020（C++20），不用 C++23、不用编译器扩展、不用 Modules |
| 异常 | 不使用；错误通过返回值、错误码或 `std::optional` 传递 |
| RTTI | 默认避免 |
| 命名 | 类型 / 函数 / 变量 / 成员 / 常量 / 命名空间 / 文件名统一 `PascalCase`；接口 `I`、枚举 `E`、模板 `T` 前缀；布尔 `b` 前缀；参数 `In`/`Out`/`InOut` 前缀 |
| 格式化 | 4 空格、禁止 Tab、120 列、Allman 大括号，已提供 `.clang-format` |
| 警告 | 全部编译器警告视为错误（`/W4 /WX`、`-Wall -Wextra -Wpedantic -Werror`） |
| 布局 | 热数据块为纯 `struct`，并以 `static_assert` 固化大小、对齐与可平凡复制性 |
| 用词 | 注释与文档不使用行业黑话（手册 2.8.2）；中文与英文、数字之间加空格（手册 2.8.3），见 [`Docs/Glossary.md`](./Docs/Glossary.md) |

手册未覆盖 CMake、测试、CI、git 工作流与 ECS，这些由本仓库自行定义。

## 第三方

| 依赖 | 作用 | 许可证 |
|---|---|---|
| [SDL3](https://github.com/libsdl-org/SDL) | 窗口、输入、OpenGL 上下文 | Zlib |
| [glm](https://github.com/g-truc/glm) | 向量、矩阵与四元数数学 | MIT |
| [cgltf](https://github.com/jkuhlmann/cgltf) | glTF 2.0 解析 | MIT |
| [stb](https://github.com/nothings/stb) | PNG 编码（`stb_image_write`） | MIT / Unlicense |
| [glad](https://github.com/Dav1dde/glad) | OpenGL 入口点加载（生成产物已入库） | MIT |
| [Dear ImGui](https://github.com/ocornut/imgui) | 调试 HUD 面板 | MIT |
| [CNL（Compositional Numeric Library）](https://github.com/johnmcfarlane/cnl) | 内核定标整数与量化算术（已入库） | Boost 1.0 |
| [xxHash](https://github.com/Cyan4973/xxHash) | 内核稳定状态哈希（XXH64，已入库） | BSD-2-Clause |
| [GoogleTest](https://github.com/google/googletest) | 测试框架（仅测试） | BSD-3-Clause |
| [Universal Animation Library](https://quaternius.com) | `Demo/Assets/` 内的角色与 43 条动画 | CC0 1.0 |

各依赖的完整版权声明与许可文本见 [`THIRD-PARTY-NOTICES.md`](./THIRD-PARTY-NOTICES.md)。
内核的依赖白名单与缺陷政策见 [`Docs/Dependencies.md`](./Docs/Dependencies.md)。

## 许可证

[MIT](./LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
