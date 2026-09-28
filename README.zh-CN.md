<h1 align="center">Contact-Based Locomotion（CBL）</h1>

<p align="center">
  <img src="docs/assets/debug-view.png" alt="CBL 测试场景：骨架与足端接触探针" width="100%"/>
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
  <img alt="status" src="https://img.shields.io/badge/kernel-M0--A%20data%20architecture-brightgreen"/>
</p>

CBL 是一套引擎无关的 3D 游戏移动内核，建立在一套显式流水线上：
**状态 → 意图 → 冲量 → 接触门控 → 积分**。
位移权（Authority）是一等对象，具备显式的授予、回收与叠加操作；每帧的线动量归属、角动量归属、
发力权与预算归属，都从 `AuthorityGrant` 读取。内核不依赖任何引擎，也完全不触碰图形 API ——
`core/` 被要求在不含引擎的环境下编译并跑完全部测试。

本仓库当前包含**规范文档**、**C++20 工程框架**，以及用于观测移动行为的**3D 测试场景**。
内核 M0-A 数据架构已实现，M0-B 尚未开始（见[当前进度](#当前进度)）。

## 文档

| 文档 | 内容 |
|---|---|
| [`CBL架构实现规范.md`](./CBL架构实现规范.md) | 完整规范：分层、数据结构、算法、时序、预算与验收标准 |
| [`docs/KernelDataArchitecture.md`](./docs/KernelDataArchitecture.md) | M0-A 内核数据架构：分层、不变量、模块图与预留接口 |
| [`docs/NumericAndConsistency.md`](./docs/NumericAndConsistency.md) | 量子与误差预算、物理率与提交率分离、浮点纪律、业界做法 |
| [`docs/ECSIntegration.md`](./docs/ECSIntegration.md) | 组件 / 系统契约与各引擎 ECS 映射 |
| [`docs/ReuseAndDependencies.md`](./docs/ReuseAndDependencies.md) | 依赖白名单、自研点登记、依赖缺陷政策 |
| [`docs/TestingAndAcceptance.md`](./docs/TestingAndAcceptance.md) | 测试清单、验收矩阵、CI 门禁 |

## 当前进度

| 阶段 | 交付物 | 状态 |
|---|---|---|
| — | 规范文档 | 已完成 |
| — | 工程框架、编码规范门禁、单元测试台 | 已完成 |
| — | 3D 测试场景（地形、角色、动画、调试可视化） | 已完成 |
| M0-A | 内核数据架构：规范化状态与量化、恒定物理率调度、Verlet 积分器、ECS 契约、一致性测试台 | **已完成** |
| M0-B | 内核其余部分：权威仲裁、接触探针、发力分配、collide-and-slide | 未开始 |
| M1 | 宿主接入（单后端）、A-1～A-4 实测 | 未开始 |
| M2 | 动画接口（四类感知量）+ 脚滑 CI 指标 | 未开始 |
| M3 | 非人形垂直切片（六足） | 未开始 |
| M4 | LDF schema + 烘焙/编辑工具 | 未开始 |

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

## 仓库结构

```
core/          引擎无关内核（M0-A 数据架构已实现）
  include/     公开头：fixed、numeric、state、time、impulse、consistency、ecs、input
  src/         非内联实现
third_party/   内核依赖源码（CNL 定点、xxHash）
data/          LDF schema 与烘焙工具（尚未实现）
host/          unreal / unity / custom 适配层（尚未实现）
debug/         探针视图与回放（尚未实现）
demo/          3D 测试场景：SDL3 + OpenGL 3.3 core + cgltf
  assets/      CC0 角色资产与动画库
  src/
    Animation/ 骨骼动画求值
    Asset/     glTF 2.0 加载为 CPU 侧资产数据
    Core/      命令行、SDL3 窗口、帧输入、截图、Demo 装配与主循环
    Debug/     即时模式线绘制器、角色调试视图、ImGui HUD
    Math/      基于 glm 的向量/四元数/矩阵别名
    Render/    网格、顶点布局、着色器、蒙皮模型、PNG 写出
    Scene/     相机、测试场景、场景碰撞
    Shaders/   GLSL 源码
  third_party/
    glad/      生成的 OpenGL 加载器（已入库，构建无需 Python）
test/          框架与工具链健全性测试
cmake/         共享 CMake 辅助函数与包配置
docs/          文档资源
scripts/       构建与运行脚本
tools/         预留给独立的工具程序
```

## 构建

### 环境要求

| 项 | 说明 |
|---|---|
| CMake | 3.24 或更高 |
| C++ 编译器 | C++20；已验证 MSVC 19.51+，GCC/Clang 预期可用 |
| Ninja | 可选，但预设使用它 |
| GPU 驱动 | 支持 OpenGL 3.3 core；用 `--gl auto` 会请求 4.6 并在失败时回退到 3.3 |
| 网络 | 配置阶段需要一次，用于拉取依赖 |

第三方依赖在配置阶段拉取，因此首次配置需要几分钟：
**SDL3**（窗口、输入、GL 上下文）、**glm**（数学）、**cgltf**（glTF 解析）、**stb**（PNG 编码）、
**Dear ImGui**（调试 HUD）、**GoogleTest**（仅测试）。**glad**（OpenGL 加载器）是生成产物但已入库，
因此构建不需要 Python。内核本身只依赖两个白名单第三方（CNL 定标算术、xxHash 哈希），源码已入库，构建无需联网。

### Windows（已验证）

参考机器的工具链装在 Visual Studio BuildTools 内、不在 `PATH` 上，
因此 `scripts/build.ps1` 会先导入 `vcvars64` 环境再驱动 CMake：

```cmd
scripts\build.cmd -Action All
```

`build.cmd` 是个薄包装，用 `-ExecutionPolicy Bypass` 调用 PowerShell——部分机器的执行策略为
`AllSigned`，会拒绝加载未签名的脚本。该覆盖只作用于这一次进程，不改变系统级策略。
要直接调用 PowerShell 脚本：

```powershell
pwsh -ExecutionPolicy Bypass -File scripts/build.ps1 -Action All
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
| `CBL_BUILD_TESTS` | `ON` | 构建测试 |
| `CBL_BUILD_DEMO` | `ON` | 构建 3D 测试场景 |
| `CBL_SDL3_REPOSITORY` / `CBL_SDL3_TAG` | HTTPS / `release-3.4.16` | SDL3 源 |
| `CBL_GOOGLETEST_REPOSITORY` / `CBL_GOOGLETEST_TAG` | HTTPS / `v1.18.0` | GoogleTest 源 |
| `CBL_CGLTF_REPOSITORY` / `CBL_CGLTF_TAG` | HTTPS / `v1.15` | cgltf 源 |
| `CBL_GLM_REPOSITORY` / `CBL_GLM_TAG` | HTTPS / `1.0.3` | glm 源 |
| `CBL_STB_REPOSITORY` / `CBL_STB_TAG` | HTTPS / 固定提交 | stb 源 |
| `CBL_IMGUI_REPOSITORY` / `CBL_IMGUI_TAG` | HTTPS / `v1.92.9b` | Dear ImGui 源 |
| `CBL_CHECK_HEADER_SELF_CONTAINMENT` | 预设中为 `ON` | 逐个单独编译头文件（手册 2.2.1） |
| `CBL_BUILD_KERNEL` | `ON` | 构建引擎无关内核库（`CBLKernel`） |
| `CBL_INSTALL` | `ON` | 导出 CMake 包配置，供宿主 `find_package(CBL)` |
| `CBL_DISABLE_RTTI` | `ON` | 在内核目标上关闭 RTTI（手册 5.2） |
| `CBL_STRICT_FP` | `ON` | 钉死浮点纪律：关闭 FMA 收缩与快速数学 |

## 运行测试场景

先完成构建（见[构建](#构建)），然后直接启动可执行文件：

```bash
build/out/dev/demo/CBLDemo.exe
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

**操作**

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
build/out/dev/demo/CBLDemo.exe --frames 50 --hidden --no-vsync --cam-distance 3.4 --screenshot shot.png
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
ctest --test-dir build/out/dev --output-on-failure
```

测试分两半。框架部分固定工具链与编码规范门禁：C++20 语言级别、固定宽度整数尺寸、
紧凑数据块布局、以 `std::optional` 作为可恢复错误通道、带显式底层类型的强类型枚举。
内核部分（`CBLKernelTests`，105 条）覆盖量化与误差上界、规范化状态不变量、
恒定物理率调度（可配 40–240 Hz，更新率不改变轨迹）、能量预算投影、逐项精确分解（瞬时冲量 / 持续加速度 / 隐式阻尼）+ 梯形位移、
组件与系统契约、存储无关一致性、回放 / 回滚确定性，以及黄金向量回归锁。
`KernelConstraints` 是一条 `cmake -P` 静态检查，覆盖禁用构造与依赖白名单；
`scripts/format-check.ps1` 跑 clang-format 门禁（基准版本：本机 LLVM 的 clang-format 23.1.2；CI 固定 PyPI `clang-format==23.1.1`，已验证二者对本仓输出逐字节相同）。

## 编码规范

C++ 代码遵循项目《C++ 开发手册》，其中与引擎无关的章节对 `core/` 具有约束力：

| 规则 | 设定 |
|---|---|
| 语言标准 | ISO/IEC 14882:2020（C++20），不用 C++23、不用编译器扩展、不用 Modules |
| 异常 | 不使用；错误通过返回值、错误码或 `std::optional` 传递 |
| RTTI | 默认避免 |
| 命名 | 类型/函数/变量/成员/常量/命名空间/文件名统一 `PascalCase`；接口 `I`、枚举 `E`、模板 `T` 前缀；布尔 `b` 前缀；参数 `In`/`Out`/`InOut` 前缀 |
| 格式化 | 4 空格、禁止 Tab、120 列、Allman 大括号，已提供 `.clang-format` |
| 警告 | 全部编译器警告视为错误（`/W4 /WX`、`-Wall -Wextra -Wpedantic -Werror`） |
| 布局 | 热数据块为纯 `struct`，并以 `static_assert` 固化大小、对齐与可平凡复制性 |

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
| [cgltf](https://github.com/jkuhlmann/cgltf) | glTF 2.0 解析 | MIT |
| [GoogleTest](https://github.com/google/googletest) | 测试框架（仅测试） | BSD-3-Clause |
| [Universal Animation Library](https://quaternius.com) | `demo/assets/` 内的角色与 43 条动画 | CC0 1.0 |

## 第三方许可

各依赖的完整版权声明与许可文本见 [`THIRD-PARTY-NOTICES.md`](./THIRD-PARTY-NOTICES.md)。

## 许可证

[MIT](./LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
