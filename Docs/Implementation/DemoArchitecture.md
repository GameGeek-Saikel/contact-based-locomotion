# Demo 架构

## 一个二进制，三种模式

`CBLDemo` 是唯一的 Demo 可执行文件。模式由启动参数 `--mode` 选择，构建期不再产生三个产品：

| 模式 | 启动 | 主循环 | 依赖 |
|---|---|---|---|
| `integrated`（默认） | `CBLDemo` | `App/Integrated`：内核角色 + MM + 协同桥 | Kernel + Animation + MotionCoupling |
| `animation` | `CBLDemo --mode animation` | `App/AnimationLab`：UAL 角色、探针、录制回放 | Animation（不驱动内核角色） |
| `physics` | `CBLDemo --mode physics` | `App/PhysicsLab`：胶囊代理、接触求解 | Kernel（+ Host 适配器） |
| `physics --headless` | `CBLDemo --mode physics --headless` | `App/PhysicsLab/Core`：固定脚本 + StateHash | 同上，无窗口 |

`--mode` 由 `App/Main.cpp` 消费后从 argv 摘除，剩余参数原样交给对应主循环；纯物理模式的
`--headless` 也由分发层摘除，动画模式的 `--headless` 则保留（那是它自己的选项）。

拆分产品时期的构建期约束仍然存在，只是改由**库**承担：

- `Demo/Kit`（`CBLDemoKit`）不得链接 Kernel / Animation / MotionCoupling。
- `CBL::PhysicsLabCore` 不得链接 Animation / MotionCoupling——纯物理核心不认识动画。

## 源码布局

~~~text
Demo/
├─ Kit/     共享宿主支撑（CBLDemoKit）：窗口 / GL 封装 / 渲染 / 场景 / 调试绘制 / 着色器
├─ Animation/  宿主侧动画适配（AnimationPlayer、MotionAdapter）
├─ Asset/      glTF 加载（GltfLoader、GltfAsset、SkinnedVertex）
├─ App/
│  ├─ Main.cpp        --mode 分发
│  ├─ Modes.h         三种模式的入口声明
│  ├─ Integrated/     集成模式：main + Core（CommandLine/DemoRunner/FrameInput）+ Debug
│  ├─ AnimationLab/   纯动画模式：Lab（录制回放/状态）+ Visual（主循环与探针）
│  └─ PhysicsLab/     纯物理模式：Core（会话 + headless CLI）+ Visual（可视化宿主）
└─ Assets/   UAL1 / UAL2（CC0，只读）
~~~

包含根：

| 头文件类型 | 包含根 | 写法 |
|---|---|---|
| 发布库 | 仓库根 | `<Cbl/...>`、`<Animation/...>`、`<Bridge/...>` |
| 共享宿主支撑 | 仓库根 | `<Demo/Kit/...>`、`<Demo/Animation/...>`、`<Demo/Asset/...>` |
| 宿主适配器 | 仓库根 | `<Cbl/Host/Backend/...>`、`<Cbl/Host/Geometry/...>` |
| 可执行文件内部头 | `Demo/App`（目标私有） | `<Integrated/Core/...>`、`<AnimationLab/Lab/...>`、`<PhysicsLab/Core/...>` |

## 构建选项

| 选项 | 默认 | 作用 |
|---|---|---|
| `CBL_BUILD_DEMO` | ON | 构建 `CBLDemo`（三种模式一起构建；模式不是构建开关） |
| `CBL_BUILD_PHYSICS_LAB` | ON | 构建 `CBL::PhysicsLabCore`；Demo 与 `CBLPhysicsLabTests` 都依赖它 |

拆分时期的 `CBL_BUILD_ANIMATION_LAB_VISUAL` / `CBL_BUILD_PHYSICS_LAB_VISUAL` 已移除：产品不再
是独立目标，模式由运行期选择。

## 测试注册

动画探针与冒烟仍以 `CBLAnimationLab*` 命名（历史名字保留，CI 断言不变），命令改为
`CBLDemo --mode animation ...`；纯物理的确定性回归走 `CBLPhysicsLabTests`（链接
`CBL::PhysicsLabCore`）。

## 结构债

| 位置 | 现状 | 目标 |
|---|---|---|
| `App/AnimationLab/Visual/AnimationLabMain.cpp` | 约 6000 行：参数解析、移动、状态机、查询、探针（含地形探针）、主循环同在一个 TU | 探针（约 2800 行）抽成 `Lab/LabProbes.cpp` + `Lab/LabMetrics.h` |
| `App/Integrated/Core/DemoRunner.cpp` | 3847 行，`UpdateHostCharacter` 单函数 927 行 | 按世界装配 / 宿主步进 / 绘制 / 主循环切开 |
| `Demo/Assets` | 84 MB GLB 进 git | 走 LFS 或外部下载 + 校验 |
