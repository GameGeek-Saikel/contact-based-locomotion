# Demo 拆分架构

## 当前阶段

当前已有两个物理产品和一个动画产品：

- CBLPhysicsLabVisual：可视化物理宿主，打开窗口。
- CBLPhysicsLab：纯物理 headless CLI。
- CBLAnimationLab：UAL1+UAL2 经典 Motion Matching 展示 Lab，链接 `CBL::Animation`，不链接 Kernel。

CBLDemo 仍是集成应用（物理 + 动画 + Bridge），尚未收敛到同一个 PhysicsHostSession。

~~~text
Demo/
├─ Host/
│  ├─ Geometry/       参考几何适配器（Kernel 依赖）
│  └─ Backend/        无引擎宿主后端（Kernel 依赖）
├─ PhysicsLab/
│  ├─ Core/           纯物理会话 + headless CLI
│  └─ Visual/         纯物理可视化宿主
├─ AnimationLab/
│  └─ Visual/         经典 MM、WASD/C&S、轨道相机（`--no-mm` 回退硬切换）
├─ Assets/
│  ├─ UniversalAnimationLibrary/  UAL1 完整库 120 clips，CC0，只读
│  └─ UniversalAnimationLibrary2/ UAL2 完整库 134 clips，CC0，只读
└─ src/               现有 CBLDemo（物理 + 动画 + Bridge）
~~~

## 目标依赖

~~~text
CBLPhysicsLabCore
  -> CBL::Kernel
  -> CBL::HostGeometry
  -> CBL::HostBackend
  -> 禁止 CBL::Animation / CBL::MotionCoupling

CBLPhysicsLab
  -> CBLPhysicsLabCore
  -> 无 SDL / GL / ImGui / Anim

CBLPhysicsLabVisual
  -> CBLPhysicsLabCore
  -> SDL / GL / ImGui
  -> 禁止 CBL::Animation / CBL::MotionCoupling / CBLDemo

CBLAnimationLab
  -> CBL::Animation + SDL / GL
  -> 禁止 CBL::Kernel / CBL::HostBackend / CBL::MotionCoupling / CBLDemo
~~~

CBLDemo 仍然是唯一链接 CBL::MotionCoupling 的应用。

## 产品边界

| 产品 | 职责 | 当前状态 |
|---|---|---|
| CBLPhysicsLabVisual | 纯物理可视化：胶囊、探针、支撑、参考世界 | 已加入 |
| CBLPhysicsLab | 纯物理 headless、确定性哈希 | 已加入 |
| CBLAnimationLab | UAL1+UAL2 经典 Motion Matching、轨道相机、极简 WASD/C&S | 已加入 |
| CBLDemo | 物理 + 动画 + Bridge 集成 | 保持 |

## 构建选项

| 选项 | 默认 | 作用 |
|---|---|---|
| CBL_BUILD_PHYSICS_LAB | ON | 构建纯物理 Lab，要求 Kernel |
| CBL_BUILD_PHYSICS_LAB_VISUAL | ON | 构建 CBLPhysicsLabVisual，要求 Demo |
| CBL_BUILD_ANIMATION_LAB_VISUAL | ON | 构建 CBLAnimationLab Motion Matching 宿主，要求 Demo |
| CBL_BUILD_DEMO | ON | 构建 CBLDemo、物理 Visual 与动画 Visual |

## 启动脚本

| 脚本 | 作用 |
|---|---|
| Scripts/run-demo.cmd | 现有集成 Demo |
| Scripts/run-physics-lab.cmd | 默认打开纯物理可视化窗口 |
| Scripts/run-physics-lab.cmd --headless ... | 纯物理 headless |
| Scripts/run-anim-lab.cmd | 默认打开动画 Lab |
| Scripts/run-anim-lab.cmd --headless ... | Motion Matching headless 冒烟 |

## 约束

CMake 辅助函数 cbl_assert_link_closure_excludes 在配置阶段检查：

- CBLPhysicsLab 不得链接 Anim、MotionCoupling、CBLDemo、CBLDemoCommon；
- CBLPhysicsLabVisual 不得链接 Anim、MotionCoupling、CBLDemo；
- CBLPhysicsLabCore 同样不得链接这些目标；
- CBLAnimationLab 不得链接 Kernel、MotionCoupling 或 CBLDemo；它链接 CBL::Animation。

后续抽取 CBLDemoCommon/AnimationLab 时，应沿用同一套链接闭包检查，而不是靠目录约定。
