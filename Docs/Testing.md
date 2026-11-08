# 测试

Cbl 与 Demo 的测试命令、目标与验收来源。

## 命令

~~~cmd
Build\cbl.bat -Task test
~~~

当前全量 577 项（`ctest --preset dev`）。单个目标可用 `--gtest_filter` 收窄。

CMake：

~~~bash
cd Build
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
~~~

Demo 冒烟：

~~~bash
Build\out\dev\Demo\CBLDemo.exe --frames 3 --hidden --no-vsync
~~~

动画 Lab：

~~~cmd
Build\cbl.bat -Task run -Mode animation
Build\cbl.bat -Task run -Mode animation --headless --frames 10
Build\cbl.bat -Task run -Mode animation --monkey --seed 1
~~~

## 目标

| 目标 | 覆盖 |
|---|---|
| `CBLKernelTests` | 内核单元、接触、积分、回放、宿主一致性、Coupling、LDF、形态 |
| `CBLAcceptanceTests` | M0 退出门槛、搜索器攻击、连跳、鲁棒性 |
| `CBLFrameworkTests` | 工程框架与依赖 |
| `CBLAnimationTests` | 动画数据库、搜索、过渡、脚锁、重基、运行时与上行桥 |
| `CBLPhysicsLabTests` | 纯物理 Lab：确定性、方向、台阶、斜坡网格查询 |
| `CBLCAbiCSmoke` | C ABI 头文件由 C 编译器编译 |
| `CBLKernelBench` | 单步成本、AoS 吞吐、多线程扩展性 |
| `CBLAnimationBench` | 动画 DB 构建、AABB 搜索、长时程搜索、单 tick；222 帧与 3552 帧两档 |
| `CBLPhysicsLab` | 纯物理 headless CLI；固定 tick、脚本、StateHash |
| `CBLDemo --mode physics` | 纯物理可视化：胶囊、探针、支撑点；人工观察用 |
| `CBLDemo --mode animation` | UAL1+UAL2 经典 Motion Matching、WASD/C&S、轨道相机、默认测试地形；`--no-mm` 回退硬切换 |
| `CBLAnimationLabMonkey` | 猴子测试（MM）：模拟 WASD/相机转向，校验 Idle、4 个 cardinal Walk、四种 Turn 与位移 |
| `CBLAnimationLabMonkeyRootMotion` | 猴子测试（`--rm`）：根位移消费、RM Walk 与 Turn |
| `CBLAnimationLabMonkeyCustomModel` | `--model UAL1.glb`：仍加载默认 UAL2 supplement |
| `CBLAnimationLabMonkeyStateMachine` | 猴子测试（硬切换回退）：同上 |
| `CBLAnimationLabHeadlessFullScene` | `--scene full`：完整场景加载与逐脚支撑面 trace |
| `CBLAnimationLabHeadlessCourse` | `--scene course`：地形测试场加载与推进 |
| `CBLAnimationLabTerrainProbe` | `--terrain-probe`：墙/低障碍/楼梯/坡/高台/窄梁的位移、支撑面与坡度门限 |
| `CBLAnimationLabTerrainProbeStateMachine` | 同上，硬切换状态机路径 |
| `CBLAnimationLabMovingTurnProbe` | 移动转向：W 保持移动，相机 180° 甩动，校验分档转向速率、153° 响应 ≤ 54 tick、上身先导/步频加成、方向 Walk 与 `turnMoving=0` |
| `CBLAnimationLabCameraFollowProbe` | `--camera-follow-probe`：台阶 0.18 m / 平台落差 1.2 m 的相机竖直跟随平滑，断言单 tick 位移、残余与过冲 |
| `CBLAnimationLabSprintProbe` | `--sprint-probe`：W→Shift+W→松 Shift→重新奔跑→全停，校验进入 Run/Jog Loop、膝横向/踝扭转、直接回 Walk 与 Idle 收尾 |
| `CBLAnimationLabSprintProbeStateMachine` | 同上，硬切换状态机路径 |
| `CBLAnimationLabSprintShieldProbe` | `--sprint-shield`：强制回到 Sprint 资产，循环段使用 UAL2 `Sprint_Shield_Loop`；宽站姿 one-shot 默认不播 |
| `CBLAnimationLabSprintProbeRootMotion` | `--sprint-probe --rm`：RM 资产下 Run/Jog 改输入积分，速度与生命周期仍通过 |

## 覆盖

| 类别 | 内容 |
|---|---|
| 数值 | 量子、误差预算、定点路径、黄金向量、静力接触均衡（异质法线/C>=4/力矩） |
| 状态 | 规范化状态、重锁、回滚、哈希 |
| 时间 | 物理率、提交率、tick 率矩阵 |
| 接触 | 预算、支撑帧、冲量、滑动、对等耦合 |
| 权威 | 仲裁规则、顺序独立 |
| 宿主 | 探针、扫掠、快照、端到端约束 |
| 动画接口 | `AnimGaitState`、1 tick 闩锁、脚滑比、MotionReport 桥接 |
| 动画运行时 | 57 维数据库、轨迹预测、InPlaceFacing、AABB/BruteForce、环境罚、RequiredTags、inertialization/过渡权重、脚锁、地面重基、根账本、checkpoint 回放、30/60 调度 |
| 健壮性边界 | 快照头被写坏时按空段返回（不越界）、非有限输入不得进入被动通道、各向异性主轴表按元素数解释、脚滑标志互斥位 |
| 数据 | LDF 校验与二进制往返、.cblmm 数据库往返 |

## 验收

验收条款见 [CBL架构实现规范.md](../CBL架构实现规范.md) §18；数学适用域见 [kernel-math-audit.md](Research/kernel-math-audit.md)，本轮验证与残余风险见 [math-verification.md](Research/math-verification.md)；动画场景矩阵见 [animation-industry-bugs.md](Research/animation-industry-bugs.md)。证据来源：

- `ctest --output-on-failure`
- 黄金向量与状态哈希
- Demo 诊断输出：`--trace-height`、`--trace-velocity`、`--trace-contacts`、`--trace-foot-slip`、`--trace-coupling`、`--trace-mm`

纯物理 Lab 的证据：[PhysicsLab.md](Testing/PhysicsLab.md)，含固定脚本、StateHash 和 headless 命令。

动画 Lab 的证据与人工验收清单：[AnimationLab.md](Testing/AnimationLab.md)。

## 门禁

| 门禁 | 命令 |
|---|---|
| MSVC | `Build\cbl.bat -Task all` |
| clang-cl | `Build\build-clang.bat` |
| 格式 | `Build\format-check.bat` |
| 源码模式 | `Build\lint-source-patterns.bat` |
