# 协同层

Coupling 连接 Kernel 与 Animation，负责契约、固定 tick 调度、权限账本与修正预算。

## 契约

### 下行

~~~cpp
struct MotionQuery {
    uint64_t Tick;
    float    DeltaSeconds;

    Vec3     Position;
    Vec3     Velocity;
    float    Yaw;
    float    YawRate;
    uint32_t Mode;
    uint32_t Grounded;

    TrajectorySample Trajectory[6];
    SupportPlane     Supports[MaxChannels];
    uint32_t         SupportCount;

    EnvironmentProxy Environment[MaxEnvironmentProxies];
    uint32_t         EnvironmentCount;

    // 宿主覆盖候选标签：非零时运行时跳过 Walk 规则，按 all-of / none-of 过滤。
    uint32_t RequiredClipTags;
    uint32_t ExcludedClipTags;
    uint32_t MaxCandidateFrameOffset;

    float    Gravity;
    float    TimeScale;
    uint32_t AuthorityMode;
    uint32_t Flags;
};
~~~

`MotionQueryFlagLockSelection` 表示当前帧已满足宿主候选标签时可以跳过周期性搜索；阶段变化必须用 `RequestSearch` / `CancelTransition` 的 ForceSwitch 越过它。Animation Lab 的奔跑用这三个字段表达 Run/Jog Loop 候选；Loop 不锁单片段，有 Run/Jog 起止时再表达 Enter/Exit 的起点窗口。

### 上行

~~~cpp
struct MotionReport {
    uint64_t Tick;

    FootChannel Channels[MaxChannels];
    uint32_t    ChannelCount;

    Vec3  RootDelta;      // 角色局部，m
    float RootDeltaYaw;   // rad，本 tick 动画根的朝向增量
    float RootBoneYawOffset; // rad，根骨前向与代理前向的夹角，[-π, π]

    Vec3     BalanceProjection;
    float    MinFootHeight;
    float    FootSlipRatio;  // 支撑脚滑移速度 / 身体水平速度
    uint32_t QualityFlags;
};
~~~

### 账本

~~~cpp
struct MotionLedger {
    uint32_t Mode;
    uint32_t ModeTicks;
    Vec3     RootResidual;
    float    RootResidualYaw;
    float    ResidualDecay;
    float    MaxResidual;
    uint32_t Flags;
};
~~~

环境代理：2D 足迹椭圆、障碍物距离、height 范围由宿主/场景查询写入 `EnvironmentProxy`；Animation 用其计算障碍罚函数。字段：中心点、2D 半轴、垂直范围、代理类型、置信度。

三个容易混淆的量：

| 字段 | 含义 | 用途 |
|---|---|---|
| `RootDelta` / `RootDeltaYaw` | 本 tick 动画**根位移/根朝向增量** | 根运动账本对账、RM 宿主消费 |
| `RootBoneYawOffset` | **根骨朝向与代理朝向的夹角**（不是增量） | 桥接到 `AnimGaitState::RootBoneDelta`，驱动 §13.3 的 50° 原地转身判定 |
| `FootSlipRatio` | 支撑脚世界锚点的逐 tick 滑移速度 ÷ 身体水平速度（0 = 完全锁定） | 诊断滑步；§13.6 的每秒累计比值仍在 `Cbl/Core/Coupling/FootSlip.h` |

用 `RootDeltaYaw` 去填 `RootBoneDelta` 是错的：50°/tick 在 60 Hz 下等于 3000°/s，阈值永远不会触发。

契约字段采用 POD、固定容量、统一量化域。版本号随契约发布。

### 接触面速度（宿主 → 内核）

`DemoProbePosition::SurfaceVelocity`（内核系，1/2^16 m/s）与 `ContactCold::SurfaceVelocity`
同一语义：宿主给出脚相对身体的运动速度的反向，`StepDemoHostCharacter` 在本步快照写入后
把它叠加到该探针的接触上。融合 Demo 用它把“支撑脚是传送带”这一事实交给内核，摩擦因此
作用在真实滑移上，而不是把身体当成在地面上滑动。移动平台的表面速度走同一条字段。

## 时间线

~~~
tick N
  Kernel.Step uses contact snapshot N-1
  Animation.Tick produces MotionReport N
  Coupling.Latch(MotionReport N)
tick N+1
  Kernel uses MotionReport N
~~~

| 数据 | 延迟 |
|---|---|
| MotionReport | 1 tick |
| HeightRequest | 1 tick |
| ContactSnapshot | 1 tick |
| MotionQuery | 0 tick |

## 权限模式

| 模式 | 身体位移 | 动画根运动 |
|---|---|---|
| `Kernel` | Kernel | 姿态偏移 |
| `Blended` | Kernel | 有界姿势偏移与小速度请求 |
| `Coupled` | Kernel 裁决 | 根运动请求 |
| `Decoupled` | Kernel | 姿态偏移 |

默认模式：`Blended`。模式切换采用迟滞；切换 tick 写入单一权限。

## 根运动

~~~
animDeltaWorld = RotateYaw(body.Yaw, report.RootDelta)
kernelDelta    = stateN.Position - stateN-1.Position
residual       = animDeltaWorld - kernelDelta
~~~

| 模式 | 处理 |
|---|---|
| Blended | residual × k 写入姿势偏移；余量按半衰期衰减 |
| Coupled | animDeltaWorld 转为 MotionRequest；Kernel 积分并扫掠 |
| Kernel / Decoupled | residual 写入姿势偏移 |

`
residual = clampLength(residual, maxResidual)
if |residual| > maxResidual:
    flags |= Clamped
    releaseFootLocks()
`

## 高度请求

~~~
supportHeight = Σ w_i * planeHeight_i / Σ w_i
bodyBottom    = state.Position.z - proxyHalfHeight
delta         = supportHeight + proxyOffset - bodyBottom
delta         = clamp(delta, -maxDrop, maxStep) * rate * dt
HeightRequest = { delta, priority, flags }
~~~

Kernel 在包含层扫掠后应用高度请求。动画根偏移 `h_embed` 写入姿态空间；高度请求写入身体空间。两条路径独立。

## 降级

| 场景 | 处理 |
|---|---|
| 动画资源为空 | 程序化姿态；Kernel 全权；标记 fallback |
| 候选为空 | 保持当前片段；降低质量标记 |
| 预算超限 | 降低搜索率 / LOD；物理步保持 |
| 数据越界 | 保持上一有效值；清脚锁；标记质量 |
| 传送 / 回滚 | 清账本、脚锁、过渡；重新 latch |
| 网络修正 | Kernel 模式；释放锚点；平滑回正 |

## 测试

| 测试 | 断言 |
|---|---|
| 契约布局 | sizeof / offset / POD |
| 1 tick 闩锁 | 首 tick 空；N 的报告在 N+1 可见 |
| 根运动残差 | Blended 只应用有界部分 |
| 高度请求 | 夹紧、丢弃、扫掠后应用 |
| 权限切换 | 迟滞；切换 tick 单写 |
| 脚锚失效 | 超时、传送、低置信时释放 |
| 回放 | 动画状态与账本逐位复现 |

## 现有代码

| 现有 | 角色 |
|---|---|
| `Cbl/Core/Coupling/Coupling.h` | `AnimGaitState` / `CouplingLatch` / `PoseOffsetLedger` 种子 |
| `Bridge/MotionCoupling.*` | `Anim::MotionReport` → `AnimGaitState` 的量化/轴序桥 |
| `Cbl/Core/Coupling/FootSlip.h` | 脚滑比 |
| `AnimationPlayer` | 采样、批处理、根偏移 |
| `ApplyPoseReturn` | 根骨偏移原型 |

实现顺序：契约与时钟 -> 高度请求与根运动残差 -> MM / 脚锁 / 地面重基。
