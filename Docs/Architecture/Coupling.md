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
    float RootBoneYawOffset; // rad，根骨前向相对**绑定姿势**根骨前向的偏航，[-π, π]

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
| `RootBoneYawOffset` | **根骨朝向相对绑定姿势根骨朝向的偏航**（不是增量；代理前向由资产的绑定根骨给出，不是硬编码模型 +Z） | 桥接到 `AnimGaitState::RootBoneDelta`，驱动 §13.3 的 50° 原地转身判定 |
| `FootSlipRatio` | 支撑脚世界锚点的逐 tick 滑移速度 ÷ 身体水平速度（0 = 完全锁定） | 诊断滑步；§13.6 的每秒累计比值仍在 `Cbl/Core/Coupling/FootSlip.h` |

用 `RootDeltaYaw` 去填 `RootBoneDelta` 是错的：50°/tick 在 60 Hz 下等于 3000°/s，阈值永远不会触发。
### 位移来源与原地片段

MotionReport 的位移有两个来源，由 `DeltaSource` 标明：

| 来源 | 字段 | 含义 |
|---|---|---|
| `RootMotion` | `RootDelta`（角色局部，三维） | 片段提取了根运动（RM / montage），账本按它三维对账 |
| `DistanceCurve` | `DistanceDelta`（沿角色前向，标量） | 原地片段 + 距离匹配：动画没有根位移，用距离曲线推进量对账；**只对账水平**，竖直交给地面重基 |

原地片段直接拿 `RootDelta` 对账会把“身体自己的位移”当成残差（实测走 1.07 m/s 时残差恒为
1.8 cm/tick），姿态偏移会被推满到上限。参考 Demo 的 Walk/Jog 都是原地片段，因此默认走
`DistanceCurve`；`--rm` 资产走 `RootMotion`。距离曲线与代码位移的差就是 §13.6 的滑移来源。

### 高度请求的边界

参考 Demo 的身体高度由**包含层扫掠**直接解析：胶囊在接触面上滑动/抬升，扫掠结果就是身体的
下包络。`CouplingScheduler` 仍然逐 tick 产出 `HeightRequest`（`--trace-coupling` 可见），
但 Demo **不二次应用**它——同一条支撑几何上再叠一次高度请求会与扫掠互相拉扯。该字段供
没有包含层扫掠的宿主使用：宿主在扫掠后按 `Delta` 调整身体代理高度。


契约字段采用 POD、固定容量、统一量化域。版本号随契约发布。

上面两段是**语义形状**（动画侧的 `Anim::MotionQuery` / `Anim::MotionReport` 就是它）。
跨层传输的是内核侧定标整数版本：`Cbl/Core/Coupling/Contract.h` 的 `MotionQuery` /
`MotionReport` / `MotionLedger` / `HeightRequest`。位置 1/4096 m、速度 1/65536 m/s、
角度 1/65536 rad、方向 Q0.15、比例 Q1.15；朝向用单位向量表达，内核不引入三角函数。
桥接负责轴序、空间与量化（`Bridge/MotionCoupling.*`）。

### 接触面速度（宿主 → 内核）

`DemoProbePosition::SurfaceVelocity`（内核系，1/2^16 m/s）与 `ContactCold::SurfaceVelocity`
同一语义：宿主给出脚相对身体的运动速度的反向，`StepDemoHostCharacter` 在本步快照写入后
把它叠加到该探针的接触上。融合 Demo 用它把“支撑脚是传送带”这一事实交给内核，摩擦因此
作用在真实滑移上，而不是把身体当成在地面上滑动。移动平台的表面速度走同一条字段。

## 时间线

~~~
tick N
  Kernel.Step uses contact snapshot N-1 与 served report N-1
  Animation.Tick produces MotionReport N
  Coupling.Latch(MotionReport N)
  Coupling.Reconcile(MotionQuery N, MotionReport N)
tick N+1
  Kernel uses MotionReport N
~~~

| 数据 | 延迟 |
|---|---|
| MotionReport | 1 tick |
| HeightRequest | 1 tick |
| ContactSnapshot | 1 tick |
| MotionQuery | 0 tick |

## 调度器

`CouplingScheduler`（`Cbl/Core/Coupling/Scheduler.h`）是协同层的唯一执行点，逐 tick 三步：

| 步骤 | 调用 | 语义 |
|---|---|---|
| 1 | `Serve()` | 返回**最近一次** `Latch` 的产出。规范顺序是求解先于动画：tick N 求解读到 tick N-1 的报告；首 tick 全零 |
| 2 | `Latch(report N)` | 把本 tick 报告发布给 tick N+1（求解层下一次 `Serve()` 即可读到） |
| 3 | `Reconcile(query N, report N, config)` | 模式迟滞、根残差、姿态偏移与高度请求 |

对账口径：

~~~text
kernelDelta    = query.Position - previousQuery.Position
animDeltaWorld = R(facing) * (report.DeltaSource == RootMotion ? report.RootDelta : report.DistanceDelta)
residual       = clampLength(animDeltaWorld - kernelDelta, MaxResidual)   # DistanceCurve 时竖直分量为 0
~~~

| 模式 | 姿态偏移 |
|---|---|
| Kernel / Decoupled | `PoseOffset = residual` |
| Blended | 低通到 `residual * gain`（衰减因子由宿主按 `2^(-dt/halfLife)` 换算成 Q1.15） |
| Coupled | 不写偏移，置 `CoupledRequest` |

残差被裁剪、报告过期、传送/回滚与模式切换都置 `ReleaseFootLocks`，宿主据此清脚锚与过渡。
传送/回滚 tick 的上行报告属于旧位置，不参与对账；位置基准按传送后的查询重新播种。

高度请求取**已确认**支撑平面的等权高度：

~~~text
supportHeight = mean(plane.PointZ)                      // 仅 Flags 含 Confirmed 的平面
bodyBottom    = query.PositionZ - ProxyHalfHeight
delta         = clamp(supportHeight + ProxyOffset - bodyBottom, -MaxDrop, +MaxStep) * HeightRatePerTick
~~~

账本、高度请求与对账结果的事件位是 `CouplingEvent`：`ModeSwitched`、`ResidualClamped`、
`ReleaseFootLocks`、`CoupledRequest`、`HeightClamped`、`LedgerReset`、`StaleReport`、
`NoSupport`。`MotionLedger::Flags` 只含**本 tick** 的事件，不是累计历史。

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
| `Cbl/Core/Coupling/Contract.h` | 量化 `MotionQuery` / `MotionReport` / `MotionLedger` / `HeightRequest` 契约（布局冻结） |
| `Cbl/Core/Coupling/Scheduler.h` | `CouplingScheduler`：报告闩锁、根运动对账、模式迟滞、高度请求 |
| `Cbl/Core/Coupling/Coupling.h` | `AnimGaitState` / `CouplingLatch` / `PoseOffsetLedger` |
| `Bridge/MotionCoupling.*` | 双向桥：内核 `MotionQuery` → `Anim::MotionQuery`、`Anim::MotionReport` → 内核 `MotionReport`、姿态修正写根骨；`ProjectGaitState` 把 `MotionReport` 投影成 `AnimGaitState`（单一上行数据源） |
| `Cbl/Core/Coupling/FootSlip.h` | 脚滑比 |
| `AnimationPlayer` | 采样、批处理、根偏移 |
| `ApplyPoseReturn` | 根骨偏移原型 |

实现顺序：契约与时钟 -> 高度请求与根运动残差 -> MM / 脚锁 / 地面重基。
