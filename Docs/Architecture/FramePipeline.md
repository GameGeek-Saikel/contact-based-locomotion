# 帧管线

## tick 顺序

~~~
render frame
  input sample
  fixed tick loop
    tick N
      1. Intent        = Resolve(input, state N-1)
      2. StateIntent   = ResolveSteering(Intent, view/control, state N-1)
      3. Authority     = Arbitrate(StateIntent, state N-1)
      4. Kernel.Step(state N-1, contact snapshot N-1) -> state N
      5. MotionQuery   = BuildMotionQuery(state N, trajectory, support N)
      6. Animation     = Search / Advance / Evaluate(MotionQuery) -> raw pose N + report N
      7. Reconcile     = Coupling(MotionQuery, report N, ledger) -> height request + pose adjustment
      8. Pose.Apply    = GroundRebase + FootLock -> final pose N
      9. Latch         = report N served at tick N+1
     10. Snapshot      = shape/contact snapshot N
  render interpolation final pose N-1 / N
~~~

## 频率

| 阶段 | 频率 |
|---|---|
| 输入采样 | 事件驱动 |
| Intent / Authority | 物理 tick |
| Kernel Step | 物理 tick，默认 60 Hz |
| MM 搜索 | 30 Hz，可配置 |
| 姿态求值 | 物理 tick |
| 脚锁 / 地面重基 | 物理 tick |
| 渲染 | 可变帧率，插值 |

## 1 tick 语义

| 数据 | 产生 | 生效 |
|---|---|---|
| `MotionReport N` | tick N Animation | tick N+1 Kernel |
| 高度请求 N | tick N Coupling | tick N+1 Kernel |
| 接触快照 N | tick N Kernel | tick N+1 Kernel |
| 最终姿态 N | tick N Animation | 渲染 tick N |

首 tick 的报告为空；报告过期时锚点失效，Kernel 使用自身接触。

## 渲染插值

宿主契约（渲染率高于 tick 率时必须实现）：

- 位置、朝向、骨骼在 final pose N-1 与 N 之间插值。
- 相机在渲染帧平滑。
- 动画事件在 tick 上触发。
- gameplay 查询读取 tick 快照。

参考 Demo 按固定 60 Hz 步进（`--fixed-dt`），每个渲染帧用 accumulator 补步后**直接渲染最近的
tick 姿态**，不做姿态插值：姿态与相机同频，探针、截图与回放读到的都是同一份 tick 快照，便于
逐帧复现。这条差异是参考实现的刻意选择，不是契约本身。

## 回放

回放帧包含：tick、输入、Kernel 状态、动画片段/时间/MM 帧、latent、脚锁、根偏移、Coupling 账本、校验和。

## 融合 Demo 顺序

默认 Demo（动画 Lab + CBL 内核）按本文的规范顺序执行：

~~~
输入 -> 步幅速度参考 -> 支撑相（上一 tick 的接触 + 帧标注）
     -> 力拆分（T/R/F_body）-> 净推进封顶请求加速度 -> Kernel.Step
     -> MotionQuery（内核支撑平面、步幅速度）-> Animation.Tick（脚锁默认关）
     -> Coupling（下行查询 + 上行报告 -> 1 tick 闩锁、根残差、姿态偏移、高度请求）
     -> 姿态偏移写显示姿态根 -> 显示层接地
     -> 支撑脚/漂移采样 -> 下一 tick 的探针偏移与表面速度
~~~

内核是身体位置的唯一写者；**只有粘着承载、扣掉地面阻力后的净推进力能加速身体**。动画读同一 tick 的状态与
上一 tick 的接触。接触读数带 1 tick 闩锁，`MotionReport` 同样在下一 tick 进入协同层。

## 接触面速度

脚部子碰撞体在支撑相不是静止刚体：脚相对身体向后走。融合 Demo 为每个**支撑相**探针写入
`ContactCold::SurfaceVelocity`（= 脚相对身体速度的反向），内核的被动摩擦因此作用在
**脚与地面的真实滑移**上；脚与步幅同步时摩擦为零，身体跑得比步幅快时摩擦按 μ·N 把
速度差拉回来。没有这一项，刚性体摩擦会把整个身体当成在地面上滑动，行走速度被
μ·N·dt 持续削掉。摆动脚（无支撑相）不写表面速度，按静止地面处理。

## 降级顺序

| 顺序 | 降级项 |
|---|---|
| 1 | MM 搜索率 / 候选数 |
| 2 | 远角色 IK |
| 3 | 姿态复用 |
| 4 | 共享姿势 |

物理步与近端脚锁保持固定频率。
