# 帧管线

## tick 顺序

~~~
render frame
  input sample
  fixed tick loop
    tick N
      1. Intent      = Resolve(input, state N-1)
      2. Authority   = Arbitrate(Intent, state N-1)
      3. Kernel.Step(state N-1, contact snapshot N-1) -> state N
      4. MotionQuery = BuildMotionQuery(state N, trajectory, support N)
      5. Animation   = Search / Advance / Evaluate(MotionQuery) -> raw pose N + report N
      6. Reconcile   = Coupling(MotionQuery, report N, ledger) -> height request + pose adjustment
      7. Pose.Apply  = GroundRebase + FootLock -> final pose N
      8. Latch       = report N served at tick N+1
      9. Snapshot    = shape/contact snapshot N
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

- 位置、朝向、骨骼在 final pose N-1 与 N 之间插值。
- 相机在渲染帧平滑。
- 动画事件在 tick 上触发。
- gameplay 查询读取 tick 快照。

## 回放

回放帧包含：tick、输入、Kernel 状态、动画片段/时间/MM 帧、latent、脚锁、根偏移、Coupling 账本、校验和。

## 当前 Demo 顺序

`Demo` 保留既有内核验收顺序：动画在 kernel Step 前求值，读取上一 tick 的 state/support，产出本 tick 探针使用的姿态；`MotionReport` 经 1 tick 闩锁在下一 tick 进入协同层。严格“先 Kernel 后 Animation”的迁移留给 Stage C，避免为动画重排扰动内核验收。

## 降级顺序

| 顺序 | 降级项 |
|---|---|
| 1 | MM 搜索率 / 候选数 |
| 2 | 远角色 IK |
| 3 | 姿态复用 |
| 4 | 共享姿势 |

物理步与近端脚锁保持固定频率。
