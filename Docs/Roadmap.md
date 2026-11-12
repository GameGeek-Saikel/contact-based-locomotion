# 路线图

当前阶段与实现顺序。

## Stage A：内核

- 接触 QP 与下采样：静力均衡 QP 已实现（`BudgetModel::Equilibrium`，可选用，固定迭代/可回放）；下采样与全局速度级 LCP 待做。
- 异质法线载荷：静力力平衡、力矩平衡、摩擦锥、C>=4 主动集已实现并验证；动态层与 QP 的统一验收待做。
- 被动能量：接触、平台、穿透修正进入能量账本。
- 几何验证：退化三角形、薄壁、动态平台、多形状包含组。
- 真实引擎宿主：UE / Unity 适配器；提供探针、扫掠、材质。
- 多形状包含组：crouch / slide / climb / swim；记录 A-1 / A-2。
- 规范与测试同步。

退出：内核测试与真实宿主 A-1–A-4 达标。

## Stage B：动画运行时（已实现主体；场景验收与调参进行中）

当前：`Animation/` + `Bridge/` + Demo 的 Motion Matching 已落地；数据库、57 维特征、AABB、inertialization、脚锁、重基、根账本与 CBLAnimationTests 已存在。剩余：真实资产侧移/转身/停止数据、完整递归长时程、回放序列化、Demo 支撑面调参、环境代理接入。

- 契约与时钟：`MotionQuery` / `MotionReport` / `MotionLedger`；60 Hz 姿态求值、30 Hz 搜索。
- 姿态单趟：根偏移、IK、形状快照在同一次求值完成。
- 数据库构建：根运动、模拟骨、接触标注、重采样、归一化、镜像、校验。
- 数据库版 MM：39 维基础特征 + 18 维环境特征、AABB 搜索、切换阈值、inertialization。
- 环境扩展：9 维足迹、障碍罚函数、height feature。
- 长时程查询：20/40/60 帧递归、查询修正。
- 数据曲线：FootSpeed、RootSpeed、Phase、接触标注。
- 脚锁：Pending / Planted / Release、两骨 IK、锚点释放。
- 地面重基：嵌入、抬升、夹紧、逐脚释放；台阶简化碰撞面 + 复杂 trace。
- 根运动制作：胶囊移动模型、轨迹导出、动画根运动贴合。
- 场景矩阵：台阶、侧移、180 pivot、急停、落地、窄梁、低 ceiling、贴墙、第一人称。
- 碰撞范围：骨骼网格、头/相机、武器通道。
- 调试与指标：选中帧、查询轨迹、脚锚、根偏移、脚滑、搜索耗时。

退出：坡/台阶/侧移/预测场景脚穿透 ≤ skin、支撑脚悬空 ≤ 2 cm、脚滑 ≤ 5%、根高度连续、数据库可回放。

## Stage B+：融合 Demo（2026-11，已落地）

默认 Demo 已经是**融合档**：动画 Lab + Motion Matching 架在 CBL 内核上，动画 Lab 与物理 Lab
收为 Demo 的两个子集。

- 位移权威在内核；**支撑脚的实际运动**是唯一驱动量，摆动脚不推进；
- 地形材质 μ 进入接触预算，作为加速度上限；
- 逐接触点力拆分（μ_s/μ_k/ρ），净推进 a_body 实测 7.06 / 4.38 / 1.67 / 1.07 m/s²；
- §13.6 比值（支撑脚动画行程）1.000（门禁 ±5%；八向 0.967–1.112），停车滑行 0.05–0.11 m；
- 逐通道锚点驱动（§4 5.4b）：主动冲量按探针份额施加在接触锚点，`TActive=Σr×J` 已输出；
  偏航积分进朝向仍是下一步（Demo 朝向目前由输入驱动）；
- 课程地形单 tick 95–105 µs（A-1 预算 0.07–0.15 ms）。

剩余：把 `MotionQuery` / `MotionReport` / `MotionLedger` 的完整契约接进这条回路（当前融合档
用 Lab 内部状态与 1 tick 接触闩锁，协同桥仍是历史路径）。契约与调度本体已在
`Cbl/Core/Coupling` 落地（量化字段、闩锁、对账、模式迟滞、高度请求），差的是宿主接线。

## Stage C：Coupling 融合

- 下行 `MotionQuery`：状态、未来轨迹、支撑面、环境。
- 上行 `MotionReport`：脚相位、锚点、根运动差、质心、质量标记。
- 根运动账本：Blended 默认；Coupled 用于 montage；Kernel / Decoupled 降级。
- 高度请求：Coupling 发请求；Kernel 扫掠后应用。
- 权限模式：迟滞、单写、传送/回滚清理。
- 过渡：PoseHistory 顺序、Inertialization 截断、montage 权限。
- 端到端：Demo 接入真实回路；保留 legacy-order 开关做 A/B。

退出：动画为空时 Kernel 继续运行；回放包含动画与账本；坡/台阶根高度连续；根运动单次应用。

## Stage D：LMM 与规模化

- LMM 训练：projector / stepper / decompressor；数据库版回归对比。
- 推理确定性：固定权重、算子顺序、浮点模式。
- LOD 与预算：搜索率、姿态复用、共享姿势；身体位移保持。
- 内存与压缩：特征、姿势、流式数据库。

## Stage E：工具与产品化

- 数据库编辑器与可视化。
- tick 对齐、脚锚、根偏移、账本视图。
- UE / Unity 动画与物理适配。
- 网络回滚：动画状态压缩、预测、校正。

## 当前实现顺序

1. ~~扩展 `Cbl/Core/Coupling` 为 Contract / Scheduler。~~ 已完成：`Contract.h` + `Scheduler.h`。
2. ~~定义 `MotionQuery` / `MotionReport` / `MotionLedger` 字段与容量。~~ 已完成，布局冻结并测试。
3. Demo support table / telemetry 接入新契约。
4. 姿态求值 60 Hz；搜索独立降频。
5. 数据库构建 + MM 搜索 + inertialization。
6. 环境特征 + 长时程查询 + 数据曲线。
7. 脚锁 -> 地面重基 -> 台阶/侧移/预测验收。
8. 根运动账本 + 高度请求 + 根运动制作。
9. 过渡顺序、montage 权限、碰撞范围。
10. LMM 压缩。
