# 动画运行时

动画运行时负责姿势选择、过渡、根运动提取、脚锁、地面重基与姿态求值。

## 实现状态

Stage B 主体已实现：引擎无关库位于 `Animation/`，协同桥位于 `Bridge/`，Demo 适配与 `--mm` 开关位于 `Demo/Animation` 与 `Demo/App/Integrated/Core/DemoRunner.cpp`。实现、数据格式、已知限制与验证命令见 [AnimationRuntime.md](../Implementation/AnimationRuntime.md)。本文保留设计契约与场景矩阵；若实现与本文有出入，以实现文档的“已知限制”为准。

## 数据

| 数据 | 内容 |
|---|---|
| 数据库帧 | 骨骼姿势、根/模拟骨、速度、接触相位、片段 ID、时间、标签、特征 |
| 曲线 | FootSpeed、RootSpeed、Phase、接触相位 |
| 查询 | 身体状态、未来轨迹、支撑平面、环境障碍、身高范围 |
| 报告 | 脚相位、脚锚、根运动差、质心、质量标记 |
| 资产校验 | 根骨轴向、绑定姿势、镜像表、接触标注 |

## 特征

| 组 | 维度 | 内容 |
|---|---|---|
| 轨迹位置 | 6 | 0.2 / 0.4 / 0.6 s，局部 (x,z) |
| 轨迹方向 | 6 | 三个时刻，局部 (x,z) |
| 左脚 | 6 | 位置 + 速度 |
| 右脚 | 6 | 位置 + 速度 |
| 髋速度 | 3 | 局部 |
| 环境足迹 | 9 | 未来 20/40/60 帧的 2D 椭圆 |
| 合计 | 36 | 27 基础 + 9 环境；可扩展脚相位、手、身高 |

每维执行 `(x - mean) / std * weight` 归一化。

## 代价与搜索

~~~
C(f) = Σ_i w_i * ((q_i - f_i) / s_i)^2 + C_env + C_transition + C_bias
C_env = Σ_j log_barrier(distance(ellipse_j, obstacle))
~~~

环境项把障碍物距离转成代价；距离接近零时罚函数快速上升。

| 搜索 | 使用场景 | 结构 |
|---|---|---|
| 暴力 + AABB | 原型、可调试 | 16 帧小盒 / 64 帧大盒 |
| PCA + KD-tree | 大规模 | 取 K 邻居，再做全代价 |
| VP-tree | 中大规模 | 近似搜索，再做全代价 |

遍历顺序固定；距离相同按帧索引升序。

## 查询与预测

| 项 | 实现 |
|---|---|
| 轨迹来源 | 胶囊移动模型 + 输入 + 碰撞约束 |
| 采样时刻 | 0.2 / 0.4 / 0.6 s；长时程可扩展 20/40/60 帧递归 |
| 查询姿态 | Character Pose 使用 PoseHistory；Continuing Pose 使用当前片段下一帧 |
| 采样率 | PoseHistory 每帧采样；快速转身与 180 pivot 依赖该采样 |
| 长时程 | 递归评估未来区间总距离，选择长区间代价最低的帧 |
| 输入延迟 | 查询使用当前输入与身体状态；搜索节流与姿态求值分离 |

## 选择与过渡

| 参数 | 作用 |
|---|---|
| 改进阈值 | 新候选代价低于当前帧的比例 |
| 忽略窗口 | 当前片段末尾与候选周围帧 |
| 冷却 | 切换后的稳定窗口 |
| 标签 | 落地、起步、停止、攀爬事件过滤 |
| 转向角度 | `TurnLeft/Right` + `Turn90/Turn180` 标签；查询带 `Turn90/Turn180` flag 时用 RequiredTags 过滤，避免 90° 与 180° 片段互相抢占 |
| 查询姿态 | Character Pose / Continuing Pose 按通道选择 |
| 过渡顺序 | Inertialization 位于 PoseHistory 之前；PoseHistory 记录最终姿势 |
| 过渡结束 | 指数衰减到可忽略后结束；不做固定时长硬 Reset（转身残余经手臂杠杆仍可能可见） |
| montage | Coupled 模式接管；事件窗口内锁定 locomotion 选择 |
| 回退 | 候选为空或资源为空时保持当前片段 |

切换使用 inertialization：记录旧姿势相对新姿势的位置/旋转偏移与速度差；偏移按半衰期衰减，速度差积分进偏移；新片段继续播放。

## LMM

| 网络 | 输入 | 输出 |
|---|---|---|
| Projector | 归一化查询 | 投影特征 + latent |
| Stepper | 特征 + latent | 特征/latent 导数 |
| Decompressor | 特征 + latent + 根 | 骨骼位置/旋转/速度/接触 |

参考实现：27 维特征、32 维 latent、ReLU MLP。环境特征扩展：36 维输入。运行时内存存网络权重；训练数据来自数据库版。

## 姿态求值

~~~
sample clip / MM frame
  -> local TRS
  -> global transforms (one traversal)
  -> root offset / ground rebase
  -> foot lock IK (batch writes)
  -> final global transforms + joint matrices
  -> shape snapshot (same traversal)
~~~

实现规则：

- 每个渲染帧执行一次完整求值。
- 根骨偏移与 IK 节点写入合并为一批，批次结束时解算一次。
- 渲染、接触探针、形状快照读取同一份最终姿势。
- 根偏移每帧从原始姿势重算，跨帧累计值为零。

## 脚锁

~~~
Swing -> Pending -> Planted -> Release -> Swing
~~~

| 状态 | 行为 |
|---|---|
| Pending | 脚接近地面；使用动画脚；准备锚点 |
| Planted | 锚点 = 接触点投影到支撑面；目标 = 锚点 + 平台速度 × dt；IK 解算 |
| Release | 锚点与动画脚距离超过阈值、支撑面角度变化、传送或片段切换时解除；inertialization 过渡回动画 |
| Swing | 使用动画脚；执行穿透保护 |

IK 规则：

- 两骨解析解（髋-膝-踝），极向量确定膝方向。
- 目标超出腿长时夹到可达范围；不自动降骨盆，脚锁锚点保持世界固定。
- 脚朝向按支撑面法线做 pitch/roll，并限制在关节范围。
- 趾/跟双接触点使用双骨 + 脚掌旋转。
- 锚点为世界坐标；根偏移改变髋位置，IK 补偿脚位置。

释放条件：

- 锚点与动画脚距离超过 `breakDistance`。
- 支撑面法线变化超过阈值。
- 根运动差超过阈值。
- 传送、回滚、片段切换。
- 移动平台锚点更新延迟。

## 地面重基

输入：

| 符号 | 含义 |
|---|---|
| `q_i, n_i` | 支撑平面点与单位法线 |
| `f_i` | 脚参考点（脚盒最低点/趾/跟） |
| `u` | 世界 up |
| `h_embed` | 姿势根竖直偏移 |
| `l_i` | 单脚抬升量 |

步骤：

1. 取已确认支撑脚；根偏移从原始姿势重算。
2. 计算 `d_i = n_i · (f_i - q_i)`，`c_i = n_i · u`。
3. 计算嵌入偏移：

~~~
h_embed = -min_i(d_i / max(c_i, eps)) - epsilon
h_embed = clamp(h_embed, -maxEmbed, 0)
~~~

4. 计算单脚抬升：

~~~
l_i = max(0, -(d_i + h_embed * c_i))
l_i = min(l_i, maxLift)
p_i = f_i + h_embed * u + l_i * n_i
~~~

5. 两骨 IK 将脚送到 `p_i`。
6. 重算 `d_i'`：
   - `d_i' < -skin`：`l_i += -d_i'`，再解一次；最多 2 次。
   - `d_i' > floatTolerance`：释放该脚，或增大 `|h_embed|`。
7. `h_embed` 写入姿势根偏移；高度请求写入 Coupling。

## 斜坡与台阶

| 场景 | 处理 |
|---|---|
| 平地 | `h_embed ≈ -epsilon`；`l_i ≈ epsilon` |
| 上坡 | `c_i < 1`；按法线换算竖直偏移；脚掌按法线旋转 |
| 下坡 | 逐脚支撑面；腿长超限的脚释放 |
| 两级台阶 | 逐脚平面；先埋到最低支撑面；低脚少抬、高脚多抬 |
| 台阶边缘 | 使用脚实际接触的平面 |
| 陡坡 | 支撑分类过滤；Kernel 摩擦锥决定滑落 |
| 移动平台 | 锚点与平面按平台速度更新 |
| 跳跃/落地 | 空中关闭重基；落地首帧 `h_embed = 0`；压缩走 landing 曲线 |
| 蹲/滑铲 | 多接触；骨盆高度由支撑多边形/COM 给出 |
| 低 ceiling / 墙 | 根偏移后执行包含扫掠与夹紧 |

## 台阶专项

| 项 | 实现 |
|---|---|
| 碰撞面 | 台阶下方放置简化平面；台阶网格使用复杂 trace 通道 |
| 逐脚查询 | 每只脚从趾/跟分别向下 trace，取实际支撑面 |
| 台阶边缘 | 使用脚实际接触的平面；脚掌前后点分别判定 |
| 两级台阶 | 逐脚平面；骨盆高度由支撑多边形/COM 给出 |
| 下行 | 预判下一落点；释放脚锁后再切换支撑 |
| 数据 | 台阶上行/下行/跨级/急停片段与接触标注 |

## 碰撞范围

| 对象 | 通道 |
|---|---|
| 身体胶囊 | Kernel 包含层；世界静态/动态 |
| 骨骼网格 | 动画层或宿主 collision channel；第一人称使用 |
| 头/相机 | 球体 trace + 输入取消 |
| 脚/腿 | 逐脚 trace；台阶与斜坡贴合 |
| 武器/装备 | query-only 通道；角色胶囊保持独立 |

## 根运动制作

~~~
胶囊移动模型 -> 手感调参 -> 录制轨迹 -> 导出轨迹
-> 动画根运动制作/修正 -> 数据库烘焙 -> Coupling 账本
~~~

动画根运动与胶囊轨迹的偏差进入 Coupling 残差账本；脚锁负责支撑相贴合。

## 报告

动画运行时输出：

- `MotionReport`：脚相位、脚锚、根运动差、质心、脚滑比、质量标记。
- `PoseAdjustment`：根偏移、脚锁目标、过渡偏移。
- `HeightRequest`：身体代理下包络目标；由支撑面与包含层偏置给出。

## 测试

| 场景 | 断言 |
|---|---|
| 平地走/跑/停 | 脚滑 ≤ 5%；根高度连续 |
| 10°–40° 上/下坡 | 脚穿透 ≤ skin；支撑脚悬空 ≤ 2 cm；根高度连续 |
| 台阶上/下 | 两脚贴面；骨盆居中；复杂 trace 与简化碰撞面对齐 |
| 台阶边缘/窄梁 | 支撑平面来自实际接触；脚掌前后点分别判定 |
| 侧移/斜向 | 45°/135° 片段可选；脚滑 ≤ 5%；根骨朝向正确 |
| 转身/起步/急停 | 切换稳定；脚锁长度在腿长范围；PoseHistory 采样连续 |
| 180 pivot | 左右 pivot 选择正确；查询方向连续 |
| 长时程预测 | 转弯/减速提前；路径跟随误差在阈值内 |
| montage/攀爬 | Coupled 模式接管；事件窗口内 locomotion 锁定 |
| 贴墙/第一人称 | 头/相机/网格碰撞通道生效；输入取消平滑 |
| 武器/装备 | query-only 通道；角色胶囊保持独立；物理力由装备通道处理 |
| 跳跃/落地 | 空中重基关闭；落地穿透 ≤ skin |
| 蹲/滑铲 | 多接触稳定 |
| 移动平台 | 脚锚跟随平台 |
| 墙/低 ceiling | 根偏移后穿透 ≤ skin |
| LOD 切换 | 身体位移一致；脚锁平滑降级 |
| 回放/回滚 | 动画状态逐位复现 |

## 实施顺序

1. 契约与时钟：`MotionQuery` / `MotionReport` / `MotionLedger`；60 Hz 姿态求值、30 Hz 搜索。
2. 数据库版 MM：构建管线、27 维特征、AABB 搜索、inertialization。
3. 环境扩展：9 维足迹、障碍罚函数、height feature。
4. 长时程查询：20/40/60 帧递归与查询修正。
5. 数据曲线：FootSpeed、RootSpeed、Phase、接触标注。
6. 脚锁：状态机、两骨 IK、锚点释放。
7. 地面重基：嵌入、抬升、夹紧、逐脚释放；台阶简化碰撞面 + 复杂 trace。
8. 根运动账本：Blended / Coupled / Decoupled；胶囊轨迹到根运动制作。
9. 碰撞范围：骨骼网格、头/相机、武器通道。
10. LMM：数据库版稳定后训练与替换。
11. LOD、回放、调试工具。

## 参考

- [Motion Matching 与 LMM](../Research/motion-matching.md)
- [动画工程](../Research/animation-engineering.md)
- [斜坡接地](../Research/grounding-and-slopes.md)
- [动画场景与已知问题](../Research/animation-industry-bugs.md)
- [协同层](Coupling.md)
