# Motion Matching 与 LMM

外部证据与设计参考。

## Motion Matching

For Honor / GDC 2016 将 Motion Matching 带入商业游戏。GameAnim 的现场报道描述其选择方式为 "a ridiculously brute-force approach to animation selection"：系统评估角色当前处境、候选运动带来的未来位置、以及输入期望的未来位置。

来源：
- <https://www.gameanim.com/2016/05/03/motion-matching-ubisofts-honor/>
- <https://www.gdcvault.com/play/1023280/Motion-Matching-and-the-Road>

### 数据库

每个动画片段按固定采样率切帧。每帧存储骨骼姿势、根/模拟骨、速度、接触相位、片段 ID、时间、标签、特征向量。

### 特征

参考实现（Holden 的 Motion-Matching 仓库）使用 27 维 locomotion 特征：

| 组 | 维度 |
|---|---|
| 左脚位置 | 3 |
| 右脚位置 | 3 |
| 左脚速度 | 3 |
| 右脚速度 | 3 |
| 髋速度 | 3 |
| 轨迹位置（20/40/60 帧） | 6 |
| 轨迹方向（20/40/60 帧） | 6 |

参考实现以 60 Hz 采样；20/40/60 帧对应 0.33/0.67/1.0 s。本项目采用 6 段 0.2–1.2 s（0.2/0.4/0.6/0.8/1.0/1.2）。

特征按维归一化：`(x - mean) / std * weight`。

### 搜索

参考实现使用两级 AABB：每 16 帧一个小盒、每 64 帧一个大盒。查询先与盒距离比较，超过当前最优则跳到下一盒；盒内逐帧计算平方距离。

UE Pose Search 提供 Brute Force、PCAKDTree、VPTree 三种模式。PCAKDTree 先取 K 个邻居，再做全代价。

### 环境感知

Environment-aware Motion Matching（ACM TOG 2025）在标准特征外加入 9 维环境特征：

- 20/40/60 帧未来位置上的 2D 椭圆足迹。
- 椭圆到障碍物的距离，经 log-barrier 转为代价。
- height feature 记录椭圆垂直范围，用于低 ceiling、跳跃、蹲伏。
- 参考实现总特征 36 维；本项目运行时扩展到 57 维（39 基础 + 18 环境，6 段 × 3），环境权重默认 5。
- 根运动由动画驱动；独立目标轨迹配合 foot lock。

来源：<https://ar5iv.labs.arxiv.org/html/2510.22632>，DOI 10.1145/3763334。

### 长时程查询

Long-Horizon Motion Matching（IEEE Access 2023）递归评估多个未来层级，最小化更长区间的总距离；查询由用户路径修正，处理速度/方向突变。

来源：<https://hanyang.scholarworks.kr/handle/2021.sw.hanyang/182533>，DOI 10.1109/ACCESS.2023.3240589。

### 选择与过渡

参考实现参数：

| 参数 | 值 |
|---|---|
| `ignore_range_end` | 20 帧 |
| `ignore_surrounding` | 20 帧 |
| 搜索节流 | `search_timer` |

UE Pose Search 提供 Pose Jump Threshold Time、Pose Reselect History、Search Throttle Time、Blend Time、Use Inertial Blend。

切换过渡使用 inertialization：记录旧姿势相对新姿势的偏移与速度；偏移按半衰期衰减；新片段继续播放。

## LMM

论文：Holden et al., *Learned Motion Matching*, ACM TOG 39(4), SIGGRAPH 2020。DOI: <https://doi.org/10.1145/3386569.3392440>。
项目页：<https://theorangeduck.com/page/learned-motion-matching>。
代码：<https://github.com/orangeduck/Motion-Matching>。

项目页说明：LMM 使用三个网络替换 Motion Matching 的三个组件；运行时内存保存网络权重，动画数据存放在训练集中。

| 组件 | 输入 | 输出 |
|---|---|---|
| Projector | 归一化查询 | 投影特征 + latent |
| Stepper | 特征 + latent | 导数；`x += dt * dx` |
| Decompressor | 特征 + latent + 根 | 骨骼位置/旋转/速度/接触 |

参考实现：27 维特征、32 维 latent、ReLU MLP。环境感知扩展使用 36 维输入；本项目数据库为 57 维，LMM 设计同步采用该维度。

## 工业实现

| 产品 | 公开事实 | 来源 |
|---|---|---|
| For Honor（Ubisoft，2016） | 暴力搜索；轨迹匹配；高频切换；蓝/红轨迹调试视图 | <https://www.gameanim.com/2016/05/03/motion-matching-ubisofts-honor/> |
| The Last of Us Part II（Naughty Dog，2021） | 从传统系统切换到 Motion Matching | <https://www.gdcvault.com/play/1027118/> |
| EA Sports | *Motion Matching at EA: Five Years Later*：算法稳定，工程重点在数据、工具、性能 | <https://www.gdcvault.com/play/1028821/Animation-Summit-Motion-Matching-at> |
| UE5 Pose Search | Schema + Database；Trajectory/Pose Channel；Brute Force/PCAKDTree/VPTree；Warping；调试工具 | <https://dev.epicgames.com/documentation/en-us/unreal-engine/motion-matching-in-unreal-engine> |
| VR 朝向预测 + MM（Ponton et al., CGF 2022） | 网络估计身体朝向；朝向/速度/旋转进入 MM 特征 | <https://ar5iv.labs.arxiv.org/html/2209.11478> |
| Environment-aware MM（TOG 2025） | 2D 椭圆足迹、障碍罚函数、height feature、36 维特征 | <https://ar5iv.labs.arxiv.org/html/2510.22632> |
| Long-Horizon MM（IEEE Access 2023） | 递归未来层级、总距离最小、查询修正 | <https://hanyang.scholarworks.kr/handle/2021.sw.hanyang/182533> |

## 设计结论

- Motion Matching 负责姿势选择。
- 脚锁、地面重基、根运动账本由动画工程层实现。
- LMM 是数据库版的压缩与替代；数据库版为训练与回归基准。
- 数据库质量决定 Motion Matching 上限：根运动、模拟骨、接触标注、镜像、归一化、校验构成构建管线。
- 过渡使用 inertialization。
- 搜索率与姿态求值率分离：搜索 30 Hz，姿态 60 Hz。
- 环境碰撞进入代价函数：2D 足迹 + 障碍罚函数 + height feature。
- 预测使用长时程查询：多级未来区间 + 查询修正。
- 台阶、侧移、180 pivot 作为独立数据与验收场景。
