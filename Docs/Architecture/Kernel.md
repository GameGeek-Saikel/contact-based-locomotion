# 内核

Kernel 是身体位移的唯一写者。输入：上一 tick 状态、本 tick 意图与授权、接触快照。输出：本 tick 规范化状态。

## 单帧求解

~~~
intent -> authority -> contact budget -> impulse / friction -> integrate -> collide-and-slide
~~~

| 阶段 | 实现 |
|---|---|
| 权威 | `AuthorityGrant`：线/角动量、发力权、预算、门控 |
| 接触预算 | `BuildContactBudget`：参与集、法向载荷、摩擦容量 |
| 冲量 | `JActive` 过功率预算；`JPassive` 过摩擦锥与执行器上限 |
| 积分 | 瞬时冲量、持续加速度、隐式阻尼；位置用梯形 |
| 位移 | collide-and-slide；包含层负责非穿透 |
| 地面通道 | 内核只管"谁挡路"：宿主扫掠把**可站立面**（`n·up ≥ MaxSlopeCos`）与**能跨过去的低障碍**按地面处理、不报给 `Slide`，扫掠之后再向下探一次支撑面把身体放到面上（`DemoGroundFollowConfig`，坡度余弦与台阶高都取 `SupportPolicy` 的同名字段）。形状与几何是宿主义务（`Slide.h`），内核因此保持零几何 |

## 接触载荷模型

~~~
N_k = (m * g / C) * cos(theta_k)
~~~

法向 / 切向分解：驱动沿切平面 `t` 施加，重力切向分量由 `g·t_z` 前馈抵消，请求先按静摩擦锥封顶；支撑只做法向约束（规范 §9.4.1）。

适用域：平地、单一坡面、法线方向一致的接触集。异质法线、台阶边缘、多材质接触由 Stage A 的约束求解扩展：

~~~
Σ (N_k n_k + t_k) = m g e_z
Σ r_k × (N_k n_k + t_k) = 0
||t_k|| <= mu_k N_k
~~~

数学审计与验证矩阵见 [kernel-math-audit.md](../Research/kernel-math-audit.md)；Stage A 静力均衡 QP 与残余风险见 [math-verification.md](../Research/math-verification.md)。

## 保证

| # | 保证 | 证据 |
|---|---|---|
| K1 | 相同输入序列产生相同状态序列 | 回放、黄金向量、tick 率矩阵 |
| K2 | 状态为值语义；`Step` 为纯函数 | 静态检查、回滚测试 |
| K3 | 物理更新率恒定；提交率与渲染帧率独立 | `StepSchedule` |
| K4 | 摩擦角决定站/滑 | 接触预算与坡面验收 |
| K5 | 内核链接闭包包含 CNL 与 xxHash | 配置期依赖检查 |
| K6 | 状态布局与 C ABI 稳定 | POD 断言、C ABI 测试 |

## 对 Coupling 的接口

下行：

- 身体状态：位置、速度、朝向、角速度、模式、接触摘要。
- 接触几何：支撑平面、法线、点、置信度、材质、载荷份额。
- 未来轨迹：0.2 / 0.4 / 0.6 / 0.8 / 1.0 / 1.2 s 六段采样。

上行：

- 高度请求：身体代理下包络目标。
- 脚相位与锚点：接触预算与锚点驱动输入。
- 修正请求：teleport、网络修正、根运动差。

## 当前实现

| 能力 | 位置 |
|---|---|
| 规范化状态、时间、积分 | `Cbl/Core/Physics`、`Cbl/Core/Time` |
| 接触预算、求解、支撑帧 | `Cbl/Core/Contacts` |
| collide-and-slide、台阶、teleport | `Cbl/Core/Contacts/Slide` |
| 权威仲裁、输入归并、冲量档 | `Cbl/Core/Locomotion` |
| LDF 加载/烘焙 | `Cbl/Core/Data` |
| 六足切片 | `Test/Morphology/HexapodTest.cpp` |
| 接触 QP、多形状包含组 | Stage A 计划 |

规范条款见 [CBL架构实现规范.md](../../CBL架构实现规范.md)；模块与依赖见 [KernelArchitecture.md](../KernelArchitecture.md)；数值口径见 [NumericModel.md](../NumericModel.md)；数学审计见 [kernel-math-audit.md](../Research/kernel-math-audit.md)。
