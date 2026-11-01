# 内核数学审计

本文件审计 `Cbl/` 的数学假设、误差界与适用域。

## 1. 状态与量化

| 量 | 量子 | 误差界 |
|---|---|---|
| 位置 | 1/4096 m | 单次 `q/2`；残差小于一个量子 |
| 速率 | 1/65536 m/s | 单次 `q/2`；方向重建损失由残差回灌补偿 |
| 方向 | Q0.15 | 逐轴 `q/2`；模长误差逐轴累积 |
| 力 | 1/1024 N | 仅宿主诊断/回放；求解器用未量化 double，避免轻角色漂移 |

证据：`Test/Consistency/ErrorBudgetTest.cpp`。

## 2. 积分

梯形位置更新：

~~~
p1 = p0 + 0.5 * (v0 + v1) * dt
~~~

恒定加速度下：

~~~
v1 = v0 + a * dt
p1 = p0 + v0 * dt + 0.5 * a * dt^2
~~~

结果与解析解一致。隐式阻尼 `v1 = v0 / (1 + k dt)` 的位置更新为二阶精度。证据：`ErrorBudget.FreeFallBiasIsOnlyQuantization`、`IntegratorTermsTest`。

## 3. 能量投影

动能变化：

~~~
ΔE = J·v + |J|^2 / (2m)
~~~

预算 `B = P dt`。缩放 `J' = α J`：

~~~
α (J·v) + α^2 |J|^2 / (2m) <= B
~~~

求正根：

~~~
α = (-L + sqrt(L^2 + 4QB)) / (2Q)
L = J·v
Q = |J|^2 / (2m)
~~~

当前路径覆盖主动冲量。扩展验证覆盖被动接触、移动平台、穿透修正。证据：`EnergyBudget.cpp`、`NoSpeedGainTest.cpp`。

## 4. 接触载荷

代码公式：

~~~
N_k = (m * g / C) * cos(theta_k)
~~~

C 为参与接触数。求和：

~~~
Σ N_k = m * g * (1/C) Σ cos(theta_k)
~~~

| 条件 | 结果 |
|---|---|
| 平地 | `Σ N = m g` |
| 单一坡面 | `Σ N = m g cos(theta)` |
| 异质法线 | `Σ N = m g * mean(cos(theta_k))` |

两接触示例：`theta_1 = 0°`、`theta_2 = 60°`、`C = 2`：

~~~
N_1 = 0.5 m g
N_2 = 0.25 m g
Σ N = 0.75 m g
竖直法向分量 = 0.5 m g + 0.125 m g = 0.625 m g
~~~

剩余竖直载荷由摩擦分量承担；当前分配按 `1/C` 规则给出，平衡求解列入 Stage A。

静力平衡条件：

~~~
Σ (N_k n_k + t_k) + m g (-e_z) = 0
Σ r_k × (N_k n_k + t_k) = 0
||t_k|| <= mu_k N_k
~~~

当前实现按 `1/C` 分配法向载荷，配合逐点摩擦锥；单坡/平地与解析解一致。异质法线、台阶边缘、多材质接触由 Stage A 的约束求解扩展。

扩展求解目标：

~~~
minimize    Σ ||N_k - N_k^0||^2
subject to  Σ (N_k n_k + t_k) = m g e_z
            Σ r_k × (N_k n_k + t_k) = 0
            ||t_k|| <= mu_k N_k
            N_k >= 0
~~~

证据：`Test/Contact/ContactBudgetTest.cpp` 的平地与单坡用例。异质法线解析用例列为 Stage A 验证项。

## 5. 多接触摩擦

当前路径：

- 逐点摩擦锥投影。
- 主动切向冲量按静力锥容量分摊扣减。
- `C <= 3` 使用直接加总 + 逐点锥投影。
- `C >= 4` 的 QP 列入 Stage A。

验证项：

| 项 | 目标 |
|---|---|
| 多接触互补 | 法向冲量、切向冲量、分离条件满足互补 |
| 力矩平衡 | 接触力旋量对质心合力矩为零 |
| 各向异性锥 | 椭圆锥边界解析对照 |
| 接触数变化 | 载荷与摩擦容量连续 |

## 6. 几何与扫掠

| 形状 | 当前路径 |
|---|---|
| Sphere | 解析扫掠 |
| Capsule | 解析扫掠 |
| Box | OBB↔三角面精确扫掠 |
| ConvexHull | 支撑函数 + 扫掠 |
| TriangleMesh | 三角面精确测试 |

扩展验证：退化三角形、薄壁、尖锐边、动态平台、多形状包含组。

## 7. 确定性

| 路径 | 承诺 |
|---|---|
| 定点 | 跨平台逐位一致；黄金向量 |
| 浮点 | 同二进制、同平台逐位可复现 |
| 回放 | 状态哈希、帧字节、回滚 |

## 8. 验证矩阵

| 性质 | 当前证据 | 扩展验证 |
|---|---|---|
| 量化误差 | ErrorBudget；法向力改走未量化 double 后 0.1–1e6 kg 静置漂移为 0 | 极端坐标、域外质量 |
| 积分精度 | FreeFall、IntegratorTerms；零/非法步长失败关闭 | 变加速度、强阻尼 |
| 能量预算 | NoSpeedGain、EnergyLedgerIdentity | 被动接触、平台、修正的统一账本 |
| 单坡摩擦 | ContactBudget、ContactEquilibrium.SingleSlope | 混合材质、各向异性 |
| 多接触 | ImpulseSolve；ContactEquilibrium 的异质法线/C=8 静力扳手 | 全局速度级 LCP、角动量 |
| 扫掠 | HostAnalytic | 任意三角汤、动态形状 |
| 确定性 | GoldenVector、Replay；输入归并固定点累加 | 跨平台定点接触 |

## 9. 结论

当前内核在定义模型与既有测试域内满足量化/积分误差界，单坡/平地接触与解析解一致。Stage A 的**静力**接触均衡已实现为 `BudgetModel::Equilibrium`（异质法线、C>=4、力/力矩平衡与摩擦锥，残差 <= 1e-6）；它目前是可选项，默认仍为 `LoadShare`，动态层尚未与 QP 载荷统一验收。全局速度级 LCP、接触力矩驱动角动量、定点接触 QP、全几何误差界仍未声明，详见 [math-verification.md](math-verification.md)。
