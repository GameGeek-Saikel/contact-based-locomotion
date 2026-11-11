# 移动状态权威

输入不是位移权威；输入只产生 `MotionIntent`。身体速度、支撑脚和冲量由移动状态与接触状态决定。

## 分层

| 层 | 数据 | 规则 |
|---|---|---|
| 输入 | `MotionIntent` | wish 方向、起步/停止、冲刺、转向意图；不含速度权威 |
| 移动状态 | `MovementAuthority` | 身体速度、主支撑脚、接触时间、支撑脚模型速度 |
| 约束 | 支撑脚 | 接地期间接触点世界位置不动；腾空只保留惯性 |
| 求解 | Kernel | 支撑脚约束 → 请求速度 → 摩擦/功率预算 → 冲量 |
| 动画 | 1× | Walk/Jog/Run 按 authored 采样，不做速度距离匹配 |

## 支撑约束

单支撑：

~~~text
v_body = -v_foot_model
J = m * (v_body - v_current)
~~~

双支撑不能同时满足两个不同的脚速时，按主发力脚（载荷/意图同侧）优先；副脚由脚锚点/IK 吸收残差，不把两只脚速度做平均。

腾空：

~~~text
v_requested = v_current
~~~

不额外加速，也不让速度伺服在无接触时改变速度。

## 前摇

发力前摇由 `StanceTicks * dt` 驱动：

~~~text
charge = clamp01(t_contact / t_charge)
~~~

不用输入保持时间。脚离地 charge 归零。

## 基准

平地、中等摩擦 `mu = 1.0` 是验收基准；其它材质作为参数变化，不改变支撑约束。

## 迁移顺序

1. 删除 `Movement.RequestedVelocity` 的权威作用；
2. Walk/Jog/Run 全部 1×；
3. 双支撑主脚约束 + 副脚锚点/IK；
4. 探针门禁改为测脚不滑与移动状态；
5. 文档、全量测试、clang 门禁。
