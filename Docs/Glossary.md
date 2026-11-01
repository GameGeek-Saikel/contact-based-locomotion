# 术语

仓库术语与缩写。

| 术语 | 含义 |
|---|---|
| CBL | Contact-Based Locomotion；本项目名称 |
| LDF | Locomotion Description Format；移动描述数据包 |
| ECS | Entity-Component-System；内核交付契约 |
| ABI | Application Binary Interface；C ABI 门面 |
| CanonicalState | 规范化位移状态；48 字节定标整数 |
| MomentumState | 规范中的状态名；实现类型 `Physics::CanonicalState` |
| AuthorityGrant | 位移权威：线/角动量、发力权、预算、门控 |
| POD | 可平凡复制、标准布局、纯数据 |
| SoA / AoS | 数组的结构体 / 结构体数组 |
| QP | Quadratic Programming；接触力最小二乘 + 锥约束 |
| CCD | Continuous Collision Detection；宿主扫掠查询 |
| tps | ticks per second；状态提交率 |
| Hz | 物理更新率 |
| A-1…A-4 | 性能指标 |
| P0…P3 | 同屏角色分级 |
| MM | Motion Matching；姿势选择 |
| LMM | Learned Motion Matching；网络版压缩/替代 |
| Foot lock | 支撑相脚锚定 + IK |
| Ground rebase | 先埋后抬；姿势空间接地 |
| Inertialization | 偏移 + 速度衰减过渡 |
| MotionQuery | Coupling 下行查询 |
| MotionReport | Coupling 上行报告 |
| MotionLedger | Coupling 权限与残差账本 |
| Blended / Coupled / Decoupled | 协同权限模式 |
