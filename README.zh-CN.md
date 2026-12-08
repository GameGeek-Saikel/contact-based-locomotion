# Contact-Based Locomotion（CBL）

<p align="center">
  <img src="Docs/Assets/readme/architecture-cbl-zh.svg" alt="CBL 架构：编写、运行时、验证" width="100%"/>
</p>

CBL 是一套接触冲量移动架构。移动设计师按动画、肢体与接触索引编写一条带符号接触行：摩擦
需求、起始延迟、以 N·s 计的前向冲量，以及带符号发放曲线。确定性内核把活动行解析为逐肢
plant，发放带符号冲量，在移动输入退休时以一重力制动，施加单一摩擦锥，并积分水平位移。
身体速度是已发放净冲量的积分，不是控制器伺服的目标。

## 当前可用

| 产品面 | 状态 | 范围 |
|---|---|---|
| Demo，纯物理 | 支持 | `--mode physics` 在平地、斜坡与楼梯上播放一个 UAL 片段，覆盖轴向、斜向与横向楼梯步态。内核拥有位移；宿主探测鞋底、锚定支撑脚并解腿。 |
| 参数工作台 | 支持 | 导入 UAL 片段、分析接触与运动、编写接触行、烘焙并检查驱动库、预览 CBL 回放。 |
| Demo，融合 / 动画 | 实验 | 能构建并启动，与纯物理共用同一个二进制，但不在验收套件内。 |
| 内核与协同 | 支持 | 定点驱动、接触预算、摩擦锥、过渡制动、能量账本、回放哈希。 |

## 截图

<table width="100%">
  <tr>
    <td width="33%" align="center"><img src="Docs/Assets/readme/demo-pure-physics-flat-1280.png" alt="纯物理平地调试界面" width="100%"/></td>
    <td width="33%" align="center"><img src="Docs/Assets/readme/demo-pure-physics-slope-1280.png" alt="纯物理斜坡调试界面" width="100%"/></td>
    <td width="33%" align="center"><img src="Docs/Assets/readme/demo-pure-physics-stairs-1280.png" alt="纯物理楼梯调试界面" width="100%"/></td>
  </tr>
  <tr>
    <td align="center">平地，保留左侧读数与右侧调试面板。</td>
    <td align="center">斜坡，同一套调试界面。</td>
    <td align="center">楼梯，同一套调试界面。</td>
  </tr>
</table>

<table width="100%">
  <tr>
    <td width="33%" align="center"><img src="Docs/Assets/readme/studio-overview-zh-1280.png" alt="工作台总览" width="100%"/></td>
    <td width="33%" align="center"><img src="Docs/Assets/readme/studio-curves-zh-1280.png" alt="工作台接触曲线" width="100%"/></td>
    <td width="33%" align="center"><img src="Docs/Assets/readme/studio-debug-zh-1280.png" alt="工作台调试叠加" width="100%"/></td>
  </tr>
  <tr>
    <td align="center">分析、参数与时间线。</td>
    <td align="center">片段中的脚部轨迹与速度。</td>
    <td align="center">接触投影、足迹、滑移与驱动冲量。</td>
  </tr>
</table>

## 构建

```bat
git lfs install
git lfs pull
Build\cbl.bat -Task all
```

`Build\cbl.bat` 是 Windows 的受支持入口。任务：`configure`、`build`、`test`、`all`、
`gate`、`format`、`lint`、`artifacts`、`anim`、`clean`、`run`。

手动 CMake：

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

## 运行

```bat
Build\run-demo.bat -Mode physics
Build\run-demo.bat -Mode physics -Terrain slope
Build\run-demo.bat -Mode physics -Headless -Primitive 9
```

`--mode physics` 是默认层。面板选择片段、地形与地面介质；每次选择都从片段第一帧重新开始。
循环片段按接触窗口测得的身体速度入场；一次性片段从静止开始。

| 输入 | 动作 |
|---|---|
| T | 切换地形 |
| R | 重置 |
| F1 | 显示/隐藏 HUD |
| Ctrl+Q | 退出 |

## 工作台

```bash
cd Tools
npm ci
npm run dev
```

工作台分析片段、编写接触行、生成并检查驱动库，并把 CBL 回放与实测虚影对照。见
[Studio](Tools/README.md)。

## 性能

<p align="center">
  <img src="Docs/Assets/readme/performance-cbl-zh.svg" alt="相对 16.7 ms 帧的逐 tick 实测开销" width="100%"/>
</p>

| 工作负载 | 结果 | 占 16.7 ms 帧 |
|---|---|---|
| 帧预算，60 Hz | 16.7 ms | 100% |
| 驱动步，预验证驱动库 | 2.014 µs | 0.012% |
| 接触负载，单角色 | 9.456 µs / 角色 tick | 0.057% |
| 接触负载，64 角色合计 | 0.605 ms / tick | 3.6% |
| 宿主移动 | 6 µs，0 B 分配 | 0.036% |
| 接触预算 | 0.150 ms / 角色 tick | 0.90% |
| 物理启动，单片段 | 384 ms | 一次性 |
| CTest | 38 项通过 | — |
| 工作台单元测试 | 419 通过，1 跳过 | — |

在开发主机上测量（Windows、MSVC 19.51、RelWithDebInfo）。请在目标 CPU 上重新测量。以上为
内核与宿主计算开销；渲染与蒙皮不在该预算内。接触预算是每个角色 tick 0.150 ms；实测负载是
其 6.3%。单角色稳态逐 tick 计算约为 60 Hz 帧的 0.1%。
64 角色接触负载合计 0.605 ms / tick，占帧的 3.6%。

## 验证

- `Build\cbl.bat -Task all` 配置、构建并运行 38 个 CTest 项。
- 纯物理探针覆盖平地、斜坡、楼梯、慢跑、横移、一次性片段与片段切换。
- 工作台通过 `npm run typecheck`、`npm test`、`npm run build` 与 `npm run check:isolation`。

## 仓库结构

| 路径 | 内容 |
|---|---|
| `Cbl` | 内核、协同契约、PCMF |
| `Demo` | 纯物理展示、资产、渲染器 |
| `Tools` | CBL 参数工作台 |
| `Test` | 内核、驱动、接触、宿主与验收测试 |
| `Benchmarks` | 内核、接触、宿主与驱动微基准 |
| `Docs` | 架构、参考与论文 |
| `Build` | CMake 模块、批处理入口、生成物 |

## 文档

从[文档索引](Docs/README.md)开始。[论文](Docs/Paper/README.md)有中英两个版本，PDF 已纳入仓库。

## 许可

MIT，见 [LICENSE](LICENSE)。借用的资产保留其各自许可。