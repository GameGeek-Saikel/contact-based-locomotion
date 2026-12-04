# CBL Parameter Studio

Tools 是 CBL 的参数工作台：导入 UAL 资产、分析片段、编写逐动画接触行、生成并检查驱动档案库，并在视口中预览
CBL 回放。它不是运行时，也不写内核状态；导出的数据由 Demo 和内核宿主读取。

## 快速开始

    cd Tools
    npm install
    npm run dev

浏览器打开 Vite 输出的地址。生产构建：

    npm run build

演示资产由 Git LFS 管理，首次使用先拉取：

    git lfs install
    git lfs pull

Studio 的 Demo 过滤使用 26 个 Studio 片段：Idle、8 个 Walk、8 个 Jog、2 个 Jog Lean、4 个 Turn、3 个
Jog_Fwd_Enter。物理展示和 Studio 都使用完整 SourceClip 名称。

## 工作流

1. 在“生成”页导入 UAL GLB，选择骨架和片段。
2. 分析片段：接触窗口、足底轨迹、根运动、速度与摩擦需求进入读数。
3. 编写接触行：按动画、肢体、接触段填写摩擦、起始延迟、冲量、曲线、制动与分割。
4. 自动计算参数，检查滑移、接触与功率；必要时手动修正。
5. 在视口预览 CBL 回放，比较测量参考虚影。
6. 导出 LocomotionProfile.toml、ProjectConfig.toml 或驱动档案库。

## 视口预览

原地动画使用 CBL 调试回放：地面固定，角色按回放的积分位移前进，原始动画虚影按实测参考位移。两者在行未复现
片段时分离，用来观察残差。驱动按 curve 的累计份额发放，brake 行先反向再正向；不做摩擦裁切，不模拟停止、反向
输入或内核过渡制动。它只用于视觉调试，不是物理验收。镜头跟随角色，地面网格按整米重新居中；动画仍按原时间轴
播放，冲量只改变位移，不改变播放速度。没有接触行时仍播放动画，角色回退到实测参考位移，不显示驱动叠层。

预览左上角只显示当前片段名。曲线窗口可切换根速度、根加速度、脚高度与摩擦需求；原地片段的根骨骼不动，根速度
与根加速度使用 CBL 回放的身体速度。

## 调试预览

预览右下角的调试栏提供七项：接地投影贴花、足端运动轨迹、足底滑移、地板穿模、发力冲量、身体速度、原始动画
虚影。贴花按 CBL 回放的位移固定在世界地面；身体速度读取回放速度，无回放时回退到实测参考；原始动画虚影按实测
参考位移播放，用于对照姿态、时间与残差。

## 面板

- 时间轴：片段列表、动画时间、接触段与播放头。
- 参数：角色、动画参数、接触行、曲线与检查读数。
- 分析：接触窗口、足底轨迹、根运动、速度与摩擦需求。
- 调试：调试图层、曲线与视口显示选项。

## 数据

| 文档 | 内容 |
|---|---|
| LocomotionProfile.toml | 按动画、肢体、接触段的带符号接触行 |
| ProjectConfig.toml | 角色、世界、分析设置、动画/肢体/接触段绑定 |

步幅、步频、支撑窗口与片段入场速度由分析和接触窗口测量，不由 Studio 创作。入场速度来自片段的接触 pin；
一次性片段从静止开始。

## 构建与测试

    npm run typecheck
    npm test
    npm run build
    npm run check:isolation
    npx playwright test e2e/cbl-preview.spec.ts

单元测试覆盖分析、接触拟合、自动参数、驱动回放、曲线、保存与本地化；Playwright 覆盖 CBL 预览对 authored
impulse 的响应。

## 发布包与 CC0 资产

    npm run build && npm run build:standalone && npm run release

`release/locomotion-parameter-studio-<版本>.zip` 默认带上 `Demo/Assets` 的 CC0 资产（UAL1、UAL2 与 Jog
入场补充包，含 `_RM` 转向源），并附带英文包内文档 `packaging/README.md` 与 `packaging/README-FIRST.txt`；
解压后与 `locomotion-studio.html` 同级：

- 用 `Run-Studio.bat` 启动时页面在 `http://127.0.0.1` 下，“加载演示资产”按相对路径直接读取
  `Demo/Assets`，自动合并 26 个 Studio 片段。
- 双击 `locomotion-studio.html`（`file:` 协议）时浏览器禁止读取同级文件；点“加载演示资产”会弹出文件夹
  选择，选中解压后的 Studio 文件夹即可读取同一批 GLB。取消选择则回到手动导入。

## 本地化

界面文本在 Tools/src/locales 的 en-US 与 zh-CN cliff 文件中；新增键后运行类型检查，生成的声明在
Tools/src/types/cliff.d.ts。

## 相关文档

- [Studio architecture](ARCHITECTURE.md)：模块、状态、分析与回放。
- [Demo](../Docs/Implementation/Demo.md)：运行时层。
- [Project config](../Docs/Reference/ProjectConfig.md) 与 [Locomotion profile](../Docs/Reference/LocomotionProfile.md)：数据。
- [UAL asset map](../Docs/Animation/UALAssetMap.md)：资产与 26 个片段。
