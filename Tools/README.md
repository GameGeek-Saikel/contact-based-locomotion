# CBL Parameter Studio

Studio 是 CBL 的参数工作台：导入 UAL 资产、分析片段、编写逐动画接触行、生成并检查驱动库，
并在视口中预览 CBL 回放。它不是运行时，也不写内核状态；导出的数据由 Demo 和内核宿主读取。

## 快速开始

```bash
cd Tools
npm ci
npm run dev
```

浏览器打开 Vite 输出的地址。生产构建：

```bash
npm run build
```

演示资产由 Git LFS 管理，首次使用先拉取：

```bash
git lfs install
git lfs pull
```

Studio 的 Demo 过滤使用 26 个片段：Idle、8 个 Walk、8 个 Jog、2 个 Jog Lean、4 个 Turn、
3 个 Jog_Fwd_Enter。物理层与 Studio 都使用完整 SourceClip 名称。

## 工作流

1. 在“生成”页导入 UAL GLB，选择骨架和片段。
2. 分析片段：接触窗口、足底轨迹、根运动、速度与摩擦需求进入读数。
3. 编写接触行：按动画、肢体、接触段填写摩擦、起始延迟、冲量、曲线、制动与分割。
4. 自动计算参数，检查滑移、接触与功率；必要时手动修正。
5. 在视口预览 CBL 回放，比较测量参考虚影。
6. 导出 `LocomotionProfile.toml`、`ProjectConfig.toml` 或会话 JSON。

## 视口预览

原地动画使用 CBL 调试回放：地面固定，角色按回放的积分位移前进，原始动画虚影按实测参考
位移。驱动按 curve 的累计份额发放，brake 行先反向再正向；不做摩擦裁切，不模拟停止、反向
输入或内核过渡制动。它只用于视觉调试，不是物理验收。

## 面板

- 时间轴：片段列表、动画时间、接触段与播放头。
- 参数：角色、动画参数、接触行、曲线与检查读数。
- 分析：接触窗口、足底轨迹、根运动、速度与摩擦需求。
- 调试：调试图层、曲线与视口显示选项。

## 数据

| 文档 | 内容 |
|---|---|
| `LocomotionProfile.toml` | 按动画、肢体、接触段的带符号接触行 |
| `ProjectConfig.toml` | 角色、世界、分析设置、动画/肢体/接触段绑定 |
| 会话 JSON | 编辑器状态、归档与本地保存 |

步幅、步频、支撑窗口与片段入场速度由分析和接触窗口测量，不由 Studio 创作。

## 构建与测试

```bash
npm run typecheck
npm test
npm run build
npm run check:isolation
```

单元测试按领域合并为 16 个文件，419 个用例（1 个跳过）；覆盖分析、接触拟合、自动参数、
驱动回放、曲线、保存与本地化。Playwright 覆盖 CBL 预览对 authored impulse 的响应。

## 发布包

```bash
npm run build:standalone && npm run release
```

`release/locomotion-parameter-studio-<版本>.zip` 默认带上 `Demo/Assets` 的 CC0 资产，并附带
英文包内文档与启动脚本。解压后与 `locomotion-studio.html` 同级。

## 本地化

界面文本在 `src/locales` 的 en-US 与 zh-CN cliff 文件中；新增键后运行类型检查，生成的声明
在 `src/types/cliff.d.ts`。

## 相关文档

- [Studio architecture](../Docs/Architecture/Studio.md)
- [Pure physics](../Docs/Architecture/PurePhysics.md)
- [Data formats](../Docs/Reference/DataFormats.md)