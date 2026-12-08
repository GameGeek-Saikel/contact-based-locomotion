# Studio architecture

Studio 是纯前端工作台：Three.js 负责视口，Zustand 负责状态，React 负责面板，Vitest 负责
纯函数与核心流程。它不访问网络，不依赖后端；唯一的父仓库输入是可选的 `Demo/Assets`。

## 数据流

```text
Start dialog -> Demo/Assets or manual import
  -> core/assets/loader -> LoadedAsset (root, clips, metadata)
  -> core/rig/autoMap -> RigMapping
  -> core/rig/sole -> SoleReport
  -> core/analysis/analyze -> AnalysisResult
  -> core/profile/derive + checks -> AnimationDerived, LoadCheckReport
  -> core/generate -> contact rows
  -> core/profile/toml -> LocomotionProfile.toml, ProjectConfig.toml
```

## 状态

`state/studioStore.ts` 持有持久化与结构性状态：asset、clip、analysis、rig、settings、
tuning、preview、playback、design、profile、ui、logs、notices、persistence、exportInfo、
archive。`state/playbackStore.ts` 只持有逐帧时间与播放标志。Three.js 对象不进入 store；
`core/runtime/assetRuntime.ts` 与 `core/animation/playbackController.ts` 持有实时资源。

参数编辑统一走 `updateProfileParam(specId, context, value)`；spec 与逐动画/逐脚展开来自
`core/profile/params.ts`。动作返回 `ActionResult`，UI 可以显示拒绝原因。

## 单位与坐标系

Store、分析与 profile 全部使用 SI：米、秒、千克、牛顿、N·s。Yaw 内部用弧度，只有名字带
`DegS` 的字段用度。Studio 世界是 Z-up、+X 前、+Y 右；Three.js 场景图仍是右手系，
`core/world/frame.ts` 持有唯一的 glTF Y-up 转换。

## 分析

`core/analysis/api.ts` 定义 `AnalyzeInput` 与 `AnalyzeClip`。`runner.ts` 从 store 构建输入，
负责防抖、取消与请求 id；只有 `state/effects.ts` 触发它。分析器克隆资产，在私有 mixer 上
采样，绝不改动实时场景。

接触统一为两只脚各两个标定探针：脚跟与脚掌。`both` 模式要求两个探针都在容差内；`any`
模式接受任一探针与浅悬停带。滑移是鞋底残余运动，不是接触条件。每个支撑还带刚体运动拟合：
平移、yaw 速率与最低点。

## 生成

`core/generate/autoParameters.ts` 是纯映射；`contactFit.ts` 构建每个接触的滑移目标；
`slipFit.ts` 求解接触行。每个发放窗口切成 8、12 或 16 个桶；单位冲量在桶内是累积形状的
阶跃，因此身体响应对桶冲量线性。一个加权最小二乘对全部桶与全部行求解。

循环的零净闭合是精确约束，实测周期位移是软目标；一次性片段固定实测入场速度。求解器跑
正后缀约束候选与可末段制动的自由候选，选择目标为
`maxSlip + 0.5 * visibleSlip + 0.25 * spread(perLimbMaxSlip)`。

生成值保留两位小数；目录步长是 0.01 N·s。它们成为动画的重置默认值；手动编辑接触或形状
会清除自动标志。

## 预览

`core/simulation/drivePreview.ts` 在平地上通过 CBL plant 映射回放编写的行。每个 plant 在
分析出的接触上打开，等待 authored onset，然后按带符号曲线份额发放。holder 跟随回放身体，
ghost 跟随实测参考。片段保留 authored 播放时间：冲量不改变姿势时序。

七层调试预览：接触投影贴花、足端轨迹、足底滑移、穿模、发力冲量、身体速度、原始动画虚影。

## 归档

`core/session/archive.ts` 持有 `locomotion-studio/archive/*` 存储键：每个归档一项、一个菜单
索引、一个活动归档 id。`studioStore.saveCurrentArchive` 是唯一自动保存写入者；导入会话文件
总是创建新归档。

## 本地化

`src/i18n/index.ts` 从 `src/locales` 构建一个 CLIFF catalog。en-US 是源语言与默认；zh-CN 是
唯一其他目标。菜单栏与启动卡共用一个紧凑切换器，选择保存在 `cbl-studio.locale`。切换语言
会重跑当前分析，因为警告、事件标签与读数行是运行时文本。

## 约定

- UI 字符串放 CLIFF 资源；标识符、文件名、CSS 类与注释用英文。
- 严格 TypeScript；`any` 只允许在库边界并注明原因。
- 运行时无外部网络：无 CDN、webfont、远程图片或远程 JSON。图标用内联 SVG。
- 所有 UI 数字带单位；无法计算的量显示 `N/A` 与原因。
- Three.js 资源、监听器与计时器在 effect cleanup 中释放。
- CSS 与组件同目录，使用组件前缀类名。
- 命令：`npm run typecheck`、`npm test`、`npm run dev`。