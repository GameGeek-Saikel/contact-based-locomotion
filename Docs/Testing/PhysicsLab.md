# 纯物理 Lab

## 定位

物理 Lab 有两个产品，共享同一套 CBLPhysicsLabCore：

- **纯物理可视化模式**（`CBLDemo --mode physics`）：打开窗口，画胶囊、探针、支撑点和参考世界。
- **CBLPhysicsLab**：headless CLI，给服务端、客户端回放和确定性测试用。

两者都只依赖：

- CBL::Kernel
- CBL::HostGeometry
- CBL::HostBackend

都不链接：

- CBL::Animation
- CBL::MotionCoupling
- CBL::Bridge

Visual 额外链接 SDL / OpenGL / ImGui；headless 不创建窗口。

## 构建

默认开启：

~~~cmake
-DCBL_BUILD_PHYSICS_LAB=ON
~~~

要求：

~~~cmake
-DCBL_BUILD_KERNEL=ON
~~~

Visual 还需要：

~~~cmake
-DCBL_BUILD_DEMO=ON
~~~

CBL_BUILD_DEMO=OFF 时仍可构建 headless：

~~~powershell
cmake -S . -B Build/out/physics-only -G Ninja -DCBL_BUILD_DEMO=OFF -DCBL_BUILD_PHYSICS_LAB=ON
cmake --build Build/out/physics-only --target CBLPhysicsLab
~~~

## 运行

默认打开可视化窗口：

~~~cmd
pwsh -File Build/cbl.ps1 -Task run -Mode physics
~~~

指定场景：

~~~cmd
pwsh -File Build/cbl.ps1 -Task run -Mode physics --scenario walk
pwsh -File Build/cbl.ps1 -Task run -Mode physics --scenario stairs
~~~

headless：

~~~cmd
pwsh -File Build/cbl.ps1 -Task run -Mode physics --headless --scenario walk --frames 600 --hash-every 60
~~~

直接运行：

~~~cmd
Build/out/dev/Demo/CBLDemo.exe --mode physics --scenario walk
Build/out/dev/Demo/CBLDemo.exe --mode physics --headless --scenario walk --frames 600
~~~

## 可视化控制

| 输入 | 作用 |
|---|---|
| W / A / S / D | 前后左右移动；覆盖自动脚本 |
| Shift | 冲刺 |
| Space | 暂停 / 继续 |
| . | 单步 |
| R | 重置 |
| 1..8 | 切换场景 |
| F1 | 显示 / 隐藏 HUD |
| F2 | 显示 / 隐藏探针 |
| 鼠标拖动 | 旋转轨道相机 |
| 滚轮 | 缩放 |
| Esc | 退出 |

HUD 显示：

- 当前场景、世界；
- tick、暂停状态；
- 位置、速度、Grounded；
- 接触数、几何扫掠数；
- StateHash；
- 操作提示。

## 可视化参数

| 参数 | 作用 |
|---|---|
| --scenario idle|walk|strafe_left|strafe_right|turn|stop|slope|stairs | 起始场景 |
| --world flat|slope|stairs | 覆盖世界 |
| --frames N | 渲染 N 帧后退出，用于截图 / 冒烟 |
| --hidden | 隐藏窗口，用于离屏截图 |
| --screenshot FILE | 最后一帧写 PNG，必须配合 --frames |

## headless 参数

| 参数 | 作用 |
|---|---|
| --scenario ... | 固定输入脚本 |
| --world ... | 覆盖世界 |
| --frames N | 物理 tick 数 |
| --hash-every N | 每 N tick 输出 StateHash |
| --trace-physics | 每个 tick 输出一行 |

headless 输出：

- tick；
- StateHash；
- 内核位置；
- 水平速度；
- Grounded；
- 接触数；
- 几何扫掠数。

同一条命令运行两次，StateHash 序列必须完全一致。

## 测试

~~~cmd
Build/out/dev/Test/CBLPhysicsLabTests.exe
~~~

覆盖：

- 平地行走有限、着地、前进；
- 两次相同输入 StateHash 一致；
- Reset 后重放逐位一致；
- 侧移方向；
- 台阶支撑；
- 斜坡网格可被参考几何查询命中。

Visual 冒烟：

~~~cmd
Build/out/dev/Demo/CBLDemo.exe --mode physics --scenario walk --frames 30 --hidden --screenshot Build/out/dev/physics-lab.png
~~~

## 当前边界

- 角色是纯物理胶囊 + 静态足探针，不跟随动画骨骼；脚部接触细节仍以 CBLDemo 为准。
- 斜坡网格已验证可查询；完整坡面行走验收仍在后续调参。
- 不实现网络传输；只提供固定 tick + 固定输入 + StateHash 的确定性会话。
- Visual 只画参考世界的线框和胶囊，不画角色皮肤。

## 约束

以下约束在 CMake configure 阶段执行：

- `CBLDemo --mode physics` 与 `CBL::PhysicsLabCore` 的链接闭包不得出现 CBL::Animation、CBL::MotionCoupling。
- CBLPhysicsLab 的链接闭包不得出现 CBL::Animation、CBL::MotionCoupling、CBLDemo、CBLDemoCommon。
- CBLPhysicsLabCore 同样不得出现这些依赖。
