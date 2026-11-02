// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DebugOverlay.h
 * @brief 基于 Dear ImGui 的调试 HUD。
 */

#pragma once

#include <Cbl/Host/Backend/DemoHostCharacter.h>

#include <SDL3/SDL.h>

#include <cstdint>

namespace Cbl::Demo::Debug
{
    /** 调试 HUD 每帧展示的数据。 */
    struct OverlayState
    {
        // 图形后端信息。
        const char* GlVersion{nullptr};
        const char* RendererName{nullptr};
        int32_t GlMajor{0};
        int32_t GlMinor{0};

        // 相机。
        const char* CameraModeName{nullptr};
        float CameraDistance{0.0F};
        float CameraMoveSpeed{0.0F};

        // 动画。
        const char* AnimationName{nullptr};
        float AnimationTime{0.0F};
        float AnimationDuration{0.0F};

        // ===== Motion Matching 运行时（--mm）=====
        bool MotionMatchingEnabled{false};
        const char* MotionMatchingStatus{nullptr};
        const char* MotionClipName{nullptr};
        float MotionCost{0.0F};
        int32_t MotionSupportCount{0};
        int32_t MotionEnvironmentCount{0};
        float MotionTransitionWeight{0.0F};
        float MotionRootOffset{0.0F};

        // 帧率。
        float FramesPerSecond{0.0F};
        float FrameMilliseconds{0.0F};

        // ===== 逐子体支撑（数据源：宿主 @c DemoSubBodySupportTable，规范 §9.7 的逐脚地面判定）=====
        // 这里**不再有"左足 / 右足"两个槽位**：HUD 按子体列表遍历，多足 / 其它 contactKind 只是行数更多。
        /** 一行逐子体支撑读数；全部数值来自宿主，HUD 不做任何几何查询。 */
        struct SubBodyRow
        {
            /** 形如"子体#1 趾"；指向调用方持有的稳定缓冲。 */
            const char* Label{nullptr};

            /** 支撑面材质名；无支撑时为 nullptr。 */
            const char* Surface{nullptr};

            bool HasSupport{false};

            /** 去抖已确认（规范 §9.7:676 的两帧确认 + 2 cm 迟滞）。 */
            bool Confirmed{false};

            /** 本帧内核是否也报了这个子体的朝上支撑接触（同一世界的交叉校验）。 */
            bool KernelContacted{false};

            /** 支撑面高度（内核系 Z），单位 m。 */
            float SupportZ{0.0F};

            /** 子体参考点到支撑面的高度差，单位 m。 */
            float Clearance{0.0F};
        };

        SubBodyRow SubBodies[Cbl::Host::Backend::MaxDemoProbes]{};

        /** 行标签的存储：@ref SubBodyRow::Label 指进这里，避免指向栈上临时缓冲。 */
        char SubBodyLabels[Cbl::Host::Backend::MaxDemoProbes][32]{};

        int32_t SubBodyCount{0};

        // 已渲染帧数。
        int32_t RenderedFrames{0};

        // 内核驱动状态（M1）：有内核时才填写。
        bool HasKernel{false};

        /** 规范化状态位置，单位 m。 */
        float PositionX{0.0F};

        float PositionY{0.0F};

        float PositionZ{0.0F};

        /** 水平速率，单位 m/s。 */
        float Speed{0.0F};

        bool Grounded{false};

        /** 支撑质量名（由调用方给出）。 */
        const char* SupportQuality{"?"};

        /** 本帧接触条数与扫掠次数。 */
        int32_t ContactCount{0};

        /**
         * 本帧**几何扫掠**次数（规范 §14.1 A-2 的口径：每个包含层形状、每条 Slide 命令各一次）。
         *
         * 不是内核 @c DisplacementLedger::SweepCount（那是 Slide 命令数）：形状组有 N 个形状时两者
         * 差 N 倍，HUD 显示的是宿主真正做了多少次几何扫掠。
         */
        int32_t SweepCount{0};

        /** 主动 / 被动通道冲量，kg·m/s。 */
        float ActiveImpulse{0.0F};

        float PassiveImpulse{0.0F};

        /** 牵引预算（可用 / 混合后），单位 N。 */
        float TractionActual{0.0F};

        float TractionEffective{0.0F};

        /** 物理步序号。 */
        uint64_t StepIndex{0U};

        // ===== 朝向读数（★⑤）=====
        // 内核 v0 没有独立的朝向状态（@c CanonicalState 只有速度方向与角速度）。三者分开显示，
        // 人工核对"朝向锁"时不会把位移方向误当朝向。
        /** 速度方向 yaw，单位度（位移方向，会随移动方向改变）。 */
        float VelocityYawDegrees{0.0F};

        /** 模型朝向 yaw，单位度（渲染矩阵是纯平移，恒 0）。 */
        float FacingYawDegrees{0.0F};

        /** 内核角速度 @c CanonicalState::YawRate，单位 rad/s（恒 0，v0 不接转向）。 */
        float TurnRateRadPerSec{0.0F};

        // ===== v0 移动系统读数 =====
        /** 角色是否接收移动键（轨道/角色模式为真，自由相机为假，见相机模式仲裁）。 */
        bool CharacterInputEnabled{false};

        /** 脚本化输入键列表；为空表示设备输入。 */
        const char* InputName{nullptr};

        /** 当前冲量档名（走路 / 冲刺）。 */
        const char* ActiveProfileName{nullptr};

        /** 档位目标速率，单位 m/s（唯一真值源是 @c ImpulseProfile::VTargetMps）。 */
        float TargetSpeedMps{0.0F};

        /** 蓄力量，[0, 1]（规范 §8.2）。 */
        float Charge{0.0F};

        /** 本步请求加速度，单位 m/s²（规范 §8.3 / §9.4）。 */
        float RequestedAccelerationMps2{0.0F};
    };

    /** 调试 HUD 的显示开关，由 HUD 内部复选框写入。 */
    struct OverlayToggles
    {
        bool DrawWireframe{false};

        /** 角色调试可视化。 */
        bool DrawSkeleton{true};

        bool DrawJoints{true};

        bool DrawTrails{true};

        /** 逐脚地面射线与命中点。 */
        bool DrawFootRays{true};

        /**
         * 足端探针（射线 + 命中十字 + **命中法线箭头**）。
         *
         * @note 必须和 @ref DrawFootRays 一样有勾选框：绘制条件曾经是"两者**任一**开启"，
         *       而本开关没有入口、默认又为 true，于是"关掉全部显示"后脚上的箭头依然在画。
         */
        bool DrawProbes{true};

        /** 接触层探针球（查询半径 + 物理半径）。 */
        bool DrawCollisionSpheres{true};

        /** 接触层探针盒（定向 + 朝向）。 */
        bool DrawCollisionBoxes{true};

        /** 包含层形状组（躯干胶囊 + 脚底球）。 */
        bool DrawContainment{true};

        /** 支撑法线与接触点。 */
        bool DrawSupport{true};

        /** 规范化状态位置十字与坐标轴。 */
        bool DrawStateFrame{true};

        /** 让调试图元参与深度测试（关掉时画在最上层）。 */
        bool DebugDepthTest{false};
    };

    /**
     * 拥有 ImGui 上下文与两个后端。
     *
     * @note 本类不是线程安全的，只在主线程使用。
     */
    class DebugOverlay
    {
    public:
        DebugOverlay() = default;
        ~DebugOverlay();

        DebugOverlay(const DebugOverlay&) = delete;
        DebugOverlay& operator=(const DebugOverlay&) = delete;
        DebugOverlay(DebugOverlay&&) = delete;
        DebugOverlay& operator=(DebugOverlay&&) = delete;

        /**
         * 初始化 ImGui 上下文与 SDL3 / OpenGL3 后端。
         *
         * @param InGlContext 已创建的 OpenGL 上下文，以不透明指针传入。
         */
        [[nodiscard]] bool Initialize(SDL_Window* InWindow, void* InGlContext) noexcept;

        void Shutdown() noexcept;

        /** 把 SDL 事件转交给 HUD，使面板可交互。 */
        void ProcessEvent(const SDL_Event& InEvent) noexcept;

        /** 开始新一帧并构建 HUD 内容。 */
        void BeginFrame(const OverlayState& InState) noexcept;

        /** 结束帧并提交绘制数据。 */
        void EndFrame(int32_t InWidth, int32_t InHeight) noexcept;

        [[nodiscard]] bool IsReady() const noexcept;

        /** @return 鼠标是否正被 HUD 占用；占用时不应把鼠标事件交给相机。 */
        [[nodiscard]] bool WantsMouseCapture() const noexcept;

        /** @return HUD 内的显示开关，供渲染层读取。 */
        [[nodiscard]] const OverlayToggles& GetToggles() const noexcept;

        /**
         * @brief 用启动时的调试图层开关**初始化** HUD 勾选状态。
         *
         * 必须由调用方在创建后立刻调用一次：HUD 的勾选值每帧回写到 @c DebugViewOptions，
         * 若不同步，命令行 @c --debug 的设置会被 HUD 的硬编码默认值覆盖（表现为"关不掉"）。
         */
        void SetToggles(const OverlayToggles& InToggles) noexcept;

    private:
        bool Ready{false};
        OverlayToggles Toggles{};
    };
}  // namespace Cbl::Demo::Debug
