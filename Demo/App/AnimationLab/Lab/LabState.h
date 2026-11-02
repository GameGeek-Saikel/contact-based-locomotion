// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabState.h
 * @brief 动画 Lab 的进程内状态与跨文件共享的函数声明。
 */

#pragma once

// 这里是动画 Lab 的**内部**头：只有 Demo/Apps/AnimationLab 下的几个翻译单元包含它，
// 不进安装集、不属于宿主契约。它存在的原因是把 6000 行的单文件拆成
// 「状态与共享入口」+「录制回放」+「探针」+「可视化主循环」。

#include <Demo/Animation/AnimationPlayer.h>
#include <Demo/Animation/MotionAdapter.h>
#include <Demo/Asset/GltfAsset.h>
#include <Demo/Kit/Debug/DebugDraw.h>
#include <Demo/Kit/Render/SceneRenderer.h>
#include <Demo/Kit/Render/SkinnedModel.h>
#include <Demo/Kit/Scene/Camera.h>
#include <Demo/Kit/Scene/SceneCollision.h>
#include <Demo/Kit/Scene/TestScene.h>

#include <Animation/Runtime.h>

#include <glm/glm.hpp>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace Cbl::Demo::AnimationLab
{
    namespace Anim = Cbl::Anim;
    namespace Asset = Cbl::Demo::Asset;
    namespace HostAnim = Cbl::Demo::Animation;
    namespace Debug = Cbl::Demo::Debug;
    namespace Math = Cbl::Demo::Math;
    namespace Render = Cbl::Demo::Render;
    namespace Scene = Cbl::Demo::Scene;

    struct Options
    {
        std::string ModelPath{};
        std::string SupplementPath{};
        bool NoSupplement{false};
        bool Headless{false};
        bool Hidden{false};
        bool Monkey{false};
        bool Steady{false};
        bool StopProbe{false};
        bool StartProbe{false};
        bool TransitionProbe{false};
        bool CrossfadeTransition{false};
        bool CameraSteering{false};
        bool CameraSpinProbe{false};
        bool ForeAftProbe{false};
        bool ContinuousProbe{false};
        bool Native8Probe{false};
        bool OppositeProbe{false};
        /** 默认启用 8 方向连续混合；--no-continuous 回到单片段 MM。 */
        bool Continuous{true};
        bool CostProbe{false};
        bool AutoWalk{false};
        bool AutoSpin{false};
        bool AutoTurn{false};
        bool Spin{false};
        bool TurnProbe{false};
        bool MovingTurnProbe{false};
        bool ReverseProbe{false};
        bool RecordSelfTest{false};
        const char* ReplayPath{nullptr};
        // pivot 软锁仍在实验：单脚固定会与 authored Turn 的脚部轨迹对抗，大角度时拉弯膝/踝。
        bool PivotLock{false};
        bool RootMotionAssets{false};
        bool NoRootMotionTurns{false};
        bool FullScene{false};
        /** 原生 8 向 Walk 默认进入搜索；--no-diagonal 可回退 4 cardinal A/B。 */
        bool DiagonalClips{true};
        bool MotionMatching{true};
        bool DrawTrajectory{true};
        std::uint32_t Seed{1U};
        int32_t FrameLimit{0};
        float FixedDeltaSeconds{1.0F / 60.0F};
        const char* ScreenshotPath{nullptr};
    };

    enum class LabWalkDirection : std::uint8_t
    {
        Forward = 0,
        ForwardLeft = 1,
        Left = 2,
        BackLeft = 3,
        Back = 4,
        BackRight = 5,
        Right = 6,
        ForwardRight = 7,
    };

    struct LabAnimationSet
    {
        int32_t Idle{-1};
        std::array<int32_t, 8> Walk{-1, -1, -1, -1, -1, -1, -1, -1};
        int32_t Turn90Left{-1};
        int32_t Turn90Right{-1};
        int32_t Turn180Left{-1};
        int32_t Turn180Right{-1};
    };

    struct LabTurnState
    {
        bool Active{false};
        int32_t Clip{-1};
        float Elapsed{0.0F};
        float Duration{0.0F};
        float StartYaw{0.0F};
        float TargetYaw{0.0F};
    };

    struct LabMoveConfig
    {
        float MaxSpeedMps{1.2F};
        float AccelerationMps2{6.0F};
        float DecelerationMps2{8.0F};
        float RadiusMeters{0.30F};
        float HeightMeters{1.70F};
        float StepHeightMeters{0.30F};
        /**
         * 单 tick 允许的下降量上限（米/秒 × dt 的等价形式）。
         *
         * 台沿/台阶下落时地面射线会命中低得多的表面：旧实现只要命中点低于"脚底 + 台阶高"
         * 就直接把 Position.y 赋成命中点，1.2 m 高的平台一步踩空会被瞬间吸到地面
         * （表现为一次瞬移，脚锁与重基同时失效）。这里把下落改成限速下降。
         */
        float MaxFallSpeedMps{6.0F};
        /** 移动中的最大朝向跟随速率；低于站立 Turn 片段/回退的 8 rad/s，给脚留出换步时间。 */
        float MovingTurnRateRadPerSec{2.5F};
        /**
         * 相机快速旋转时冻结控制帧（检查模式）：角色保持当前走向，相机绕角色转；
         * 松手后控制帧再以 MovingTurnRate 追上视角。关闭后等价于持续用视角转向。
         */
        bool FreezeControlWhileCameraSpins{true};

        /** --rm：位置由 RM 片段的 RootDelta 驱动，StepMovement 不再按输入速度积分。 */
        bool RootMotionDriven{false};
        /** 移动中速度方向限速转向，避免相机 180° 反转时瞬间切成 Walk_Bwd。 */
        bool EnableVelocitySteering{true};
    };

    struct LabMoveState
    {
        Math::Vec3 Position{0.0F, 0.0F, 0.0F};
        Math::Vec3 Velocity{0.0F, 0.0F, 0.0F};
        float Yaw{0.0F};
        /**
         * 相机相对控制帧的偏航：以角色可转速率跟随视角。
         *
         * 相机本体仍可自由绕角色旋转；WASD 与朝向使用这个控制帧，因此鼠标甩得再快，
         * 移动方向也不会瞬间翻 180°，身体/速度/查询始终在角色能力范围内变化。
         */
        float ControlYaw{0.0F};
        bool ControlValid{false};
        /** 相机快速旋转后的短暂冻结计时；冻结期间控制帧不追视角，角色保持走向。 */
        float ControlFreezeTimer{0.0F};
        float LastViewYaw{0.0F};
        /** 模拟量输入（forward, right）；游戏手柄左摇杆或连续方向探针使用。 */
        glm::vec2 AnalogInput{};
        bool AnalogValid{false};
        /** 上一 tick 是否有移动输入；用于在按下 WASD 的沿上立即请求一次搜索。 */
        bool PreviousMoveInput{false};
        /** 停止输入后已经把 Walk→Idle 的搜索请求发出去，避免每 tick 重复取消过渡。 */
        bool StopRequested{false};
        Math::Vec3 DesiredVelocity{0.0F, 0.0F, 0.0F};
        /** 本 tick 是否有 WASD 输入；用于区分“站立转身”和“移动中转向”。 */
        bool HasMoveInput{false};
        /** 相反键同时按住时以最后按下的键为准（键盘不能像摇杆一样自然过零）。 */
        bool PrevW{false};
        bool PrevA{false};
        bool PrevS{false};
        bool PrevD{false};
        std::int8_t LateralKey{0};
        std::int8_t ForwardKey{0};
        /** 站立小角度转向的脊柱/颈/头 twist，脚和骨盆不动。 */
        float UpperBodyYaw{0.0F};
        bool UpperBodyTurnActive{true};
        bool TurnActive{false};
        float TurnStartYaw{0.0F};
        /** Turn 结束后的冷却，避免相机在 45° 阈值附近抖动时反复起停片段。 */
        float TurnCooldown{0.0F};
        /** 移动方向相对身体偏转时，绕过 18% 改进阈值的强制搜索冷却。 */
        float DirectionSearchCooldown{0.0F};
        float YawRate{0.0F};
        float TurnRequestTimer{0.0F};
        /** 相对 TurnStartYaw 的当前目标角；相机移动时可重定向。 */
        float TurnRequestYaw{0.0F};
        /** 本次请求期间的最大目标角；只用于 Turn90/Turn180 片段分类。 */
        float TurnRequestPeakYaw{0.0F};
    };

    struct LabApp
    {
        /** 本次实际加载的资产路径；录制/回放据此复用同一套动画数据。 */
        std::string ModelPath{};
        std::string SupplementPath{};
        Asset::GltfAsset Asset{};
        Cbl::Demo::Animation::AnimationPlayer Player{};
        Scene::TestScene Scene{};
        Render::SceneRenderer SceneRenderer{};
        Render::SkinnedModel CharacterModel{};
        std::vector<Math::Mat4> JointMatrices{};
        LabMoveState Movement{};
        LabAnimationSet Animations{};
        LabTurnState Turn{};
        HostAnim::MotionAssets MotionAssets{};
        Anim::MotionRuntime MotionRuntime{};
        Anim::MotionQuery MotionQuery{};
        Anim::MotionReport MotionReport{};
        Anim::Pose DisplayPose{};
        std::array<std::int32_t, 5> UpperBodyJoints{
            Anim::InvalidJoint, Anim::InvalidJoint, Anim::InvalidJoint, Anim::InvalidJoint, Anim::InvalidJoint};
        Debug::DebugDraw TrajectoryDraw{};
        bool MotionMatchingReady{false};
        bool RootMotionDriven{false};
        bool PivotLockEnabled{false};
        bool PivotActive{false};
        std::int32_t PivotFoot{-1};
        Anim::Vec3 PivotAnchorWorld{};
        float PivotWeight{0.0F};
        /** 当前支撑脚已经锚定多久；超过短窗口就重新贴到当前脚位，避免整段转身拧腿。 */
        float PivotPlantedSeconds{0.0F};
        /** 上一只支撑脚：换脚时保留它的锚点，用权重交叉淡化释放。 */
        bool PivotPreviousActive{false};
        std::int32_t PivotPreviousFoot{-1};
        Anim::Vec3 PivotPreviousAnchorWorld{};
        float PivotPreviousWeight{0.0F};
        std::uint64_t Tick{0U};
    };

    /** @return 默认移动参数；RootMotionDriven 由 --rm 决定。 */
    [[nodiscard]] LabMoveConfig MakeMoveConfig(bool InRootMotionDriven) noexcept;

    /** @return 运行时配置：搜索率、过渡时长、脚锁/重基开关。 */
    [[nodiscard]] Anim::RuntimeConfig MakeMotionConfig(bool InAllowDiagonal, bool InRootMotion) noexcept;

    /** 配置连续方向混合（8 段 Walk 循环）；MM 未就绪时返回 false。 */
    [[nodiscard]] bool ConfigureContinuousLocomotion(LabApp& InOutApp, bool InEnabled);

    /** 清空 pivot 支撑脚状态。 */
    void ResetPivot(LabApp& InOutApp) noexcept;

    /**
     * @brief 视觉循环与探针共用的唯一一步：移动 + 动画状态机。
     *
     * 探针走的就是实际运行时的更新路径，而不是另写一套“函数测试”。
     */
    void TickLab(LabApp& InOutApp,
                 const Scene::SceneCollision& InCollision,
                 const Scene::Camera& InCamera,
                 const bool* InKeys,
                 float InDeltaSeconds,
                 const LabMoveConfig& InConfig,
                 bool InUseMotionMatching) noexcept;
}  // namespace Cbl::Demo::AnimationLab
