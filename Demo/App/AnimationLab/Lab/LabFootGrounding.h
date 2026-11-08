// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabFootGrounding.h
 * @brief Animation Lab 的保守脚部修正：只修穿透、坡面脚掌朝向和小幅摆动台阶净空。
 *
 * 这层只改显示姿态，且**不重写脚步**：不做支撑脚绝对贴地、不做根高度重基、不做水平
 * 踏面吸附。平地和正常 Walk 不做任何 IK；只有脚确实低于地面时才竖直抬脚。
 */

#pragma once

#include <Animation/Math.h>
#include <Animation/Pose.h>
#include <Animation/Skeleton.h>
#include <Animation/Types.h>

#include <array>
#include <cstdint>

namespace Cbl::Demo
{
    namespace Scene
    {
        class SceneCollision;
    }
}  // namespace Cbl::Demo

namespace Cbl::Demo::AnimationLab
{
    namespace Anim = Cbl::Anim;
    namespace Scene = Cbl::Demo::Scene;

    struct LabMoveConfig;

    enum class FootGroundingPhase : std::uint8_t
    {
        Air = 0U,
        Stance = 1U,
        Swing = 2U,
    };

    enum class FootGroundingFlag : std::uint32_t
    {
        None = 0U,
        HasSurface = 1U << 0U,
        Adjusted = 1U << 1U,
        StepClearance = 1U << 2U,
        IkClamped = 1U << 3U,
        Unreachable = 1U << 4U,
    };

    [[nodiscard]] constexpr std::uint32_t ToMask(FootGroundingFlag InFlag) noexcept
    {
        return static_cast<std::uint32_t>(InFlag);
    }

    [[nodiscard]] constexpr bool HasFlag(std::uint32_t InMask, FootGroundingFlag InFlag) noexcept
    {
        return (InMask & ToMask(InFlag)) != 0U;
    }

    struct FootGroundingConfig
    {
        bool Enabled{true};
        /** 脚底与地面的安全距离。 */
        float Skin{0.006F};
        /** 小于该值的穿透不动，避免平地趾/跟噪声触发 IK。 */
        float PenetrationTolerance{0.008F};
        /** 支撑脚竖直贴地：只做上下，不做水平；平地 6 mm 鞋底偏移不动。 */
        float SupportTolerance{0.015F};
        float MaxSupportLower{0.05F};
        /** Idle 时按两只脚的实际射线压低显示根，避免胶囊中心在台阶边缘把身体抬高。 */
        bool EnableRootLower{true};
        float RootHalfLife{0.20F};
        float MaxRootLower{0.25F};
        float RootRateMps{0.8F};
        /**
         * @brief 单次抬脚上限；宁可保留少量穿透，也不把腿抬成折角。
         *
         * 旧值 0.30 m 在台阶上会把支撑脚抬到下一级踏面，膝盖折成锐角；现在
         * 统一压到 0.10 m，台阶高差交给根高度/支撑面，而不是单脚 IK。
         */
        float MaxLift{0.10F};
        /** 高于该水平速度时使用更小的抬脚/压低上限（奔跑上台阶）。 */
        float HighSpeedThresholdMps{2.50F};
        float HighSpeedMaxLift{0.10F};
        float HighSpeedMaxSupportLower{0.05F};
        /** 两脚支撑面高差超过该值时视为台阶/楼梯，改用下面的小修正上限。 */
        float UnevenSupportThresholdMeters{0.05F};
        float UnevenMaxLift{0.08F};
        float UnevenMaxSupportLower{0.05F};
        /** 抬脚立即上、回落低通的时间常数。 */
        float LiftHalfLife{0.12F};
        /** 坡面脚掌朝向。 */
        bool AlignFeet{true};
        float StanceAlignWeight{0.85F};
        float SwingAlignWeight{0.35F};
        float MaxAlignRadians{0.65F};
        float AlignHalfLife{0.12F};
        /** 摆动脚前方台阶的竖直净空；不改水平轨迹。 */
        bool EnableSwingClearance{true};
        float SwingLookahead{0.20F};
        float SwingMinRise{0.06F};
        float SwingClearance{0.03F};
        float MaxSwingLift{0.10F};
    };

    struct FootGroundingFootState
    {
        FootGroundingPhase Phase{FootGroundingPhase::Air};
        /** 平滑后的竖直修正；正值抬脚，负值把悬空支撑脚压向地面。 */
        float Lift{0.0F};
        /** 平滑后的坡面 pitch 权重。 */
        float PitchWeight{0.0F};
    };

    struct FootGroundingState
    {
        std::array<FootGroundingFootState, Anim::MaxFeet> Feet{};
        /** 显示根竖直偏移；只在中心高于最低脚 >3 cm 时向下压，绝不上抬。 */
        float RootOffset{0.0F};
    };

    struct FootGroundingDebug
    {
        std::uint32_t FootCount{0U};
        std::array<Anim::Vec3, Anim::MaxFeet> SoleWorld{};
        std::array<Anim::Vec3, Anim::MaxFeet> TargetWorld{};
        std::array<Anim::Vec3, Anim::MaxFeet> SurfacePoint{};
        std::array<Anim::Vec3, Anim::MaxFeet> SurfaceNormal{};
        std::array<float, Anim::MaxFeet> SurfaceHeight{};
        std::array<FootGroundingPhase, Anim::MaxFeet> Phase{};
        std::array<std::uint32_t, Anim::MaxFeet> Flags{};
        std::array<float, Anim::MaxFeet> Lift{};
        std::array<float, Anim::MaxFeet> PitchWeight{};
        float RootOffset{0.0F};
    };

    struct FootGroundingInput
    {
        const Scene::SceneCollision* Collision{nullptr};
        const Anim::MotionReport* Report{nullptr};
        Anim::Vec3 Position{};
        float Yaw{0.0F};
        Anim::Vec3 Velocity{};
        bool HasMoveInput{false};
        /** 两脚实际支撑面的高度差；台阶/楼梯上 >5 cm，用于限制折膝式抬脚。 */
        float SupportHeightSpreadMeters{0.0F};
        float DeltaSeconds{0.0F};
    };

    [[nodiscard]] FootGroundingConfig MakeFootGroundingConfig(const LabMoveConfig& InMove) noexcept;

    /**
     * @brief 对显示姿态做穿透/坡面修正。
     *
     * 平地与正常 Walk 不做 IK；支撑相位不做绝对贴地，根高度不变，水平位置不变。
     */
    void UpdateFootGrounding(FootGroundingState& InOutState,
                             const FootGroundingConfig& InConfig,
                             const FootGroundingInput& InInput,
                             const Anim::Skeleton& InSkeleton,
                             Anim::Pose& InOutPose,
                             FootGroundingDebug& OutDebug) noexcept;
}  // namespace Cbl::Demo::AnimationLab
