// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-Locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MotionCoupling.cpp
 * @brief 动画报告到协同层上行量的桥接实现。
 */

#include <Bridge/MotionCoupling.h>

#include <Cbl/Math/Quantization.h>

#include <algorithm>
#include <cmath>

namespace
{
    using namespace Cbl;
    namespace Math = Cbl::Kernel::Math;

    [[nodiscard]] Anim::Vec3 RotateYaw(float InYaw, const Anim::Vec3& InValue)
    {
        return Anim::Rotate(Anim::FromAxisAngle(Anim::UpAxis, InYaw), InValue);
    }

    [[nodiscard]] Anim::Vec3 ToWorld(const Anim::MotionQuery& InQuery, const Anim::Vec3& InModel)
    {
        return InQuery.Position + RotateYaw(InQuery.Yaw, InModel);
    }

    [[nodiscard]] Math::PositionScalar PositionX(const Anim::Vec3& InWorld)
    {
        return Math::QuantizePosition(static_cast<double>(InWorld.X));
    }

    [[nodiscard]] Math::PositionScalar PositionY(const Anim::Vec3& InWorld)
    {
        return Math::QuantizePosition(static_cast<double>(InWorld.Z));
    }

    [[nodiscard]] Math::PositionScalar PositionZ(const Anim::Vec3& InWorld)
    {
        return Math::QuantizePosition(static_cast<double>(InWorld.Y));
    }

    [[nodiscard]] std::int16_t DirectionX(const Anim::Vec3& InWorld)
    {
        const Anim::Vec3 normalized{Anim::Normalize(InWorld, Anim::Vec3{0.0F, 1.0F, 0.0F})};
        return static_cast<std::int16_t>(Math::QuantizeDirectionAxis(static_cast<double>(normalized.X)));
    }

    [[nodiscard]] std::int16_t DirectionY(const Anim::Vec3& InWorld)
    {
        const Anim::Vec3 normalized{Anim::Normalize(InWorld, Anim::Vec3{0.0F, 1.0F, 0.0F})};
        return static_cast<std::int16_t>(Math::QuantizeDirectionAxis(static_cast<double>(normalized.Z)));
    }

    [[nodiscard]] std::int16_t DirectionZ(const Anim::Vec3& InWorld)
    {
        const Anim::Vec3 normalized{Anim::Normalize(InWorld, Anim::Vec3{0.0F, 1.0F, 0.0F})};
        return static_cast<std::int16_t>(Math::QuantizeDirectionAxis(static_cast<double>(normalized.Y)));
    }
}  // namespace

namespace Cbl::Bridge
{
    void BuildAnimGaitState(const Anim::MotionReport& InReport,
                            const Anim::MotionQuery& InQuery,
                            Kernel::Coupling::AnimGaitState& OutState) noexcept
    {
        OutState = Kernel::Coupling::AnimGaitState{};
        const std::uint32_t channelCount{
            std::min<std::uint32_t>({InReport.FootCount,
                                     static_cast<std::uint32_t>(Kernel::Coupling::MaxCouplingChannels),
                                     static_cast<std::uint32_t>(Anim::MaxFeet)})};
        OutState.ChannelCount = channelCount;

        Anim::Vec3 anchorSum{};
        std::uint32_t anchorCount{0U};
        for (std::uint32_t channel{0U}; channel < channelCount; ++channel)
        {
            const Anim::FootReport& foot{InReport.Feet[channel]};
            OutState.Phases[channel] = (foot.Phase == Anim::FootPhase::Support) ? Kernel::Coupling::FootPhase::Support
                                                                                : Kernel::Coupling::FootPhase::Swing;

            const Anim::Vec3 anchorWorld{ToWorld(InQuery, foot.Anchor)};
            OutState.AnchorX[channel] = PositionX(anchorWorld);
            OutState.AnchorY[channel] = PositionY(anchorWorld);
            OutState.AnchorZ[channel] = PositionZ(anchorWorld);

            const Anim::Vec3 normalWorld{RotateYaw(InQuery.Yaw, foot.GroundNormal)};
            OutState.GroundNormalX[channel] = DirectionX(normalWorld);
            OutState.GroundNormalY[channel] = DirectionY(normalWorld);
            OutState.GroundNormalZ[channel] = DirectionZ(normalWorld);
            const float worldOffset{foot.GroundOffset + Anim::Dot(normalWorld, InQuery.Position)};
            OutState.GroundOffset[channel] = Math::QuantizePosition(static_cast<double>(worldOffset));

            if ((foot.LockPhase == Anim::FootLockPhase::Planted) || (foot.LockPhase == Anim::FootLockPhase::Release))
            {
                anchorSum += anchorWorld;
                ++anchorCount;
                OutState.Flags |= static_cast<std::uint32_t>(Kernel::Coupling::CouplingFlag::HasPropelAnchor);
            }
        }

        if (anchorCount > 0U)
        {
            const Anim::Vec3 planted{anchorSum * (1.0F / static_cast<float>(anchorCount))};
            OutState.PlantedPointX = PositionX(planted);
            OutState.PlantedPointY = PositionY(planted);
            OutState.PlantedPointZ = PositionZ(planted);
        }

        // RootBoneDelta 是“根骨与代理的夹角”（§13.3），不是本 tick 的根朝向增量：
        // 用增量去填这条通道，50° 的触发阈值在任何正常帧率下都不可能达到。
        const float rootBoneDeltaYaw{InReport.RootBoneYawOffset};
        const Anim::Vec3 rootDirection{std::sin(rootBoneDeltaYaw), 0.0F, std::cos(rootBoneDeltaYaw)};
        OutState.RootBoneDeltaX = DirectionX(rootDirection);
        OutState.RootBoneDeltaY = DirectionY(rootDirection);
        OutState.RootBoneDeltaZ = DirectionZ(rootDirection);
        if (std::fabs(rootBoneDeltaYaw) > 0.8726646F)
        {
            OutState.Flags |= static_cast<std::uint32_t>(Kernel::Coupling::CouplingFlag::RootBoneDeltaLarge);
        }

        OutState.BalanceProjectionX = PositionX(InReport.BalanceProjection);
        OutState.BalanceProjectionY = PositionY(InReport.BalanceProjection);
        OutState.BalanceProjectionZ = PositionZ(InReport.BalanceProjection);
    }
}  // namespace Cbl::Bridge
