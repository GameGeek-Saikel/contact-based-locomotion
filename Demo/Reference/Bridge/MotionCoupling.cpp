// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-Locomotion)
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

    /**
     * @brief 把 Q0.15 方向轴取出**原始整数**。
     *
     * 不能直接 @c static_cast<int16_t>(scaled_integer)：那是**数值**转换，会把 0.99997
     * 截成 0、把 -1 截成 -1，方向因此退化成零向量。必须先 @c to_rep 再转底层类型。
     */
    [[nodiscard]] std::int16_t DirectionRaw(Math::DirectionAxisScalar InAxis) noexcept
    {
        return static_cast<std::int16_t>(cnl::to_rep<Math::DirectionAxisScalar>{}(InAxis));
    }

    [[nodiscard]] std::int16_t DirectionX(const Anim::Vec3& InWorld)
    {
        const Anim::Vec3 normalized{Anim::Normalize(InWorld, Anim::Vec3{0.0F, 0.0F, 1.0F})};
        return DirectionRaw(Math::QuantizeDirectionAxis(static_cast<double>(normalized.Z)));
    }

    [[nodiscard]] std::int16_t DirectionY(const Anim::Vec3& InWorld)
    {
        const Anim::Vec3 normalized{Anim::Normalize(InWorld, Anim::Vec3{0.0F, 0.0F, 1.0F})};
        return DirectionRaw(Math::QuantizeDirectionAxis(static_cast<double>(normalized.X)));
    }

    [[nodiscard]] std::int16_t DirectionZ(const Anim::Vec3& InWorld)
    {
        const Anim::Vec3 normalized{Anim::Normalize(InWorld, Anim::Vec3{0.0F, 0.0F, 1.0F})};
        return DirectionRaw(Math::QuantizeDirectionAxis(static_cast<double>(normalized.Y)));
    }

    [[nodiscard]] double PositionValue(Math::PositionScalar InValue) noexcept
    {
        return Math::DequantizePosition(InValue);
    }

    [[nodiscard]] double SpeedValue(Math::SpeedScalar InValue) noexcept
    {
        return Math::DequantizeSpeed(InValue);
    }

    [[nodiscard]] double DirectionValue(std::int16_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * Math::DirectionQuantum;
    }

    [[nodiscard]] float FractionValue(std::uint16_t InRaw) noexcept
    {
        return static_cast<float>(InRaw) / static_cast<float>(Kernel::Coupling::UnitFraction);
    }

    [[nodiscard]] std::uint16_t QuantizeFraction(float InValue) noexcept
    {
        const double clamped{std::clamp(static_cast<double>(InValue), 0.0, 2.0)};
        return static_cast<std::uint16_t>(std::lround(clamped * static_cast<double>(Kernel::Coupling::UnitFraction)));
    }

    /** @return 内核 L (X 前, Y 右, Z 上) -> 模型世界 (X 右, Y 上, Z 前)。 */
    [[nodiscard]] Anim::Vec3 ToModelWorld(double InX, double InY, double InZ) noexcept
    {
        return Anim::Vec3{static_cast<float>(InY), static_cast<float>(InZ), static_cast<float>(InX)};
    }

    /** @return 模型世界 -> 内核世界分量。 */
    void SplitKernelWorld(const Anim::Vec3& InModel, double& OutX, double& OutY, double& OutZ) noexcept
    {
        OutX = static_cast<double>(InModel.Z);
        OutY = static_cast<double>(InModel.X);
        OutZ = static_cast<double>(InModel.Y);
    }

    /** @return 内核朝向 (Q0.15) 对应的模型偏航；零向量按 +X 处理。 */
    [[nodiscard]] float YawFromFacing(std::int16_t InFacingX, std::int16_t InFacingY) noexcept
    {
        const double x{DirectionValue(InFacingX)};
        const double y{DirectionValue(InFacingY)};
        if ((x == 0.0) && (y == 0.0))
        {
            return 0.0F;
        }
        return static_cast<float>(std::atan2(y, x));
    }

    [[nodiscard]] Anim::Vec3 RotateYawInverse(float InYaw, const Anim::Vec3& InValue) noexcept
    {
        return Anim::Rotate(Anim::FromAxisAngle(Anim::UpAxis, -InYaw), InValue);
    }
}  // namespace

namespace Cbl::Bridge
{
    void BuildAnimGaitState(const Anim::MotionReport& InReport,
                            const Anim::MotionQuery& InQuery,
                            Kernel::Coupling::AnimGaitState& OutState) noexcept
    {
        // 先折成内核契约，再投影成 §9.13 的白名单快照。
        Kernel::Coupling::MotionReport report{};
        BuildKernelMotionReport(InReport, InQuery, report);
        ProjectGaitState(report, InReport, InQuery, OutState);
    }

    void ProjectGaitState(const Kernel::Coupling::MotionReport& InReport,
                          const Anim::MotionReport& InFeet,
                          const Anim::MotionQuery& InQuery,
                          Kernel::Coupling::AnimGaitState& OutState) noexcept
    {
        OutState = Kernel::Coupling::AnimGaitState{};
        const std::uint32_t channelCount{
            std::min<std::uint32_t>(InFeet.FootCount, Kernel::Coupling::MaxCouplingChannels)};
        OutState.ChannelCount = channelCount;

        std::int64_t plantedX{0};
        std::int64_t plantedY{0};
        std::int64_t plantedZ{0};
        std::uint32_t plantedCount{0U};
        for (std::uint32_t channel{0U}; channel < channelCount; ++channel)
        {
            const Anim::FootReport& source{InFeet.Feet[channel]};
            const bool support{source.Phase == Anim::FootPhase::Support};
            OutState.Phases[channel] =
                support ? Kernel::Coupling::FootPhase::Support : Kernel::Coupling::FootPhase::Swing;

            const Anim::Vec3 anchorWorld{ToWorld(InQuery, source.Anchor)};
            double anchorX{0.0};
            double anchorY{0.0};
            double anchorZ{0.0};
            SplitKernelWorld(anchorWorld, anchorX, anchorY, anchorZ);
            const Math::PositionScalar anchorRawX{Math::QuantizePosition(anchorX)};
            const Math::PositionScalar anchorRawY{Math::QuantizePosition(anchorY)};
            const Math::PositionScalar anchorRawZ{Math::QuantizePosition(anchorZ)};
            OutState.AnchorX[channel] = anchorRawX;
            OutState.AnchorY[channel] = anchorRawY;
            OutState.AnchorZ[channel] = anchorRawZ;

            const Anim::Vec3 normalWorld{RotateYaw(InQuery.Yaw, source.GroundNormal)};
            OutState.GroundNormalX[channel] = DirectionX(normalWorld);
            OutState.GroundNormalY[channel] = DirectionY(normalWorld);
            OutState.GroundNormalZ[channel] = DirectionZ(normalWorld);
            // 平面偏移 d = n · P，锚点处即平面本身；参考求解层用同一口径做高度与支撑判定。
            OutState.GroundOffset[channel] =
                Math::QuantizePosition(static_cast<double>(Anim::Dot(normalWorld, anchorWorld)));

            if (support)
            {
                const Anim::Vec3 plantedWorld{ToWorld(InQuery, source.PlantedPoint)};
                double plantedXWorld{0.0};
                double plantedYWorld{0.0};
                double plantedZWorld{0.0};
                SplitKernelWorld(plantedWorld, plantedXWorld, plantedYWorld, plantedZWorld);
                plantedX += static_cast<std::int64_t>(
                    cnl::to_rep<Math::PositionScalar>{}(Math::QuantizePosition(plantedXWorld)));
                plantedY += static_cast<std::int64_t>(
                    cnl::to_rep<Math::PositionScalar>{}(Math::QuantizePosition(plantedYWorld)));
                plantedZ += static_cast<std::int64_t>(
                    cnl::to_rep<Math::PositionScalar>{}(Math::QuantizePosition(plantedZWorld)));
                ++plantedCount;
            }
        }
        if (plantedCount > 0U)
        {
            const std::int64_t divisor{static_cast<std::int64_t>(plantedCount)};
            OutState.PlantedPointX = cnl::from_rep<Math::PositionScalar, std::int64_t>{}(plantedX / divisor);
            OutState.PlantedPointY = cnl::from_rep<Math::PositionScalar, std::int64_t>{}(plantedY / divisor);
            OutState.PlantedPointZ = cnl::from_rep<Math::PositionScalar, std::int64_t>{}(plantedZ / divisor);
            OutState.Flags |= static_cast<std::uint32_t>(Kernel::Coupling::CouplingFlag::HasPropelAnchor);
        }

        // 根骨夹角在内核契约里是角度（不是方向）；白名单要方向，因此在这里换算一次。
        const double rootBoneYaw{Math::DequantizeAngle(InReport.RootBoneYawOffset)};
        OutState.RootBoneDeltaX = DirectionRaw(Math::QuantizeDirectionAxis(std::cos(rootBoneYaw)));
        OutState.RootBoneDeltaY = DirectionRaw(Math::QuantizeDirectionAxis(std::sin(rootBoneYaw)));
        OutState.RootBoneDeltaZ = 0;
        if (std::fabs(rootBoneYaw) > 0.8726646)
        {
            OutState.Flags |= static_cast<std::uint32_t>(Kernel::Coupling::CouplingFlag::RootBoneDeltaLarge);
        }

        OutState.BalanceProjectionX = InReport.BalanceProjectionX;
        OutState.BalanceProjectionY = InReport.BalanceProjectionY;
        OutState.BalanceProjectionZ = InReport.BalanceProjectionZ;
    }

    void BuildAnimationQuery(const Kernel::Coupling::MotionQuery& InQuery, Anim::MotionQuery& OutQuery) noexcept
    {
        OutQuery = Anim::MotionQuery{};
        OutQuery.Tick = InQuery.Tick;
        OutQuery.DeltaSeconds = static_cast<float>(InQuery.DeltaMicroseconds) * 1.0e-6F;

        const Anim::Vec3 position{ToModelWorld(
            PositionValue(InQuery.PositionX), PositionValue(InQuery.PositionY), PositionValue(InQuery.PositionZ))};
        const Anim::Vec3 velocity{
            ToModelWorld(SpeedValue(InQuery.VelocityX), SpeedValue(InQuery.VelocityY), SpeedValue(InQuery.VelocityZ))};
        OutQuery.Position = position;
        OutQuery.Velocity = velocity;

        const float yaw{YawFromFacing(InQuery.FacingX, InQuery.FacingY)};
        OutQuery.Yaw = yaw;
        // L 的正向偏航是右转；模型绕 +Y 的正向旋转也是右转，因此同号。
        OutQuery.YawRate = static_cast<float>(Math::DequantizeAngle(InQuery.YawRate));
        OutQuery.Mode = static_cast<Anim::AuthorityMode>(static_cast<std::uint8_t>(InQuery.Mode));
        OutQuery.Grounded =
            Kernel::Coupling::HasQueryFlag(InQuery.Flags, Kernel::Coupling::QueryFlag::Grounded) ? 1U : 0U;
        OutQuery.Gravity = static_cast<float>(SpeedValue(InQuery.Gravity));
        OutQuery.TimeScale = FractionValue(InQuery.TimeScale);
        OutQuery.RequiredClipTags = InQuery.RequiredClipTags;
        OutQuery.ExcludedClipTags = InQuery.ExcludedClipTags;
        OutQuery.MaxCandidateFrameOffset = InQuery.MaxCandidateFrameOffset;
        if (Kernel::Coupling::HasQueryFlag(InQuery.Flags, Kernel::Coupling::QueryFlag::Teleport))
        {
            OutQuery.Flags |= Anim::MotionQueryFlagTeleport;
        }
        if (Kernel::Coupling::HasQueryFlag(InQuery.Flags, Kernel::Coupling::QueryFlag::Rollback))
        {
            OutQuery.Flags |= Anim::MotionQueryFlagReset;
        }

        // 轨迹采样是**世界**位移，动画查询要角色局部量。
        for (std::uint32_t index{0U};
             (index < Kernel::Coupling::MaxTrajectorySamples) && (index < Anim::TrajectorySampleCount);
             ++index)
        {
            const Kernel::Coupling::TrajectorySample& sample{InQuery.Trajectory[index]};
            const Anim::Vec3 worldOffset{
                ToModelWorld(PositionValue(sample.X), PositionValue(sample.Y), PositionValue(sample.Z))};
            const Anim::Vec3 localOffset{RotateYawInverse(yaw, worldOffset)};
            Anim::TrajectorySample& target{OutQuery.Trajectory[index]};
            target.Position = Anim::Vec2{localOffset.X, localOffset.Z};
            const Anim::Vec3 worldDirection{ToModelWorld(DirectionValue(sample.DirectionX),
                                                         DirectionValue(sample.DirectionY),
                                                         DirectionValue(sample.DirectionZ))};
            const Anim::Vec3 localDirection{RotateYawInverse(yaw, worldDirection)};
            target.Direction = Anim::Vec2{localDirection.X, localDirection.Z};
            target.Time = static_cast<float>(sample.TimeMilliseconds) * 1.0e-3F;
        }

        const std::uint32_t supportCount{std::min(InQuery.SupportCount, Anim::MaxSupports)};
        OutQuery.SupportCount = supportCount;
        for (std::uint32_t index{0U}; index < supportCount; ++index)
        {
            const Kernel::Coupling::SupportPlane& source{InQuery.Supports[index]};
            Anim::SupportPlane& target{OutQuery.Supports[index]};
            const Anim::Vec3 worldPoint{
                ToModelWorld(PositionValue(source.PointX), PositionValue(source.PointY), PositionValue(source.PointZ))};
            target.Point = RotateYawInverse(yaw, worldPoint - position);
            const Anim::Vec3 worldNormal{ToModelWorld(
                DirectionValue(source.NormalX), DirectionValue(source.NormalY), DirectionValue(source.NormalZ))};
            target.Normal = RotateYawInverse(yaw, worldNormal);
            const Anim::Vec3 worldVelocity{
                ToModelWorld(SpeedValue(source.VelocityX), SpeedValue(source.VelocityY), SpeedValue(source.VelocityZ))};
            target.Velocity = RotateYawInverse(yaw, worldVelocity);
            target.Friction = FractionValue(source.Friction);
            target.FootIndex = (source.Channel == 0x00FFU) ? index : source.Channel;
            target.Flags = 0U;
            if (Kernel::Coupling::HasSupportPlaneFlag(source.Flags, Kernel::Coupling::SupportPlaneFlag::Confirmed))
            {
                target.Flags |= static_cast<std::uint32_t>(Anim::SupportPlaneFlag::Confirmed);
            }
            if (Kernel::Coupling::HasSupportPlaneFlag(source.Flags, Kernel::Coupling::SupportPlaneFlag::Toe))
            {
                target.Flags |= static_cast<std::uint32_t>(Anim::SupportPlaneFlag::Toe);
            }
            if (Kernel::Coupling::HasSupportPlaneFlag(source.Flags, Kernel::Coupling::SupportPlaneFlag::Heel))
            {
                target.Flags |= static_cast<std::uint32_t>(Anim::SupportPlaneFlag::Heel);
            }
            if (Kernel::Coupling::HasSupportPlaneFlag(source.Flags, Kernel::Coupling::SupportPlaneFlag::Moving))
            {
                target.Flags |= static_cast<std::uint32_t>(Anim::SupportPlaneFlag::Moving);
            }
        }

        const std::uint32_t environmentCount{
            std::min(InQuery.EnvironmentCount, static_cast<std::uint32_t>(Anim::MaxEnvironmentProxies))};
        OutQuery.EnvironmentCount = environmentCount;
        for (std::uint32_t index{0U}; index < environmentCount; ++index)
        {
            const Kernel::Coupling::EnvironmentProxy& source{InQuery.Environment[index]};
            Anim::EnvironmentProxy& target{OutQuery.Environment[index]};
            const Anim::Vec3 worldCenter{ToModelWorld(
                PositionValue(source.CenterX), PositionValue(source.CenterY), PositionValue(source.CenterZ))};
            target.Center = RotateYawInverse(yaw, worldCenter - position);
            target.Radii = Anim::Vec2{static_cast<float>(PositionValue(source.RadiusX)),
                                      static_cast<float>(PositionValue(source.RadiusY))};
            target.HeightMin = static_cast<float>(PositionValue(source.HeightMin));
            target.HeightMax = static_cast<float>(PositionValue(source.HeightMax));
            target.Type = source.Type;
            target.Confidence = FractionValue(source.Confidence);
        }
    }

    void BuildKernelMotionQuery(const Anim::MotionQuery& InQuery,
                                const Anim::Vec3& InBodyPositionWorld,
                                Kernel::Coupling::MotionQuery& OutQuery) noexcept
    {
        OutQuery = Kernel::Coupling::MotionQuery{};
        OutQuery.Tick = InQuery.Tick;
        OutQuery.DeltaMicroseconds =
            static_cast<std::uint32_t>(std::lround(static_cast<double>(InQuery.DeltaSeconds) * 1.0e6));

        OutQuery.PositionX = Math::QuantizePosition(static_cast<double>(InBodyPositionWorld.Z));
        OutQuery.PositionY = Math::QuantizePosition(static_cast<double>(InBodyPositionWorld.X));
        OutQuery.PositionZ = Math::QuantizePosition(static_cast<double>(InBodyPositionWorld.Y));
        OutQuery.VelocityX = Math::QuantizeSpeed(static_cast<double>(InQuery.Velocity.Z));
        OutQuery.VelocityY = Math::QuantizeSpeed(static_cast<double>(InQuery.Velocity.X));
        OutQuery.VelocityZ = Math::QuantizeSpeed(static_cast<double>(InQuery.Velocity.Y));

        const Anim::Vec3 forward{std::sin(InQuery.Yaw), 0.0F, std::cos(InQuery.Yaw)};
        OutQuery.FacingX = DirectionX(forward);
        OutQuery.FacingY = DirectionY(forward);
        OutQuery.YawRate = Math::QuantizeAngle(static_cast<double>(InQuery.YawRate));
        OutQuery.Mode = static_cast<Kernel::Coupling::AuthorityMode>(static_cast<std::uint8_t>(InQuery.Mode));
        if (InQuery.Grounded != 0U)
        {
            OutQuery.Flags |= static_cast<std::uint32_t>(Kernel::Coupling::QueryFlag::Grounded);
        }
        if ((InQuery.Flags & Anim::MotionQueryFlagTeleport) != 0U)
        {
            OutQuery.Flags |= static_cast<std::uint32_t>(Kernel::Coupling::QueryFlag::Teleport);
        }
        if ((InQuery.Flags & Anim::MotionQueryFlagReset) != 0U)
        {
            OutQuery.Flags |= static_cast<std::uint32_t>(Kernel::Coupling::QueryFlag::Rollback);
        }
        OutQuery.Gravity = Math::QuantizeSpeed(static_cast<double>(InQuery.Gravity));
        OutQuery.TimeScale = QuantizeFraction(InQuery.TimeScale);
        OutQuery.RequiredClipTags = InQuery.RequiredClipTags;
        OutQuery.ExcludedClipTags = InQuery.ExcludedClipTags;
        OutQuery.MaxCandidateFrameOffset = InQuery.MaxCandidateFrameOffset;

        for (std::uint32_t index{0U};
             (index < Kernel::Coupling::MaxTrajectorySamples) && (index < Anim::TrajectorySampleCount);
             ++index)
        {
            const Anim::TrajectorySample& source{InQuery.Trajectory[index]};
            Kernel::Coupling::TrajectorySample& target{OutQuery.Trajectory[index]};
            const Anim::Vec3 localOffset{source.Position.X, 0.0F, source.Position.Y};
            const Anim::Vec3 worldOffset{ToWorld(InQuery, localOffset) - InQuery.Position};
            double kernelX{0.0};
            double kernelY{0.0};
            double kernelZ{0.0};
            SplitKernelWorld(worldOffset, kernelX, kernelY, kernelZ);
            target.X = Math::QuantizePosition(kernelX);
            target.Y = Math::QuantizePosition(kernelY);
            target.Z = Math::QuantizePosition(kernelZ);
            const Anim::Vec3 worldDirection{
                RotateYaw(InQuery.Yaw, Anim::Vec3{source.Direction.X, 0.0F, source.Direction.Y})};
            target.DirectionX = DirectionX(worldDirection);
            target.DirectionY = DirectionY(worldDirection);
            target.DirectionZ = DirectionZ(worldDirection);
            target.TimeMilliseconds =
                static_cast<std::uint16_t>(std::lround(static_cast<double>(source.Time) * 1000.0));
        }

        const std::uint32_t supportCount{std::min(InQuery.SupportCount, Kernel::Coupling::MaxSupportPlanes)};
        OutQuery.SupportCount = supportCount;
        for (std::uint32_t index{0U}; index < supportCount; ++index)
        {
            const Anim::SupportPlane& source{InQuery.Supports[index]};
            Kernel::Coupling::SupportPlane& target{OutQuery.Supports[index]};
            double kernelX{0.0};
            double kernelY{0.0};
            double kernelZ{0.0};
            SplitKernelWorld(ToWorld(InQuery, source.Point), kernelX, kernelY, kernelZ);
            target.PointX = Math::QuantizePosition(kernelX);
            target.PointY = Math::QuantizePosition(kernelY);
            target.PointZ = Math::QuantizePosition(kernelZ);
            const Anim::Vec3 worldNormal{RotateYaw(InQuery.Yaw, source.Normal)};
            target.NormalX = DirectionX(worldNormal);
            target.NormalY = DirectionY(worldNormal);
            target.NormalZ = DirectionZ(worldNormal);
            const Anim::Vec3 worldVelocity{RotateYaw(InQuery.Yaw, source.Velocity)};
            target.VelocityX = Math::QuantizeSpeed(static_cast<double>(worldVelocity.Z));
            target.VelocityY = Math::QuantizeSpeed(static_cast<double>(worldVelocity.X));
            target.VelocityZ = Math::QuantizeSpeed(static_cast<double>(worldVelocity.Y));
            target.Friction = QuantizeFraction(source.Friction);
            target.Channel = static_cast<std::uint16_t>(
                std::min<std::uint32_t>(source.FootIndex, Kernel::Coupling::MaxSupportPlanes - 1U));
            target.Flags = 0U;
            if (Anim::HasSupportFlag(source.Flags, Anim::SupportPlaneFlag::Confirmed))
            {
                target.Flags |= static_cast<std::uint32_t>(Kernel::Coupling::SupportPlaneFlag::Confirmed);
            }
            if (Anim::HasSupportFlag(source.Flags, Anim::SupportPlaneFlag::Toe))
            {
                target.Flags |= static_cast<std::uint32_t>(Kernel::Coupling::SupportPlaneFlag::Toe);
            }
            if (Anim::HasSupportFlag(source.Flags, Anim::SupportPlaneFlag::Heel))
            {
                target.Flags |= static_cast<std::uint32_t>(Kernel::Coupling::SupportPlaneFlag::Heel);
            }
            if (Anim::HasSupportFlag(source.Flags, Anim::SupportPlaneFlag::Moving))
            {
                target.Flags |= static_cast<std::uint32_t>(Kernel::Coupling::SupportPlaneFlag::Moving);
            }
        }

        const std::uint32_t environmentCount{
            std::min(InQuery.EnvironmentCount, static_cast<std::uint32_t>(Kernel::Coupling::MaxEnvironmentProxies))};
        OutQuery.EnvironmentCount = environmentCount;
        for (std::uint32_t index{0U}; index < environmentCount; ++index)
        {
            const Anim::EnvironmentProxy& source{InQuery.Environment[index]};
            Kernel::Coupling::EnvironmentProxy& target{OutQuery.Environment[index]};
            double kernelX{0.0};
            double kernelY{0.0};
            double kernelZ{0.0};
            SplitKernelWorld(ToWorld(InQuery, source.Center), kernelX, kernelY, kernelZ);
            target.CenterX = Math::QuantizePosition(kernelX);
            target.CenterY = Math::QuantizePosition(kernelY);
            target.CenterZ = Math::QuantizePosition(kernelZ);
            target.RadiusX = Math::QuantizePosition(static_cast<double>(source.Radii.X));
            target.RadiusY = Math::QuantizePosition(static_cast<double>(source.Radii.Y));
            target.HeightMin = Math::QuantizePosition(static_cast<double>(source.HeightMin));
            target.HeightMax = Math::QuantizePosition(static_cast<double>(source.HeightMax));
            target.Type = static_cast<std::uint16_t>(source.Type);
            target.Confidence = QuantizeFraction(source.Confidence);
        }
    }

    void BuildKernelMotionReport(const Anim::MotionReport& InReport,
                                 const Anim::MotionQuery& InQuery,
                                 Kernel::Coupling::MotionReport& OutReport) noexcept
    {
        // 逐脚通道不再进入内核上行契约，本函数只消费报告标量；查询保留在签名里因为
        // 调用点按同一 tick 的数据成对传入。
        static_cast<void>(InQuery);
        OutReport = Kernel::Coupling::MotionReport{};
        OutReport.Tick = InReport.Tick;
        OutReport.QualityFlags = InReport.QualityFlags;

        // 根位移是角色局部量：只换轴，不换空间。
        OutReport.RootDeltaX = Math::QuantizePosition(static_cast<double>(InReport.RootDelta.Z));
        OutReport.RootDeltaY = Math::QuantizePosition(static_cast<double>(InReport.RootDelta.X));
        OutReport.RootDeltaZ = Math::QuantizePosition(static_cast<double>(InReport.RootDelta.Y));
        // 朝向增量与根骨夹角都是模型偏航；L 与模型的正向旋转同为右转。
        OutReport.RootDeltaYaw = Math::QuantizeAngle(static_cast<double>(InReport.RootDeltaYaw));
        OutReport.RootBoneYawOffset = Math::QuantizeAngle(static_cast<double>(InReport.RootBoneYawOffset));
        OutReport.DistanceDelta = Math::QuantizePosition(static_cast<double>(InReport.DistanceDelta));
        // 根运动提取的片段用 RootDelta 对账；原地片段（距离匹配）用距离曲线，竖直不参与。
        OutReport.DeltaSource = Anim::HasQualityFlag(InReport.QualityFlags, Anim::QualityFlag::RootMotionExtracted)
                                    ? static_cast<std::uint8_t>(Kernel::Coupling::MotionDeltaSource::RootMotion)
                                    : static_cast<std::uint8_t>(Kernel::Coupling::MotionDeltaSource::DistanceCurve);

        double balanceX{0.0};
        double balanceY{0.0};
        double balanceZ{0.0};
        SplitKernelWorld(InReport.BalanceProjection, balanceX, balanceY, balanceZ);
        OutReport.BalanceProjectionX = Math::QuantizePosition(balanceX);
        OutReport.BalanceProjectionY = Math::QuantizePosition(balanceY);
        OutReport.BalanceProjectionZ = Math::QuantizePosition(balanceZ);
        OutReport.MinFootHeight = Math::QuantizePosition(static_cast<double>(InReport.MinFootHeight));
        OutReport.FootSlipRatio = QuantizeFraction(InReport.FootSlipRatio);
    }

    void ApplyPoseAdjustment(const Kernel::Coupling::PoseAdjustment& InAdjustment,
                             Anim::Pose& InOutPose,
                             const Anim::Skeleton& InSkeleton) noexcept
    {
        const std::int32_t rootJoint{InSkeleton.RootJoint};
        if ((rootJoint < 0) || (rootJoint >= static_cast<std::int32_t>(InOutPose.Local.size())))
        {
            return;
        }
        // 内核 L (X 前, Y 右, Z 上) -> 模型世界 (X 右, Y 上, Z 前)；偏航同号。
        const Anim::Vec3 offset{static_cast<float>(InAdjustment.Translation.Y),
                                static_cast<float>(InAdjustment.Translation.Z),
                                static_cast<float>(InAdjustment.Translation.X)};
        const float yaw{static_cast<float>(InAdjustment.Yaw)};
        Anim::Transform& root{InOutPose.Local[static_cast<std::size_t>(rootJoint)]};
        root.Translation += offset;
        root.Rotation = Anim::Normalize(Anim::FromAxisAngle(Anim::UpAxis, yaw) * root.Rotation);
        // 纯平移修正只需要整体平移全局变换（各关节平移加同一向量、旋转不变），
        // 不必重走一遍父子链的旋转求值；这是每 tick 都发生的热路径。
        const bool pureTranslation{(std::fabs(yaw) < 1.0e-6F) && (InOutPose.Global.size() == InOutPose.Local.size())};
        if (pureTranslation)
        {
            for (Anim::Transform& joint : InOutPose.Global)
            {
                joint.Translation += offset;
            }
        }
        else
        {
            InOutPose.ComputeGlobals(InSkeleton);
        }
    }
}  // namespace Cbl::Bridge
