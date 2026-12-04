// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-Locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file RootMotion.cpp
 * @brief 根运动账本实现。
 */

#include <Animation/RootMotion.h>

#include <algorithm>
#include <cmath>

namespace
{
    using namespace Cbl::Anim;

    [[nodiscard]] float ShortestAngle(float InFrom, float InTo) noexcept
    {
        const float delta{InTo - InFrom};
        return std::atan2(std::sin(delta), std::cos(delta));
    }

    [[nodiscard]] Vec3 ClampLength(const Vec3& InValue, float InMaxLength, bool& OutClamped) noexcept
    {
        const float length{Length(InValue)};
        if ((length > InMaxLength) && (length > 1.0e-6F) && (InMaxLength > 0.0F))
        {
            OutClamped = true;
            return InValue * (InMaxLength / length);
        }
        return InValue;
    }
}  // namespace

namespace Cbl::Anim
{
    void RootMotionLedger::Reset() noexcept
    {
        State = MotionLedgerState{};
        RequestedMode = AuthorityMode::Blended;
        RequestedModeTicks = 0U;
        Clamped = false;
    }

    void RootMotionLedger::SetRequestedMode(AuthorityMode InMode, const MotionLedgerConfig& InConfig) noexcept
    {
        if (InMode == RequestedMode)
        {
            return;
        }
        RequestedMode = InMode;
        RequestedModeTicks = InConfig.ModeHysteresisTicks;
    }

    void RootMotionLedger::Tick(const Vec3& InBodyDeltaWorld,
                                const Vec3& InAnimationDeltaWorld,
                                float InBodyYawDelta,
                                float InAnimationYawDelta,
                                float InYaw,
                                float InDeltaSeconds,
                                const MotionLedgerConfig& InConfig) noexcept
    {
        // State.Flags 是“本 tick 的质量标记”，不是累计历史：运行时把它整份并进
        // 每帧 MotionReport。旧实现只 OR 不清，一次 clamp 会让 HUD/遥测在此后
        // 每一帧都谎报 RootMotionClamped / CoupledRequest / ModeSwitched。
        State.Flags = 0U;
        if (RequestedMode != State.Mode)
        {
            ++State.ModeTicks;
            if (State.ModeTicks >= std::max(1U, InConfig.ModeHysteresisTicks))
            {
                State.Mode = RequestedMode;
                State.ModeTicks = 0U;
                State.Flags |= static_cast<std::uint32_t>(QualityFlag::ModeSwitched);
            }
            RequestedModeTicks = 0U;
        }
        else
        {
            State.ModeTicks = 0U;
        }

        Clamped = false;
        const Vec3 residualWorld{InAnimationDeltaWorld - InBodyDeltaWorld};
        const float residualYaw{ShortestAngle(InBodyYawDelta, InAnimationYawDelta)};
        State.RootResidual = residualWorld;
        State.RootResidualYaw = residualYaw;

        bool clampedThisTick{false};
        const Vec3 clampedResidual{ClampLength(residualWorld, InConfig.MaxResidual, clampedThisTick)};
        const float clampedYaw{Clamp(residualYaw, -InConfig.MaxYawResidual, InConfig.MaxYawResidual)};
        if (std::fabs(residualYaw) > InConfig.MaxYawResidual)
        {
            clampedThisTick = true;
        }

        if (State.Mode == AuthorityMode::Coupled)
        {
            State.PoseOffset = Vec3{};
            State.YawOffset = 0.0F;
            State.Flags |= static_cast<std::uint32_t>(QualityFlag::CoupledRequest);
        }
        else
        {
            const Vec3 residualModel{Rotate(FromAxisAngle(UpAxis, -InYaw), clampedResidual)};
            const float halfLife{std::max(InConfig.ResidualHalfLife, 1.0e-4F)};
            const float decay{std::exp2(-std::max(InDeltaSeconds, 0.0F) / halfLife)};
            if (State.Mode == AuthorityMode::Blended)
            {
                // 低通到 residual，而不是把 residual 每帧累加进 offset。
                // 每帧累加形式的直流增益是 1/(1-decay)；在 60 Hz、half-life 0.2 s 时
                // 会把 2.7 cm 的残差积到 45 cm，随后每帧触发 clamp 并清空脚锁。
                const float blend{1.0F - decay};
                State.PoseOffset = Lerp(State.PoseOffset, residualModel * InConfig.PoseOffsetGain, blend);
                State.YawOffset = Lerp(State.YawOffset, clampedYaw * InConfig.PoseOffsetGain, blend);
            }
            else
            {
                State.PoseOffset = residualModel;
                State.YawOffset = clampedYaw;
            }
            Vec3 clampedOffset{ClampLength(State.PoseOffset, InConfig.MaxResidual, clampedThisTick)};
            State.PoseOffset = clampedOffset;
            State.YawOffset = Clamp(State.YawOffset, -InConfig.MaxYawResidual, InConfig.MaxYawResidual);
        }

        Clamped = clampedThisTick;
        if (clampedThisTick)
        {
            State.Flags |= static_cast<std::uint32_t>(QualityFlag::RootMotionClamped);
        }
    }

    void RootMotionLedger::ApplyToPose(Pose& InOutPose, const Skeleton& InSkeleton) noexcept
    {
        if ((InSkeleton.RootJoint < 0) || (InSkeleton.RootJoint >= static_cast<std::int32_t>(InOutPose.Local.size())))
        {
            return;
        }
        if (LengthSquared(State.PoseOffset) <= 1.0e-12F && (std::fabs(State.YawOffset) <= 1.0e-6F))
        {
            return;
        }
        InOutPose.Local[static_cast<std::size_t>(InSkeleton.RootJoint)].Translation += State.PoseOffset;
        InOutPose.Local[static_cast<std::size_t>(InSkeleton.RootJoint)].Rotation =
            Normalize(FromAxisAngle(UpAxis, State.YawOffset) *
                      InOutPose.Local[static_cast<std::size_t>(InSkeleton.RootJoint)].Rotation);
        InOutPose.ComputeGlobals(InSkeleton);
    }

    const MotionLedgerState& RootMotionLedger::GetState() const noexcept
    {
        return State;
    }

    bool RootMotionLedger::WasClamped() const noexcept
    {
        return Clamped;
    }

    void RootMotionLedger::ClearClamped() noexcept
    {
        Clamped = false;
    }

    void RootMotionLedger::WriteState(ByteWriter& InOutWriter) const
    {
        InOutWriter.U8(static_cast<std::uint8_t>(State.Mode));
        InOutWriter.U32(State.ModeTicks);
        InOutWriter.F32(State.RootResidual.X);
        InOutWriter.F32(State.RootResidual.Y);
        InOutWriter.F32(State.RootResidual.Z);
        InOutWriter.F32(State.RootResidualYaw);
        InOutWriter.F32(State.PoseOffset.X);
        InOutWriter.F32(State.PoseOffset.Y);
        InOutWriter.F32(State.PoseOffset.Z);
        InOutWriter.F32(State.YawOffset);
        InOutWriter.U32(State.Flags);
        InOutWriter.U8(static_cast<std::uint8_t>(RequestedMode));
        InOutWriter.U32(RequestedModeTicks);
        InOutWriter.Bool(Clamped);
    }

    bool RootMotionLedger::ReadState(ByteReader& InOutReader)
    {
        std::uint8_t mode{0U};
        std::uint8_t requestedMode{0U};
        MotionLedgerState state{};
        bool clamped{false};
        if (!InOutReader.U8(mode) || !InOutReader.U32(state.ModeTicks) || !InOutReader.F32(state.RootResidual.X) ||
            !InOutReader.F32(state.RootResidual.Y) || !InOutReader.F32(state.RootResidual.Z) ||
            !InOutReader.F32(state.RootResidualYaw) || !InOutReader.F32(state.PoseOffset.X) ||
            !InOutReader.F32(state.PoseOffset.Y) || !InOutReader.F32(state.PoseOffset.Z) ||
            !InOutReader.F32(state.YawOffset) || !InOutReader.U32(state.Flags) || !InOutReader.U8(requestedMode) ||
            !InOutReader.U32(RequestedModeTicks) || !InOutReader.Bool(clamped) || (mode > 3U) || (requestedMode > 3U))
        {
            return false;
        }
        state.Mode = static_cast<AuthorityMode>(mode);
        RequestedMode = static_cast<AuthorityMode>(requestedMode);
        State = state;
        Clamped = clamped;
        return true;
    }

    float RootMotionLedger::ComputePlaybackScale(float InBodySpeedMps,
                                                 float InAuthoredSpeedMps,
                                                 const DistanceMatchingConfig& InConfig) noexcept
    {
        if (!(InAuthoredSpeedMps > 1.0e-3F))
        {
            return 1.0F;
        }
        const float speed{std::max(0.0F, InBodySpeedMps)};
        const float scale{speed / InAuthoredSpeedMps};
        return Clamp(scale, InConfig.MinScale, InConfig.MaxScale);
    }
}  // namespace Cbl::Anim
