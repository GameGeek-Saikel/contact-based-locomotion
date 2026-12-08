// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file StateOps.cpp
 * @brief 规范化状态操作的实现。
 */

#include <Cbl/Core/Physics/StateOps.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include <Cbl/Math/Detail/Algorithm.h>
#include <Cbl/Math/FixedMath.h>
#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>

namespace
{
    using Cbl::Kernel::Math::Detail::ClampDirectionRaw;

    /** 方向退化时的回退值：正向的单位向量（+X），取 Q0.15 的最大可表示值。 */
    constexpr std::int16_t DirectionForwardRaw{32767};

    using DirectionAxis = Cbl::Kernel::Math::DirectionAxisScalar;

    /** @return 舍入到最近、远离零的整数除法；分母必须为正。 */
    [[nodiscard]] std::int64_t DivideRoundNearest(std::int64_t InNumerator, std::int64_t InDenominator) noexcept
    {
        if (InNumerator >= 0)
        {
            return (InNumerator + (InDenominator / 2)) / InDenominator;
        }
        return -((-InNumerator + (InDenominator / 2)) / InDenominator);
    }

    [[nodiscard]] bool IsDirectionDegenerate(const Cbl::Kernel::Physics::CanonicalState& InState) noexcept
    {
        return (InState.DirectionX == DirectionAxis{}) && (InState.DirectionY == DirectionAxis{}) &&
               (InState.DirectionZ == DirectionAxis{});
    }
}  // namespace

namespace Cbl::Kernel::Physics
{
    std::int64_t GetDirectionLengthSquared(const CanonicalState& InState) noexcept
    {
        const std::int64_t x{static_cast<std::int64_t>(cnl::to_rep<Math::DirectionAxisScalar>{}(InState.DirectionX))};
        const std::int64_t y{static_cast<std::int64_t>(cnl::to_rep<Math::DirectionAxisScalar>{}(InState.DirectionY))};
        const std::int64_t z{static_cast<std::int64_t>(cnl::to_rep<Math::DirectionAxisScalar>{}(InState.DirectionZ))};
        return (x * x) + (y * y) + (z * z);
    }

    CanonicalState MakeCanonicalState(const CanonicalStateSpec& InSpec) noexcept
    {
        CanonicalState state{};
        state.PositionX = Math::QuantizePosition(InSpec.PositionX);
        state.PositionY = Math::QuantizePosition(InSpec.PositionY);
        state.PositionZ = Math::QuantizePosition(InSpec.PositionZ);
        state.MassGram = Math::QuantizeMass(InSpec.MassKilograms);
        state.YawRate = Math::QuantizeYawRate(InSpec.YawRate);

        const double speed{std::sqrt((InSpec.Velocity.X * InSpec.Velocity.X) + (InSpec.Velocity.Y * InSpec.Velocity.Y) +
                                     (InSpec.Velocity.Z * InSpec.Velocity.Z))};
        if (!std::isfinite(speed) || (speed <= 0.0))
        {
            state.Speed = Math::QuantizeSpeed(0.0);
            state.DirectionX = cnl::from_rep<Math::DirectionAxisScalar, std::int16_t>{}(DirectionForwardRaw);
            state.DirectionY = Math::DirectionAxisScalar{};
            state.DirectionZ = Math::DirectionAxisScalar{};
            return state;
        }

        state.Speed = Math::QuantizeSpeed(speed);
        state.DirectionX = Math::QuantizeDirectionAxis(InSpec.Velocity.X / speed);
        state.DirectionY = Math::QuantizeDirectionAxis(InSpec.Velocity.Y / speed);
        state.DirectionZ = Math::QuantizeDirectionAxis(InSpec.Velocity.Z / speed);
        return NormalizeDirection(state);
    }

    CanonicalState SetVelocity(const CanonicalState& InState, const VelocityVector& InVelocity) noexcept
    {
        CanonicalState state{InState};
        const double speed{
            std::sqrt((InVelocity.X * InVelocity.X) + (InVelocity.Y * InVelocity.Y) + (InVelocity.Z * InVelocity.Z))};
        if (!std::isfinite(speed) || (speed <= 0.0))
        {
            state.Speed = Math::QuantizeSpeed(0.0);
            state.DirectionX = cnl::from_rep<Math::DirectionAxisScalar, std::int16_t>{}(DirectionForwardRaw);
            state.DirectionY = Math::DirectionAxisScalar{};
            state.DirectionZ = Math::DirectionAxisScalar{};
            return state;
        }
        state.Speed = Math::QuantizeSpeed(speed);
        state.DirectionX = Math::QuantizeDirectionAxis(InVelocity.X / speed);
        state.DirectionY = Math::QuantizeDirectionAxis(InVelocity.Y / speed);
        state.DirectionZ = Math::QuantizeDirectionAxis(InVelocity.Z / speed);
        return NormalizeDirection(state);
    }

    VelocityVector GetVelocity(const CanonicalState& InState) noexcept
    {
        const double speed{Math::DequantizeSpeed(InState.Speed)};
        VelocityVector velocity{};
        velocity.X = speed * Math::DequantizeDirectionAxis(InState.DirectionX);
        velocity.Y = speed * Math::DequantizeDirectionAxis(InState.DirectionY);
        velocity.Z = speed * Math::DequantizeDirectionAxis(InState.DirectionZ);
        return velocity;
    }

    CanonicalState SetHorizontalVelocity(const CanonicalState& InState, const VelocityVector& InVelocity) noexcept
    {
        CanonicalState state{InState};
        const double speed{std::sqrt((InVelocity.X * InVelocity.X) + (InVelocity.Y * InVelocity.Y))};
        if (!std::isfinite(speed) || (speed <= 0.0))
        {
            state.Speed = Math::QuantizeSpeed(0.0);
            state.DirectionX = cnl::from_rep<Math::DirectionAxisScalar, std::int16_t>{}(DirectionForwardRaw);
            state.DirectionY = Math::DirectionAxisScalar{};
            state.DirectionZ = Math::DirectionAxisScalar{};
            return state;
        }
        state.DirectionX = Math::QuantizeDirectionAxis(InVelocity.X / speed);
        state.DirectionY = Math::QuantizeDirectionAxis(InVelocity.Y / speed);
        state.DirectionZ = Math::DirectionAxisScalar{};
        state = NormalizeDirection(state);
        const double length{std::sqrt(
            (Math::DequantizeDirectionAxis(state.DirectionX) * Math::DequantizeDirectionAxis(state.DirectionX)) +
            (Math::DequantizeDirectionAxis(state.DirectionY) * Math::DequantizeDirectionAxis(state.DirectionY)))};
        state.Speed = Math::QuantizeSpeed((length > 1.0e-9) ? (speed / length) : 0.0);
        return state;
    }

    CanonicalState ClampSpeed(const CanonicalState& InState, double InMaxSpeed) noexcept
    {
        CanonicalState clamped{InState};

        Math::SpeedScalar limited{Math::QuantizeSpeed(InMaxSpeed)};
        if ((InMaxSpeed < 0.0) || (!std::isfinite(InMaxSpeed)))
        {
            limited = Math::QuantizeSpeed(0.0);
        }
        if (limited < Math::SpeedScalar{})
        {
            limited = Math::SpeedScalar{};
        }

        if (clamped.Speed > limited)
        {
            clamped.Speed = limited;
        }
        if (clamped.Speed < Math::SpeedScalar{})
        {
            clamped.Speed = Math::SpeedScalar{};
        }
        if (IsDirectionDegenerate(clamped))
        {
            clamped.Speed = Math::SpeedScalar{};
        }
        return clamped;
    }

    CanonicalState NormalizeDirection(const CanonicalState& InState) noexcept
    {
        CanonicalState normalized{InState};
        if (IsDirectionDegenerate(InState))
        {
            normalized.DirectionX = cnl::from_rep<Math::DirectionAxisScalar, std::int16_t>{}(DirectionForwardRaw);
            normalized.DirectionY = Math::DirectionAxisScalar{};
            normalized.DirectionZ = Math::DirectionAxisScalar{};
            return normalized;
        }

        const std::int64_t x{static_cast<std::int64_t>(cnl::to_rep<Math::DirectionAxisScalar>{}(InState.DirectionX))};
        const std::int64_t y{static_cast<std::int64_t>(cnl::to_rep<Math::DirectionAxisScalar>{}(InState.DirectionY))};
        const std::int64_t z{static_cast<std::int64_t>(cnl::to_rep<Math::DirectionAxisScalar>{}(InState.DirectionZ))};

        // 目标模长 32768（Q0.15 的单位长度）。len2 << 30 即 (len × 2^15)^2，
        // 其整数平方根就是「模长 × 32768」，用它做分母即可把分量缩放到单位长度。
        const std::uint64_t LengthSquared{static_cast<std::uint64_t>((x * x) + (y * y) + (z * z))};
        const std::uint64_t ScaledLength{Math::IntegerSqrt(LengthSquared << 30U)};
        if (ScaledLength == 0U)
        {
            return normalized;
        }

        const std::int64_t divisor{static_cast<std::int64_t>(ScaledLength)};
        constexpr std::int64_t UnitSquared{Math::DirectionUnitRaw * Math::DirectionUnitRaw};
        normalized.DirectionX = cnl::from_rep<Math::DirectionAxisScalar, std::int16_t>{}(
            ClampDirectionRaw(DivideRoundNearest(x * UnitSquared, divisor)));
        normalized.DirectionY = cnl::from_rep<Math::DirectionAxisScalar, std::int16_t>{}(
            ClampDirectionRaw(DivideRoundNearest(y * UnitSquared, divisor)));
        normalized.DirectionZ = cnl::from_rep<Math::DirectionAxisScalar, std::int16_t>{}(
            ClampDirectionRaw(DivideRoundNearest(z * UnitSquared, divisor)));
        return normalized;
    }

    void ResetWorkingState(const CanonicalState& InState, WorkingState& OutWorking) noexcept
    {
        OutWorking = WorkingState{};
        OutWorking.PositionX = Math::DequantizePosition(InState.PositionX);
        OutWorking.PositionY = Math::DequantizePosition(InState.PositionY);
        OutWorking.PositionZ = Math::DequantizePosition(InState.PositionZ);
        const VelocityVector velocity{GetVelocity(InState)};
        OutWorking.VelocityX = velocity.X;
        OutWorking.VelocityY = velocity.Y;
        OutWorking.VelocityZ = velocity.Z;
    }

    CanonicalState RelockDown(const CanonicalState& InState, const RelockInput& InInput) noexcept
    {
        if ((InInput.TickIndex % Math::RelockPeriodTicks) != 0U)
        {
            return InState;
        }

        CanonicalState relocked{InState};
        relocked.Speed = Math::RelockDownSpeed(InInput.WorkingSpeed);
        relocked.YawRate = Math::RelockDownYawRate(InInput.WorkingYawRate);
        return relocked;
    }
}  // namespace Cbl::Kernel::Physics
