// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file StateOps.cpp
 * @brief 规范化状态操作的实现。
 */

#include <cbl/state/StateOps.h>

#include <cbl/fixed/Quanta.h>
#include <cbl/fixed/Quantization.h>

#include <cmath>
#include <cstdint>
#include <limits>

namespace
{
    /** 方向分量的合法区间：Q0.15 的 [-1, 1]。 */
    constexpr std::int64_t DirectionMinRaw{-32768};
    constexpr std::int64_t DirectionMaxRaw{32767};

    /** Q0.15 的单位长度原始值。 */
    constexpr std::int64_t DirectionUnitRaw{32768};

    /** 方向退化时的回退值：正向的单位向量（+X），取 Q0.15 的最大可表示值。 */
    constexpr std::int16_t DirectionForwardRaw{32767};

    /** 方向单轴的定标类型别名；匿名命名空间里用全限定名太长。 */
    using DirectionAxis = Cbl::Kernel::Numeric::DirectionAxisScalar;

    /** @return 无符号整数的平方根（牛顿迭代，向下取整）。 */
    [[nodiscard]] std::uint64_t IntegerSqrt(std::uint64_t InValue) noexcept
    {
        if (InValue == 0U)
        {
            return 0U;
        }

        std::uint64_t guess{InValue};
        std::uint64_t next{(guess + 1U) / 2U};
        while (next < guess)
        {
            guess = next;
            next = (guess + InValue / guess) / 2U;
        }
        return guess;
    }

    /** @return 舍入到最近、远离零的整数除法；分母必须为正。 */
    [[nodiscard]] std::int64_t DivideRoundNearest(std::int64_t InNumerator, std::int64_t InDenominator) noexcept
    {
        if (InNumerator >= 0)
        {
            return (InNumerator + (InDenominator / 2)) / InDenominator;
        }
        return -((-InNumerator + (InDenominator / 2)) / InDenominator);
    }

    /** @return 把 64 位中间值夹到方向分量区间。 */
    [[nodiscard]] std::int16_t ClampToDirectionRange(std::int64_t InValue) noexcept
    {
        if (InValue > DirectionMaxRaw)
        {
            return static_cast<std::int16_t>(DirectionMaxRaw);
        }
        if (InValue < DirectionMinRaw)
        {
            return static_cast<std::int16_t>(DirectionMinRaw);
        }
        return static_cast<std::int16_t>(InValue);
    }

    /** @return 方向是否退化为零向量。 */
    [[nodiscard]] bool IsDirectionDegenerate(const Cbl::Kernel::State::CanonicalState& InState) noexcept
    {
        return (InState.DirectionX == DirectionAxis{}) && (InState.DirectionY == DirectionAxis{}) &&
               (InState.DirectionZ == DirectionAxis{});
    }
}  // namespace

namespace Cbl::Kernel::State
{
    std::int64_t GetDirectionLengthSquared(const CanonicalState& InState) noexcept
    {
        const std::int64_t x{
            static_cast<std::int64_t>(cnl::to_rep<Numeric::DirectionAxisScalar>{}(InState.DirectionX))};
        const std::int64_t y{
            static_cast<std::int64_t>(cnl::to_rep<Numeric::DirectionAxisScalar>{}(InState.DirectionY))};
        const std::int64_t z{
            static_cast<std::int64_t>(cnl::to_rep<Numeric::DirectionAxisScalar>{}(InState.DirectionZ))};
        return (x * x) + (y * y) + (z * z);
    }

    CanonicalState MakeCanonicalState(const CanonicalStateSpec& InSpec) noexcept
    {
        CanonicalState state{};
        state.PositionX = Fixed::QuantizePosition(InSpec.PositionX);
        state.PositionY = Fixed::QuantizePosition(InSpec.PositionY);
        state.PositionZ = Fixed::QuantizePosition(InSpec.PositionZ);
        state.MassGram = Fixed::QuantizeMass(InSpec.MassKilograms);
        state.YawRate = Fixed::QuantizeYawRate(InSpec.YawRate);

        const double speed{std::sqrt((InSpec.Velocity.X * InSpec.Velocity.X) + (InSpec.Velocity.Y * InSpec.Velocity.Y) +
                                     (InSpec.Velocity.Z * InSpec.Velocity.Z))};
        if (!std::isfinite(speed) || (speed <= 0.0))
        {
            state.Speed = Fixed::QuantizeSpeed(0.0);
            state.DirectionX = cnl::from_rep<Numeric::DirectionAxisScalar, std::int16_t>{}(DirectionForwardRaw);
            state.DirectionY = Numeric::DirectionAxisScalar{};
            state.DirectionZ = Numeric::DirectionAxisScalar{};
            return state;
        }

        state.Speed = Fixed::QuantizeSpeed(speed);
        state.DirectionX = Fixed::QuantizeDirectionAxis(InSpec.Velocity.X / speed);
        state.DirectionY = Fixed::QuantizeDirectionAxis(InSpec.Velocity.Y / speed);
        state.DirectionZ = Fixed::QuantizeDirectionAxis(InSpec.Velocity.Z / speed);
        return NormalizeDirection(state);
    }

    VelocityVector GetVelocity(const CanonicalState& InState) noexcept
    {
        const double speed{Fixed::DequantizeSpeed(InState.Speed)};
        VelocityVector velocity{};
        velocity.X = speed * Fixed::DequantizeDirectionAxis(InState.DirectionX);
        velocity.Y = speed * Fixed::DequantizeDirectionAxis(InState.DirectionY);
        velocity.Z = speed * Fixed::DequantizeDirectionAxis(InState.DirectionZ);
        return velocity;
    }

    CanonicalState ClampSpeed(const CanonicalState& InState, double InMaxSpeed) noexcept
    {
        CanonicalState clamped{InState};

        Numeric::SpeedScalar limited{Fixed::QuantizeSpeed(InMaxSpeed)};
        if ((InMaxSpeed < 0.0) || (!std::isfinite(InMaxSpeed)))
        {
            limited = Fixed::QuantizeSpeed(0.0);
        }
        if (limited < Numeric::SpeedScalar{})
        {
            limited = Numeric::SpeedScalar{};
        }

        if (clamped.Speed > limited)
        {
            clamped.Speed = limited;
        }
        if (clamped.Speed < Numeric::SpeedScalar{})
        {
            clamped.Speed = Numeric::SpeedScalar{};
        }
        if (IsDirectionDegenerate(clamped))
        {
            clamped.Speed = Numeric::SpeedScalar{};
        }
        return clamped;
    }

    CanonicalState NormalizeDirection(const CanonicalState& InState) noexcept
    {
        CanonicalState normalized{InState};
        if (IsDirectionDegenerate(InState))
        {
            normalized.DirectionX = cnl::from_rep<Numeric::DirectionAxisScalar, std::int16_t>{}(DirectionForwardRaw);
            normalized.DirectionY = Numeric::DirectionAxisScalar{};
            normalized.DirectionZ = Numeric::DirectionAxisScalar{};
            return normalized;
        }

        const std::int64_t x{
            static_cast<std::int64_t>(cnl::to_rep<Numeric::DirectionAxisScalar>{}(InState.DirectionX))};
        const std::int64_t y{
            static_cast<std::int64_t>(cnl::to_rep<Numeric::DirectionAxisScalar>{}(InState.DirectionY))};
        const std::int64_t z{
            static_cast<std::int64_t>(cnl::to_rep<Numeric::DirectionAxisScalar>{}(InState.DirectionZ))};

        // 目标模长 32768（Q0.15 的单位长度）。len2 << 30 即 (len × 2^15)^2，
        // 其整数平方根就是「模长 × 32768」，用它做分母即可把分量缩放到单位长度。
        const std::uint64_t length_squared{static_cast<std::uint64_t>((x * x) + (y * y) + (z * z))};
        const std::uint64_t scaled_length{IntegerSqrt(length_squared << 30U)};
        if (scaled_length == 0U)
        {
            return normalized;
        }

        const std::int64_t divisor{static_cast<std::int64_t>(scaled_length)};
        constexpr std::int64_t unit_squared{DirectionUnitRaw * DirectionUnitRaw};
        normalized.DirectionX = cnl::from_rep<Numeric::DirectionAxisScalar, std::int16_t>{}(
            ClampToDirectionRange(DivideRoundNearest(x * unit_squared, divisor)));
        normalized.DirectionY = cnl::from_rep<Numeric::DirectionAxisScalar, std::int16_t>{}(
            ClampToDirectionRange(DivideRoundNearest(y * unit_squared, divisor)));
        normalized.DirectionZ = cnl::from_rep<Numeric::DirectionAxisScalar, std::int16_t>{}(
            ClampToDirectionRange(DivideRoundNearest(z * unit_squared, divisor)));
        return normalized;
    }

    CanonicalState RelockDown(const CanonicalState& InState, const RelockInput& InInput) noexcept
    {
        if ((InInput.TickIndex % Fixed::RelockPeriodTicks) != 0U)
        {
            return InState;
        }

        CanonicalState relocked{InState};
        relocked.Speed = Fixed::RelockDownSpeed(InInput.WorkingSpeed);
        relocked.YawRate = Fixed::RelockDownYawRate(InInput.WorkingYawRate);
        return relocked;
    }
}  // namespace Cbl::Kernel::State
