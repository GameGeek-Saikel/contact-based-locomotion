// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FixedIntegrator.cpp
 * @brief 定点单 tick 求解的实现。
 */

#include <cbl/impulse/FixedIntegrator.h>

#include <cbl/fixed/FixedMath.h>
#include <cbl/fixed/Quanta.h>
#include <cbl/fixed/Quantization.h>
#include <cbl/numeric/Cnl.h>
#include <cbl/state/StateOps.h>

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>

namespace
{
    using Cbl::Kernel::Fixed::MulDivRound;
    using Cbl::Kernel::Fixed::MulShiftRound;
    using Cbl::Kernel::Fixed::ShiftRightFloor;
    using Cbl::Kernel::Fixed::ShiftRightRound;

    /** 位置：规范化状态 2^-12 → 工位层 2^-24，保护位 12 位。 */
    constexpr std::uint32_t PositionGuardBits{12U};

    // 位置放大用乘法而不是左移：带符号左移虽然 C++20 已定义为乘 2 的幂，
    // 但 UBSan 的 shift-base 检查仍会报负值左移；乘法语义相同且没有这类争议。
    constexpr std::int64_t GuardScale{1LL << PositionGuardBits};

    /** 速度：规范化速度分量是 speed(2^-16) × dir(2^-15) = 2^-31 → 工位层 2^-24。 */
    constexpr std::uint32_t VelocityReconstructShift{7U};

    /** 阻尼因子的定点位数：1/2^24 精度，乘数上界 2^32 × 2^24 = 2^56 不溢出。 */
    constexpr std::uint32_t DampingFactorBits{24U};

    /** 平方和前的归一化目标位数：保证平方和不超过 2^42。 */
    constexpr std::uint32_t SqrtNormalizeBits{20U};

    /** 方向量化目标：Q0.15 的单位长度。 */
    constexpr std::int64_t FixedScale{32768};

    /** @return 由规范化速率与方向分量重建速度分量（2^-24 m/s）。 */
    [[nodiscard]] std::int64_t ReconstructVelocity(std::int64_t InSpeed, std::int64_t InDirectionAxis) noexcept
    {
        return ShiftRightRound(InSpeed * InDirectionAxis, VelocityReconstructShift);
    }

    /** @return 三个分量的模长（2^-24 刻度），用归一化避免平方和溢出。 */
    [[nodiscard]] std::int64_t GetVelocityMagnitude(std::int64_t InX, std::int64_t InY, std::int64_t InZ) noexcept
    {
        const std::uint64_t max_component{static_cast<std::uint64_t>(
            std::max(std::max(Cbl::Kernel::Fixed::Magnitude(InX), Cbl::Kernel::Fixed::Magnitude(InY)),
                     Cbl::Kernel::Fixed::Magnitude(InZ)))};
        if (max_component == 0U)
        {
            return 0;
        }

        const std::uint32_t width{static_cast<std::uint32_t>(std::bit_width(max_component))};
        const std::uint32_t shift{(width > SqrtNormalizeBits) ? (width - SqrtNormalizeBits) : 0U};

        const std::int64_t scaled_x{ShiftRightRound(InX, shift)};
        const std::int64_t scaled_y{ShiftRightRound(InY, shift)};
        const std::int64_t scaled_z{ShiftRightRound(InZ, shift)};
        const std::uint64_t sum{
            static_cast<std::uint64_t>((scaled_x * scaled_x) + (scaled_y * scaled_y) + (scaled_z * scaled_z))};
        const std::uint64_t magnitude{Cbl::Kernel::Fixed::IntegerSqrt(sum)};
        return static_cast<std::int64_t>(magnitude << shift);
    }

    /** @return 方向分量的量化原值（Q0.15）。 */
    [[nodiscard]] std::int16_t QuantizeDirectionComponent(std::int64_t InVelocity, std::int64_t InMagnitude) noexcept
    {
        if (InMagnitude <= 0)
        {
            return 0;
        }
        const std::int64_t raw{MulDivRound(InVelocity, static_cast<std::int64_t>(FixedScale), InMagnitude)};
        if (raw > 32767)
        {
            return 32767;
        }
        if (raw < -32768)
        {
            return -32768;
        }
        return static_cast<std::int16_t>(raw);
    }
}  // namespace

namespace Cbl::Kernel::Impulse
{
    void LoadFromCanonical(const State::CanonicalState& InState, Numeric::FixedWorkingState& InOutWorking) noexcept
    {
        const std::int64_t position_x{cnl::to_rep<Numeric::PositionScalar>{}(InState.PositionX)};
        const std::int64_t position_y{cnl::to_rep<Numeric::PositionScalar>{}(InState.PositionY)};
        const std::int64_t position_z{cnl::to_rep<Numeric::PositionScalar>{}(InState.PositionZ)};
        InOutWorking.PositionX = (position_x * GuardScale) + InOutWorking.PositionResidualX;
        InOutWorking.PositionY = (position_y * GuardScale) + InOutWorking.PositionResidualY;
        InOutWorking.PositionZ = (position_z * GuardScale) + InOutWorking.PositionResidualZ;

        const std::int64_t speed{cnl::to_rep<Numeric::SpeedScalar>{}(InState.Speed)};
        const std::int64_t direction_x{cnl::to_rep<Numeric::DirectionAxisScalar>{}(InState.DirectionX)};
        const std::int64_t direction_y{cnl::to_rep<Numeric::DirectionAxisScalar>{}(InState.DirectionY)};
        const std::int64_t direction_z{cnl::to_rep<Numeric::DirectionAxisScalar>{}(InState.DirectionZ)};
        InOutWorking.VelocityX = ReconstructVelocity(speed, direction_x) + InOutWorking.VelocityResidualX;
        InOutWorking.VelocityY = ReconstructVelocity(speed, direction_y) + InOutWorking.VelocityResidualY;
        InOutWorking.VelocityZ = ReconstructVelocity(speed, direction_z) + InOutWorking.VelocityResidualZ;
    }

    FixedStepResult FixedStep(const FixedStepInput& InInput) noexcept
    {
        FixedStepResult result{};
        result.State = InInput.State;
        result.Working = InInput.Working;

        const std::uint32_t mass_gram{cnl::to_rep<Numeric::MassScalar>{}(InInput.State.MassGram)};
        if ((mass_gram == 0U) || (InInput.Delta.Numerator == 0U) || (InInput.Delta.Denominator == 0U))
        {
            return result;
        }

        const std::int64_t numerator{static_cast<std::int64_t>(InInput.Delta.Numerator)};
        const std::int64_t denominator{static_cast<std::int64_t>(InInput.Delta.Denominator)};
        Numeric::FixedWorkingState& working{result.Working};
        LoadFromCanonical(InInput.State, working);

        // 1) 已授权冲量：Δv_work = J_raw × 1000 × 2^(24-16) / mass_gram（瞬时速度增量，不乘 dt）。
        constexpr std::int64_t impulse_scale{1000LL << (Fixed::VelocityWorkFractionBits - 16U)};
        const std::int64_t impulse_x{cnl::to_rep<Numeric::ImpulseScalar>{}(Fixed::QuantizeImpulse(InInput.Impulse.X))};
        const std::int64_t impulse_y{cnl::to_rep<Numeric::ImpulseScalar>{}(Fixed::QuantizeImpulse(InInput.Impulse.Y))};
        const std::int64_t impulse_z{cnl::to_rep<Numeric::ImpulseScalar>{}(Fixed::QuantizeImpulse(InInput.Impulse.Z))};
        working.VelocityX += MulDivRound(impulse_x, impulse_scale, static_cast<std::int64_t>(mass_gram));
        working.VelocityY += MulDivRound(impulse_y, impulse_scale, static_cast<std::int64_t>(mass_gram));
        working.VelocityZ += MulDivRound(impulse_z, impulse_scale, static_cast<std::int64_t>(mass_gram));

        // 位置积分的梯形起点：**冲量之后**的速度（冲量在步首瞬时生效）。
        const std::int64_t velocity_after_impulse_x{working.VelocityX};
        const std::int64_t velocity_after_impulse_y{working.VelocityY};
        const std::int64_t velocity_after_impulse_z{working.VelocityZ};

        // 2) 介质项：重力（沿 -Z）与隐式线性阻尼。
        if (InInput.Medium.Gravity != 0.0)
        {
            const std::int64_t gravity{
                Fixed::FromScaledDouble(InInput.Medium.Gravity, Fixed::VelocityWorkFractionBits)};
            const std::int64_t sustained_delta_z{MulDivRound(gravity, numerator, denominator)};
            working.VelocityZ -= sustained_delta_z;
        }

        if ((InInput.Medium.LinearDamping > 0.0) && std::isfinite(InInput.Medium.LinearDamping))
        {
            const double delta_seconds{static_cast<double>(numerator) / static_cast<double>(denominator)};
            const double factor{1.0 / (1.0 + (InInput.Medium.LinearDamping * delta_seconds))};
            const double scaled_factor{std::round(factor * static_cast<double>(1ULL << DampingFactorBits))};
            const std::int64_t damping_factor{static_cast<std::int64_t>(scaled_factor)};
            working.VelocityX = MulShiftRound(working.VelocityX, damping_factor, DampingFactorBits);
            working.VelocityY = MulShiftRound(working.VelocityY, damping_factor, DampingFactorBits);
            working.VelocityZ = MulShiftRound(working.VelocityZ, damping_factor, DampingFactorBits);
        }

        // 3) 位置积分：p += ½·(v_冲量后 + v_末)·dt。恒定加速度下解析精确，因此结果与
        //    物理更新率无关；分母乘 2 对应 (v_impulse + v_final) / 2。
        const std::int64_t doubled_denominator{denominator * 2};
        working.PositionX += MulDivRound(working.VelocityX + velocity_after_impulse_x, numerator, doubled_denominator);
        working.PositionY += MulDivRound(working.VelocityY + velocity_after_impulse_y, numerator, doubled_denominator);
        working.PositionZ += MulDivRound(working.VelocityZ + velocity_after_impulse_z, numerator, doubled_denominator);

        // 有效速度（工位单位）：(p1 − p0) / dt = ½·(v_冲量后 + v_末)，供接触扫掠与投影使用。
        result.EffectiveVelocity.X = ShiftRightRound(working.VelocityX + velocity_after_impulse_x, 1U);
        result.EffectiveVelocity.Y = ShiftRightRound(working.VelocityY + velocity_after_impulse_y, 1U);
        result.EffectiveVelocity.Z = ShiftRightRound(working.VelocityZ + velocity_after_impulse_z, 1U);

        // 4) 量化回写。
        result.State.PositionX = cnl::from_rep<Numeric::PositionScalar, std::int64_t>{}(
            ShiftRightRound(working.PositionX, PositionGuardBits));
        result.State.PositionY = cnl::from_rep<Numeric::PositionScalar, std::int64_t>{}(
            ShiftRightRound(working.PositionY, PositionGuardBits));
        result.State.PositionZ = cnl::from_rep<Numeric::PositionScalar, std::int64_t>{}(
            ShiftRightRound(working.PositionZ, PositionGuardBits));

        const std::int64_t magnitude{GetVelocityMagnitude(working.VelocityX, working.VelocityY, working.VelocityZ)};
        std::int64_t speed_raw{ShiftRightRound(magnitude, Fixed::VelocityWorkFractionBits - 16U)};

        // 5) 周期重锁：只作用于速率（位置不动），且必须向下取整。
        if ((InInput.StepIndex % static_cast<std::uint64_t>(Fixed::RelockPeriodTicks)) == 0U)
        {
            speed_raw = ShiftRightFloor(magnitude, Fixed::VelocityWorkFractionBits - 16U);
        }
        if (speed_raw < 0)
        {
            speed_raw = 0;
        }
        if (speed_raw > static_cast<std::int64_t>(std::numeric_limits<std::int32_t>::max()))  // CBL-ALLOW: 饱和，非恒真
        {
            speed_raw = std::numeric_limits<std::int32_t>::max();
        }
        result.State.Speed = cnl::from_rep<Numeric::SpeedScalar, std::int32_t>{}(static_cast<std::int32_t>(speed_raw));

        if (magnitude > 0)
        {
            result.State.DirectionX = cnl::from_rep<Numeric::DirectionAxisScalar, std::int16_t>{}(
                QuantizeDirectionComponent(working.VelocityX, magnitude));
            result.State.DirectionY = cnl::from_rep<Numeric::DirectionAxisScalar, std::int16_t>{}(
                QuantizeDirectionComponent(working.VelocityY, magnitude));
            result.State.DirectionZ = cnl::from_rep<Numeric::DirectionAxisScalar, std::int16_t>{}(
                QuantizeDirectionComponent(working.VelocityZ, magnitude));
        }
        result.State = State::NormalizeDirection(result.State);

        // 6) 残差回灌：工位值与反量化后的规范化状态之差。
        const std::int64_t written_position_x{cnl::to_rep<Numeric::PositionScalar>{}(result.State.PositionX)};
        const std::int64_t written_position_y{cnl::to_rep<Numeric::PositionScalar>{}(result.State.PositionY)};
        const std::int64_t written_position_z{cnl::to_rep<Numeric::PositionScalar>{}(result.State.PositionZ)};
        working.PositionResidualX = working.PositionX - (written_position_x * GuardScale);
        working.PositionResidualY = working.PositionY - (written_position_y * GuardScale);
        working.PositionResidualZ = working.PositionZ - (written_position_z * GuardScale);

        const std::int64_t written_speed{cnl::to_rep<Numeric::SpeedScalar>{}(result.State.Speed)};
        working.VelocityResidualX =
            working.VelocityX -
            ReconstructVelocity(written_speed, cnl::to_rep<Numeric::DirectionAxisScalar>{}(result.State.DirectionX));
        working.VelocityResidualY =
            working.VelocityY -
            ReconstructVelocity(written_speed, cnl::to_rep<Numeric::DirectionAxisScalar>{}(result.State.DirectionY));
        working.VelocityResidualZ =
            working.VelocityZ -
            ReconstructVelocity(written_speed, cnl::to_rep<Numeric::DirectionAxisScalar>{}(result.State.DirectionZ));
        return result;
    }
}  // namespace Cbl::Kernel::Impulse
