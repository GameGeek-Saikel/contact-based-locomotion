// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FixedIntegrator.cpp
 * @brief 定点恒定物理步求解的实现。
 */

#include <Cbl/Core/Physics/FixedIntegrator.h>

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>

#include <Cbl/Math/FixedMath.h>
#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Math/Scalars.h>
#include <Cbl/Core/Physics/StateOps.h>

namespace
{
    using Cbl::Kernel::Math::DirectionUnitRaw;
    using Cbl::Kernel::Math::MulDivRound;
    using Cbl::Kernel::Math::MulShiftRound;
    using Cbl::Kernel::Math::ShiftRightFloor;
    using Cbl::Kernel::Math::ShiftRightRound;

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

    /** @return 由规范化速率与方向分量重建速度分量（2^-24 m/s）。 */
    [[nodiscard]] std::int64_t ReconstructVelocity(std::int64_t InSpeed, std::int64_t InDirectionAxis) noexcept
    {
        return ShiftRightRound(InSpeed * InDirectionAxis, VelocityReconstructShift);
    }

    /** @return 三个分量的模长（2^-24 刻度），用归一化避免平方和溢出。 */
    [[nodiscard]] std::int64_t GetVelocityMagnitude(std::int64_t InX, std::int64_t InY, std::int64_t InZ) noexcept
    {
        const std::uint64_t MaxComponent{static_cast<std::uint64_t>(
            std::max(std::max(Cbl::Kernel::Math::Magnitude(InX), Cbl::Kernel::Math::Magnitude(InY)),
                     Cbl::Kernel::Math::Magnitude(InZ)))};
        if (MaxComponent == 0U)
        {
            return 0;
        }

        const std::uint32_t width{static_cast<std::uint32_t>(std::bit_width(MaxComponent))};
        const std::uint32_t shift{(width > SqrtNormalizeBits) ? (width - SqrtNormalizeBits) : 0U};

        const std::int64_t ScaledX{ShiftRightRound(InX, shift)};
        const std::int64_t ScaledY{ShiftRightRound(InY, shift)};
        const std::int64_t ScaledZ{ShiftRightRound(InZ, shift)};
        const std::uint64_t sum{
            static_cast<std::uint64_t>((ScaledX * ScaledX) + (ScaledY * ScaledY) + (ScaledZ * ScaledZ))};
        const std::uint64_t magnitude{Cbl::Kernel::Math::IntegerSqrt(sum)};
        return static_cast<std::int64_t>(magnitude << shift);
    }

    /** @return 方向分量的量化原值（Q0.15）。 */
    [[nodiscard]] std::int16_t QuantizeDirectionComponent(std::int64_t InVelocity, std::int64_t InMagnitude) noexcept
    {
        if (InMagnitude <= 0)
        {
            return 0;
        }
        const std::int64_t raw{MulDivRound(InVelocity, DirectionUnitRaw, InMagnitude)};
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

namespace Cbl::Kernel::Physics
{
    void LoadFromCanonical(const Physics::CanonicalState& InState, Physics::FixedWorkingState& InOutWorking) noexcept
    {
        const std::int64_t PositionX{cnl::to_rep<Math::PositionScalar>{}(InState.PositionX)};
        const std::int64_t PositionY{cnl::to_rep<Math::PositionScalar>{}(InState.PositionY)};
        const std::int64_t PositionZ{cnl::to_rep<Math::PositionScalar>{}(InState.PositionZ)};
        InOutWorking.PositionX = (PositionX * GuardScale) + InOutWorking.PositionResidualX;
        InOutWorking.PositionY = (PositionY * GuardScale) + InOutWorking.PositionResidualY;
        InOutWorking.PositionZ = (PositionZ * GuardScale) + InOutWorking.PositionResidualZ;

        const std::int64_t speed{cnl::to_rep<Math::SpeedScalar>{}(InState.Speed)};
        const std::int64_t DirectionX{cnl::to_rep<Math::DirectionAxisScalar>{}(InState.DirectionX)};
        const std::int64_t DirectionY{cnl::to_rep<Math::DirectionAxisScalar>{}(InState.DirectionY)};
        const std::int64_t DirectionZ{cnl::to_rep<Math::DirectionAxisScalar>{}(InState.DirectionZ)};
        InOutWorking.VelocityX = ReconstructVelocity(speed, DirectionX) + InOutWorking.VelocityResidualX;
        InOutWorking.VelocityY = ReconstructVelocity(speed, DirectionY) + InOutWorking.VelocityResidualY;
        InOutWorking.VelocityZ = ReconstructVelocity(speed, DirectionZ) + InOutWorking.VelocityResidualZ;
    }

    FixedStepResult FixedStep(const FixedStepInput& InInput) noexcept
    {
        FixedStepResult result{};
        result.State = InInput.State;
        result.Working = InInput.Working;

        const std::uint32_t MassGram{cnl::to_rep<Math::MassScalar>{}(InInput.State.MassGram)};
        if ((MassGram == 0U) || (InInput.Delta.Numerator == 0U) || (InInput.Delta.Denominator == 0U))
        {
            return result;
        }

        const bool finiteInput{std::isfinite(InInput.Impulse.X) && std::isfinite(InInput.Impulse.Y) &&
                               std::isfinite(InInput.Impulse.Z) && std::isfinite(InInput.SustainedImpulse.X) &&
                               std::isfinite(InInput.SustainedImpulse.Y) && std::isfinite(InInput.SustainedImpulse.Z) &&
                               std::isfinite(InInput.Medium.Gravity) && std::isfinite(InInput.Medium.LinearDamping) &&
                               std::isfinite(InInput.Medium.Density) &&
                               std::isfinite(InInput.Medium.DisplacedVolumeCubicMeters)};
        if (!finiteInput)
        {
            return result;
        }

        const std::int64_t numerator{static_cast<std::int64_t>(InInput.Delta.Numerator)};
        const std::int64_t denominator{static_cast<std::int64_t>(InInput.Delta.Denominator)};
        Physics::FixedWorkingState& working{result.Working};
        LoadFromCanonical(InInput.State, working);

        // 1) 已授权冲量：Δv_work = J_raw × 1000 × 2^(24-16) / MassGram（瞬时速度增量，不乘 dt）。
        constexpr std::int64_t ImpulseScale{1000LL << (Math::VelocityWorkFractionBits - 16U)};
        const std::int64_t ImpulseX{cnl::to_rep<Math::ImpulseScalar>{}(Math::QuantizeImpulse(InInput.Impulse.X))};
        const std::int64_t ImpulseY{cnl::to_rep<Math::ImpulseScalar>{}(Math::QuantizeImpulse(InInput.Impulse.Y))};
        const std::int64_t ImpulseZ{cnl::to_rep<Math::ImpulseScalar>{}(Math::QuantizeImpulse(InInput.Impulse.Z))};
        working.VelocityX += MulDivRound(ImpulseX, ImpulseScale, static_cast<std::int64_t>(MassGram));
        working.VelocityY += MulDivRound(ImpulseY, ImpulseScale, static_cast<std::int64_t>(MassGram));
        working.VelocityZ += MulDivRound(ImpulseZ, ImpulseScale, static_cast<std::int64_t>(MassGram));

        // 位置积分的梯形起点：**冲量之后**的速度（冲量在步首瞬时生效）。
        const std::int64_t VelocityAfterImpulseX{working.VelocityX};
        const std::int64_t VelocityAfterImpulseY{working.VelocityY};
        const std::int64_t VelocityAfterImpulseZ{working.VelocityZ};

        // 2) 介质项：重力（沿 -Z，含浮力 B = ρ·V·g 的抵消，规范 §6.1）与隐式线性阻尼。
        //    V = 0（默认）或质量 ≤ 0 时退化为纯重力，与旧行为**逐位相同**。
        double mediumGravity{InInput.Medium.Gravity};
        if ((MassGram > 0) && (InInput.Medium.DisplacedVolumeCubicMeters > 0.0))
        {
            const double MassKilograms{static_cast<double>(MassGram) / 1000.0};
            mediumGravity *=
                1.0 - ((InInput.Medium.Density * InInput.Medium.DisplacedVolumeCubicMeters) / MassKilograms);
        }
        if (mediumGravity != 0.0)
        {
            const std::int64_t gravity{Math::FromScaledDouble(mediumGravity, Math::VelocityWorkFractionBits)};
            const std::int64_t SustainedDeltaZ{MulDivRound(gravity, numerator, denominator)};
            working.VelocityZ -= SustainedDeltaZ;
        }

        // 2b) 持续冲量：与浮点路径同阶，速度拿全量，位置由下面的梯形平均拿半量。
        const std::int64_t SustainedX{
            cnl::to_rep<Math::ImpulseScalar>{}(Math::QuantizeImpulse(InInput.SustainedImpulse.X))};
        const std::int64_t SustainedY{
            cnl::to_rep<Math::ImpulseScalar>{}(Math::QuantizeImpulse(InInput.SustainedImpulse.Y))};
        const std::int64_t SustainedZ{
            cnl::to_rep<Math::ImpulseScalar>{}(Math::QuantizeImpulse(InInput.SustainedImpulse.Z))};
        working.VelocityX += MulDivRound(SustainedX, ImpulseScale, static_cast<std::int64_t>(MassGram));
        working.VelocityY += MulDivRound(SustainedY, ImpulseScale, static_cast<std::int64_t>(MassGram));
        working.VelocityZ += MulDivRound(SustainedZ, ImpulseScale, static_cast<std::int64_t>(MassGram));

        if ((InInput.Medium.LinearDamping > 0.0) && std::isfinite(InInput.Medium.LinearDamping))
        {
            const double DeltaSeconds{static_cast<double>(numerator) / static_cast<double>(denominator)};
            const double factor{1.0 / (1.0 + (InInput.Medium.LinearDamping * DeltaSeconds))};
            const double ScaledFactor{std::round(factor * static_cast<double>(1ULL << DampingFactorBits))};
            const std::int64_t DampingFactor{static_cast<std::int64_t>(ScaledFactor)};
            working.VelocityX = MulShiftRound(working.VelocityX, DampingFactor, DampingFactorBits);
            working.VelocityY = MulShiftRound(working.VelocityY, DampingFactor, DampingFactorBits);
            working.VelocityZ = MulShiftRound(working.VelocityZ, DampingFactor, DampingFactorBits);
        }

        // 3) 位置积分：p += ½·(v_冲量后 + v_末)·dt。恒定加速度下解析精确，因此结果与
        //    物理更新率无关；分母乘 2 对应 (v_impulse + v_final) / 2。
        const std::int64_t DoubledDenominator{denominator * 2};
        working.PositionX += MulDivRound(working.VelocityX + VelocityAfterImpulseX, numerator, DoubledDenominator);
        working.PositionY += MulDivRound(working.VelocityY + VelocityAfterImpulseY, numerator, DoubledDenominator);
        working.PositionZ += MulDivRound(working.VelocityZ + VelocityAfterImpulseZ, numerator, DoubledDenominator);

        // 有效速度（工位单位）：(p1 − p0) / dt = ½·(v_冲量后 + v_末)，供接触扫掠与投影使用。
        result.EffectiveVelocity.X = ShiftRightRound(working.VelocityX + VelocityAfterImpulseX, 1U);
        result.EffectiveVelocity.Y = ShiftRightRound(working.VelocityY + VelocityAfterImpulseY, 1U);
        result.EffectiveVelocity.Z = ShiftRightRound(working.VelocityZ + VelocityAfterImpulseZ, 1U);

        // 4) 量化回写。
        result.State.PositionX =
            cnl::from_rep<Math::PositionScalar, std::int64_t>{}(ShiftRightRound(working.PositionX, PositionGuardBits));
        result.State.PositionY =
            cnl::from_rep<Math::PositionScalar, std::int64_t>{}(ShiftRightRound(working.PositionY, PositionGuardBits));
        result.State.PositionZ =
            cnl::from_rep<Math::PositionScalar, std::int64_t>{}(ShiftRightRound(working.PositionZ, PositionGuardBits));

        const std::int64_t magnitude{GetVelocityMagnitude(working.VelocityX, working.VelocityY, working.VelocityZ)};
        std::int64_t SpeedRaw{ShiftRightRound(magnitude, Math::VelocityWorkFractionBits - 16U)};

        // 5) 周期重锁：只作用于速率（位置不动），且必须向下取整。
        if ((InInput.StepIndex % static_cast<std::uint64_t>(Math::RelockPeriodTicks)) == 0U)
        {
            SpeedRaw = ShiftRightFloor(magnitude, Math::VelocityWorkFractionBits - 16U);
        }
        if (SpeedRaw < 0)
        {
            SpeedRaw = 0;
        }
        if (SpeedRaw > static_cast<std::int64_t>(std::numeric_limits<std::int32_t>::max()))  // CBL-ALLOW: 饱和，非恒真
        {
            SpeedRaw = std::numeric_limits<std::int32_t>::max();
        }
        result.State.Speed = cnl::from_rep<Math::SpeedScalar, std::int32_t>{}(static_cast<std::int32_t>(SpeedRaw));

        if (magnitude > 0)
        {
            result.State.DirectionX = cnl::from_rep<Math::DirectionAxisScalar, std::int16_t>{}(
                QuantizeDirectionComponent(working.VelocityX, magnitude));
            result.State.DirectionY = cnl::from_rep<Math::DirectionAxisScalar, std::int16_t>{}(
                QuantizeDirectionComponent(working.VelocityY, magnitude));
            result.State.DirectionZ = cnl::from_rep<Math::DirectionAxisScalar, std::int16_t>{}(
                QuantizeDirectionComponent(working.VelocityZ, magnitude));
        }
        result.State = Physics::NormalizeDirection(result.State);

        // 6) 残差回灌：工位值与反量化后的规范化状态之差。
        const std::int64_t WrittenPositionX{cnl::to_rep<Math::PositionScalar>{}(result.State.PositionX)};
        const std::int64_t WrittenPositionY{cnl::to_rep<Math::PositionScalar>{}(result.State.PositionY)};
        const std::int64_t WrittenPositionZ{cnl::to_rep<Math::PositionScalar>{}(result.State.PositionZ)};
        working.PositionResidualX = working.PositionX - (WrittenPositionX * GuardScale);
        working.PositionResidualY = working.PositionY - (WrittenPositionY * GuardScale);
        working.PositionResidualZ = working.PositionZ - (WrittenPositionZ * GuardScale);

        const std::int64_t WrittenSpeed{cnl::to_rep<Math::SpeedScalar>{}(result.State.Speed)};
        working.VelocityResidualX =
            working.VelocityX -
            ReconstructVelocity(WrittenSpeed, cnl::to_rep<Math::DirectionAxisScalar>{}(result.State.DirectionX));
        working.VelocityResidualY =
            working.VelocityY -
            ReconstructVelocity(WrittenSpeed, cnl::to_rep<Math::DirectionAxisScalar>{}(result.State.DirectionY));
        working.VelocityResidualZ =
            working.VelocityZ -
            ReconstructVelocity(WrittenSpeed, cnl::to_rep<Math::DirectionAxisScalar>{}(result.State.DirectionZ));
        return result;
    }
}  // namespace Cbl::Kernel::Physics
