// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Integrator.cpp
 * @brief 恒定物理步求解的实现。
 */

#include <Cbl/Core/Physics/Integrator.h>

#include <cmath>

#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Core/Physics/StateOps.h>

namespace
{
    [[nodiscard]] Cbl::Kernel::Physics::VelocityVector ScaleVelocity(
        const Cbl::Kernel::Physics::VelocityVector& InVelocity, double InFactor) noexcept
    {
        Cbl::Kernel::Physics::VelocityVector scaled{};
        scaled.X = InVelocity.X * InFactor;
        scaled.Y = InVelocity.Y * InFactor;
        scaled.Z = InVelocity.Z * InFactor;
        return scaled;
    }

    [[nodiscard]] bool IsFiniteVector(const Cbl::Kernel::Physics::ImpulseVector& InValue) noexcept
    {
        return std::isfinite(InValue.X) && std::isfinite(InValue.Y) && std::isfinite(InValue.Z);
    }

    [[nodiscard]] bool IsFiniteMedium(const Cbl::Kernel::Physics::MediumResponse& InMedium) noexcept
    {
        return std::isfinite(InMedium.Gravity) && std::isfinite(InMedium.LinearDamping) &&
               std::isfinite(InMedium.Density) && std::isfinite(InMedium.DisplacedVolumeCubicMeters);
    }

    /**
     * @brief 步长与输入是否足以定义一个可推进的物理步。
     *
     * @note 零/非有限步长一律失败关闭：本步不推进，状态与工位层逐位原样返回。冲量是步首瞬时量，
     *       在零时长步里没有定义；继续施加会让速度在没有位移的情况下改变。
     */
    [[nodiscard]] bool IsStepWellDefined(const Cbl::Kernel::Physics::StepInput& InInput, double InDeltaSeconds) noexcept
    {
        return std::isfinite(InDeltaSeconds) && (InDeltaSeconds > 0.0) && IsFiniteVector(InInput.Impulse) &&
               IsFiniteVector(InInput.SustainedImpulse) && IsFiniteMedium(InInput.Medium);
    }

    /**
     * @brief 冲量并入速度之后的公共积分主体。
     *
     * @ref Cbl::Kernel::Physics::Step 与 @ref Cbl::Kernel::Physics::StepAuthorized 共用本函数，
     * 两者除冲量来源（是否投影）外逐位相同。
     */
    [[nodiscard]] Cbl::Kernel::Physics::StepResult IntegrateAfterImpulse(
        const Cbl::Kernel::Physics::StepInput& InInput,
        const Cbl::Kernel::Physics::WorkingState& InWorking,
        double InDeltaSeconds,
        double InMassKilograms,
        const Cbl::Kernel::Physics::VelocityVector& InVelocityAfterImpulse) noexcept
    {
        using Cbl::Kernel::Math::DequantizePosition;
        using Cbl::Kernel::Math::DequantizeYawRate;
        using Cbl::Kernel::Math::QuantizeDirectionAxis;
        using Cbl::Kernel::Math::QuantizePosition;
        using Cbl::Kernel::Math::QuantizeSpeed;
        using Cbl::Kernel::Physics::GetSpeed;
        using Cbl::Kernel::Physics::GetVelocity;
        using Cbl::Kernel::Physics::NormalizeDirection;
        using Cbl::Kernel::Physics::RelockDown;
        using Cbl::Kernel::Physics::RelockInput;
        using Cbl::Kernel::Physics::VelocityVector;

        Cbl::Kernel::Physics::StepResult result{};
        result.State = InInput.State;
        result.Working = InWorking;

        VelocityVector velocity{InVelocityAfterImpulse};
        const VelocityVector VelocityAfterImpulse{velocity};

        // 介质项：重力是持续加速度，按 dt 积分；浮力 B = ρ·V·g 沿 +Z 抵消重力（规范 §6.1）。
        // 有效竖直加速度 = −g·(1 − ρ·V/m)。V = 0（默认）或 m ≤ 0 时退化为纯重力，与旧行为**逐位相同**。
        double mediumGravity{InInput.Medium.Gravity};
        if ((InMassKilograms > 0.0) && (InInput.Medium.DisplacedVolumeCubicMeters > 0.0))
        {
            mediumGravity *=
                1.0 - ((InInput.Medium.Density * InInput.Medium.DisplacedVolumeCubicMeters) / InMassKilograms);
        }
        const double SustainedAccelerationZ{-mediumGravity};
        velocity.Z += SustainedAccelerationZ * InDeltaSeconds;

        // 持续冲量：接触约束反力这类**力**通道与重力同阶，一起摊在整步里。
        // 速度拿全量 (J/m)，位置拿半量 ½·(J/m)·dt —— 下面那行梯形平均自动做到，无需额外公式。
        if ((InInput.SustainedImpulse.X != 0.0) || (InInput.SustainedImpulse.Y != 0.0) ||
            (InInput.SustainedImpulse.Z != 0.0))
        {
            const double inverseMass{1.0 / InMassKilograms};
            velocity.X += InInput.SustainedImpulse.X * inverseMass;
            velocity.Y += InInput.SustainedImpulse.Y * inverseMass;
            velocity.Z += InInput.SustainedImpulse.Z * inverseMass;
        }

        // 隐式线性阻尼 v ← v / (1 + k·dt)：大 dt 下不发散。
        const double damping{InInput.Medium.LinearDamping * InDeltaSeconds};
        if ((damping > 0.0) && std::isfinite(damping))
        {
            velocity = ScaleVelocity(velocity, 1.0 / (1.0 + damping));
        }

        result.Working.VelocityX = velocity.X;
        result.Working.VelocityY = velocity.Y;
        result.Working.VelocityZ = velocity.Z;

        // 位置积分：p += ½·(v_冲量后 + v_末)·dt。
        //
        // 梯形起点必须是冲量之后的速度：冲量在步首瞬时生效，贡献的是 v_impulse·dt 而不是 ½·Δv·dt；
        // 用步前速度会让冲量项带上一阶误差，并重新依赖物理更新率。该式对瞬时冲量与持续加速度解析精确
        // （恒定加速度下与 Verlet 形式 p = v·dt + ½a·dt² 恒等），对线性阻尼二阶且无条件稳定。
        const VelocityVector EffectiveVelocity{0.5 * (VelocityAfterImpulse.X + velocity.X),
                                               0.5 * (VelocityAfterImpulse.Y + velocity.Y),
                                               0.5 * (VelocityAfterImpulse.Z + velocity.Z)};
        result.Working.PositionX += EffectiveVelocity.X * InDeltaSeconds;
        result.Working.PositionY += EffectiveVelocity.Y * InDeltaSeconds;
        result.Working.PositionZ += EffectiveVelocity.Z * InDeltaSeconds;
        result.EffectiveVelocity = EffectiveVelocity;

        result.State.PositionX = QuantizePosition(result.Working.PositionX);
        result.State.PositionY = QuantizePosition(result.Working.PositionY);
        result.State.PositionZ = QuantizePosition(result.Working.PositionZ);

        const double speed{GetSpeed(result.Working)};
        result.State.Speed = QuantizeSpeed(speed);
        if (speed > 0.0)
        {
            result.State.DirectionX = QuantizeDirectionAxis(velocity.X / speed);
            result.State.DirectionY = QuantizeDirectionAxis(velocity.Y / speed);
            result.State.DirectionZ = QuantizeDirectionAxis(velocity.Z / speed);
        }
        result.State = NormalizeDirection(result.State);

        // 周期重锁：只作用于速率与角速度，位置不受影响。
        RelockInput RelockArgs{};
        RelockArgs.WorkingSpeed = speed;
        RelockArgs.WorkingYawRate = DequantizeYawRate(InInput.State.YawRate);
        RelockArgs.TickIndex = InInput.StepIndex;
        result.State = RelockDown(result.State, RelockArgs);

        // 误差反馈残差：工位值与反量化后的规范化状态之差，恒小于一个量子。
        result.Working.PositionResidualX = result.Working.PositionX - DequantizePosition(result.State.PositionX);
        result.Working.PositionResidualY = result.Working.PositionY - DequantizePosition(result.State.PositionY);
        result.Working.PositionResidualZ = result.Working.PositionZ - DequantizePosition(result.State.PositionZ);

        const VelocityVector QuantizedVelocity{GetVelocity(result.State)};
        result.Working.VelocityResidualX = result.Working.VelocityX - QuantizedVelocity.X;
        result.Working.VelocityResidualY = result.Working.VelocityY - QuantizedVelocity.Y;
        result.Working.VelocityResidualZ = result.Working.VelocityZ - QuantizedVelocity.Z;
        return result;
    }
}  // namespace

namespace Cbl::Kernel::Physics
{
    void LoadFromCanonical(const Physics::CanonicalState& InState, Physics::WorkingState& InOutWorking) noexcept
    {
        InOutWorking.PositionX = Math::DequantizePosition(InState.PositionX) + InOutWorking.PositionResidualX;
        InOutWorking.PositionY = Math::DequantizePosition(InState.PositionY) + InOutWorking.PositionResidualY;
        InOutWorking.PositionZ = Math::DequantizePosition(InState.PositionZ) + InOutWorking.PositionResidualZ;

        const Physics::VelocityVector velocity{Physics::GetVelocity(InState)};
        InOutWorking.VelocityX = velocity.X + InOutWorking.VelocityResidualX;
        InOutWorking.VelocityY = velocity.Y + InOutWorking.VelocityResidualY;
        InOutWorking.VelocityZ = velocity.Z + InOutWorking.VelocityResidualZ;
    }

    StepResult Step(const StepInput& InInput) noexcept
    {
        StepResult result{};
        result.State = InInput.State;
        result.Working = InInput.Working;

        const double mass{Math::DequantizeMass(InInput.State.MassGram)};
        if (!(mass > 0.0) || !std::isfinite(mass))
        {
            // 质量是标定项；非正值属于配置错误，此处保持状态不变而不是产生非有限值。
            return result;
        }

        const double DeltaSeconds{Time::GetDeltaSeconds(InInput.Delta)};
        if (!IsStepWellDefined(InInput, DeltaSeconds))
        {
            // 零/非法步长与非有限输入失败关闭：状态与工位层原样返回，绝不“只改速度不改位置”。
            return result;
        }

        Physics::WorkingState working{result.Working};
        LoadFromCanonical(InInput.State, working);

        Physics::VelocityVector velocity{};
        velocity.X = working.VelocityX;
        velocity.Y = working.VelocityY;
        velocity.Z = working.VelocityZ;

        EnergyBudgetInput BudgetInput{};
        BudgetInput.Velocity = velocity;
        BudgetInput.MassKilograms = mass;
        BudgetInput.Impulse = InInput.Impulse;
        BudgetInput.PowerBudgetWatts = InInput.PowerBudgetWatts;
        BudgetInput.DeltaSeconds = DeltaSeconds;
        const ImpulseVector projected{ProjectEnergy(BudgetInput)};

        // 冲量直接改变速度，Δv = J/m，不再乘 dt：Impulse 是 kg·m/s，乘 dt 等于把冲量当成力，
        // 会与定点路径的语义不一致。
        velocity.X += projected.X / mass;
        velocity.Y += projected.Y / mass;
        velocity.Z += projected.Z / mass;

        return IntegrateAfterImpulse(InInput, working, DeltaSeconds, mass, velocity);
    }

    StepResult StepAuthorized(const StepInput& InInput) noexcept
    {
        StepResult result{};
        result.State = InInput.State;
        result.Working = InInput.Working;

        const double mass{Math::DequantizeMass(InInput.State.MassGram)};
        if (!(mass > 0.0) || !std::isfinite(mass))
        {
            return result;
        }

        const double DeltaSeconds{Time::GetDeltaSeconds(InInput.Delta)};
        if (!IsStepWellDefined(InInput, DeltaSeconds))
        {
            return result;
        }

        Physics::WorkingState working{result.Working};
        LoadFromCanonical(InInput.State, working);

        Physics::VelocityVector velocity{};
        velocity.X = working.VelocityX;
        velocity.Y = working.VelocityY;
        velocity.Z = working.VelocityZ;

        // 冲量已由调用方按通道投影：主动通道过预算，被动约束反力不受预算约束。
        // 这里只并入**瞬时**通道；InInput.SustainedImpulse（接触约束反力）留到公共积分主体里
        // 与重力同阶分摊，位置才会拿到半量而不是全量。
        velocity.X += InInput.Impulse.X / mass;
        velocity.Y += InInput.Impulse.Y / mass;
        velocity.Z += InInput.Impulse.Z / mass;

        return IntegrateAfterImpulse(InInput, working, DeltaSeconds, mass, velocity);
    }
}  // namespace Cbl::Kernel::Physics
