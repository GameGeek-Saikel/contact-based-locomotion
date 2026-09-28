// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Integrator.cpp
 * @brief 恒定物理步求解的实现：能量预算 → 逐项精确分解 → 梯形位移 → 规范化回写与残差。
 */

#include <Cbl/Core/Physics/Integrator.h>

#include <cmath>

#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Core/Physics/StateOps.h>

namespace
{
    /**
     * @brief 有理步长的实数形式。
     *
     * @param InDelta 有理步长。
     * @return 步长，单位 s。
     */
    [[nodiscard]] double GetDeltaSeconds(const Cbl::Kernel::Time::TickDelta& InDelta) noexcept
    {
        // 分母为 0 时步长无定义。若直接做除法会得到 inf，再经量化饱和成极值坐标——
        // 一次配置笔误就变成瞬移。这里与 FixedIntegrator / SolveContacts 同口径：返回 0，
        // 让本步不推进，而不是产生一个非物理量。
        if (InDelta.Denominator == 0U)
        {
            return 0.0;
        }
        return static_cast<double>(InDelta.Numerator) / static_cast<double>(InDelta.Denominator);
    }

    /**
     * @brief 各分量除以同一因子。
     *
     * @param InVelocity 待缩放的向量。
     * @param InFactor 缩放因子。
     * @return 缩放后的向量。
     */
    [[nodiscard]] Cbl::Kernel::Physics::VelocityVector ScaleVelocity(
        const Cbl::Kernel::Physics::VelocityVector& InVelocity, double InFactor) noexcept
    {
        Cbl::Kernel::Physics::VelocityVector scaled{};
        scaled.X = InVelocity.X * InFactor;
        scaled.Y = InVelocity.Y * InFactor;
        scaled.Z = InVelocity.Z * InFactor;
        return scaled;
    }

    /**
     * @brief 冲量并入速度之后的公共积分主体。
     *
     * 从「冲量后速度」开始：持续加速度 → 隐式阻尼 → 梯形位移 → 量化回写 → 重锁 → 残差。
     * @ref Cbl::Kernel::Physics::Step 与 @ref Cbl::Kernel::Physics::StepAuthorized 共用本函数，
     * 因此两者除冲量来源（是否投影）外**逐位相同**。
     *
     * @param InInput 步输入（介质、步长、步序号、状态）。
     * @param InWorking 已由规范化状态重建的工位层。
     * @param InDeltaSeconds 步长，单位 s。
     * @param InVelocityAfterImpulse 冲量已并入的速度。
     * @return 步结果。
     */
    [[nodiscard]] Cbl::Kernel::Physics::StepResult IntegrateAfterImpulse(
        const Cbl::Kernel::Physics::StepInput& InInput,
        const Cbl::Kernel::Physics::WorkingState& InWorking,
        double InDeltaSeconds,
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
        const VelocityVector velocity_after_impulse{velocity};

        // 5.1 介质项：重力是**持续加速度**，按 dt 积分（介质其余项留给 M0-B）。
        const double sustained_acceleration_z{-InInput.Medium.Gravity};
        velocity.Z += sustained_acceleration_z * InDeltaSeconds;

        // 隐式线性阻尼 v ← v / (1 + k·dt)：大 dt 下不发散。
        const double damping{InInput.Medium.LinearDamping * InDeltaSeconds};
        if ((damping > 0.0) && std::isfinite(damping))
        {
            velocity = ScaleVelocity(velocity, 1.0 / (1.0 + damping));
        }

        result.Working.VelocityX = velocity.X;
        result.Working.VelocityY = velocity.Y;
        result.Working.VelocityZ = velocity.Z;

        // 5.6 位置积分：p += ½·(v_冲量后 + v_末)·dt。
        //
        // 梯形起点必须是**冲量之后**的速度：冲量在步首瞬时生效，贡献的是 v_impulse·dt，而不是
        // ½·Δv·dt（用步前速度会让冲量项带上一阶误差，并重新依赖物理更新率）。三项的物理归属
        // （三者之和恒为 v_eff·dt）：
        //   ① 瞬时冲量   → v_impulse·dt          （冲量在步首生效，贡献整步位移）
        //   ② 持续加速度 → ½·a·dt²               （等价于 ½·(v_持续后 − v_impulse)·dt）
        //   ③ 线性阻尼   → ½·(v_末 − v_持续后)·dt （隐式因子的梯形修正）
        // 该式对①②**解析精确**（恒定加速度下与 Verlet 形式 p = v·dt + ½a·dt² 恒等），对③二阶且无条件稳定。
        const VelocityVector effective_velocity{0.5 * (velocity_after_impulse.X + velocity.X),
                                                0.5 * (velocity_after_impulse.Y + velocity.Y),
                                                0.5 * (velocity_after_impulse.Z + velocity.Z)};
        result.Working.PositionX += effective_velocity.X * InDeltaSeconds;
        result.Working.PositionY += effective_velocity.Y * InDeltaSeconds;
        result.Working.PositionZ += effective_velocity.Z * InDeltaSeconds;
        result.EffectiveVelocity = effective_velocity;

        // 5.10 量化回写。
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
        RelockInput relock_input{};
        relock_input.WorkingSpeed = speed;
        relock_input.WorkingYawRate = DequantizeYawRate(InInput.State.YawRate);
        relock_input.TickIndex = InInput.StepIndex;
        result.State = RelockDown(result.State, relock_input);

        // 误差反馈残差：工位值与反量化后的规范化状态之差，恒小于一个量子。
        result.Working.PositionResidualX = result.Working.PositionX - DequantizePosition(result.State.PositionX);
        result.Working.PositionResidualY = result.Working.PositionY - DequantizePosition(result.State.PositionY);
        result.Working.PositionResidualZ = result.Working.PositionZ - DequantizePosition(result.State.PositionZ);

        const VelocityVector quantized_velocity{GetVelocity(result.State)};
        result.Working.VelocityResidualX = result.Working.VelocityX - quantized_velocity.X;
        result.Working.VelocityResidualY = result.Working.VelocityY - quantized_velocity.Y;
        result.Working.VelocityResidualZ = result.Working.VelocityZ - quantized_velocity.Z;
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

        const double delta_seconds{GetDeltaSeconds(InInput.Delta)};
        Physics::WorkingState working{result.Working};
        LoadFromCanonical(InInput.State, working);

        Physics::VelocityVector velocity{};
        velocity.X = working.VelocityX;
        velocity.Y = working.VelocityY;
        velocity.Z = working.VelocityZ;

        // 5.5 能量预算投影：超预算的冲量按 α 缩放。
        EnergyBudgetInput budget_input{};
        budget_input.Velocity = velocity;
        budget_input.MassKilograms = mass;
        budget_input.Impulse = InInput.Impulse;
        budget_input.PowerBudgetWatts = InInput.PowerBudgetWatts;
        budget_input.DeltaSeconds = delta_seconds;
        const ImpulseVector projected{ProjectEnergy(budget_input)};

        // 5.4 内部 / 强制冲量：冲量直接改变速度，Δv = J/m，**不再乘 dt**。
        //
        // 单位纪律：Impulse 是 kg·m/s，作用结果是瞬时速度增量；乘 dt 就变成"把冲量当力"，
        // 与规范 §6.1 和定点路径都会不一致（曾因此产生 61 m 量级的分歧）。
        velocity.X += projected.X / mass;
        velocity.Y += projected.Y / mass;
        velocity.Z += projected.Z / mass;

        return IntegrateAfterImpulse(InInput, working, delta_seconds, velocity);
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

        const double delta_seconds{GetDeltaSeconds(InInput.Delta)};
        Physics::WorkingState working{result.Working};
        LoadFromCanonical(InInput.State, working);

        Physics::VelocityVector velocity{};
        velocity.X = working.VelocityX;
        velocity.Y = working.VelocityY;
        velocity.Z = working.VelocityZ;

        // 冲量已由调用方按通道投影：主动通道过 §7.1，被动约束反力不受预算约束。
        velocity.X += InInput.Impulse.X / mass;
        velocity.Y += InInput.Impulse.Y / mass;
        velocity.Z += InInput.Impulse.Z / mass;

        return IntegrateAfterImpulse(InInput, working, delta_seconds, velocity);
    }
}  // namespace Cbl::Kernel::Physics
