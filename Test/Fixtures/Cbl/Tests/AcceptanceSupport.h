// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AcceptanceSupport.h
 * @brief 验收套件的公共装配：参考角色与快照、授权构造、能量账本读法与攻击向量。
 *
 * 口径：物理步长恒为 @ref AcceptanceDeltaSeconds，提交率只决定采样边界；攻击搜索走零授权
 * （@c PowerBudgetWatts == 0，@c BaseImpulse 只作为请求交给投影），支撑面静止、地面法线朝上，
 * 因此水平地面上没有外部做功来源。
 */

#pragma once

#include <Cbl/Tests/ContactSolveSupport.h>
#include <Cbl/Tests/DeterministicRng.h>
#include <Cbl/Tests/RawQuantities.h>
#include <Cbl/Tests/TestSimulation.h>

#include <Demo/Reference/Host/Geometry/ReferenceCharacter.h>
#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Contacts/Types.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Contacts/Peer.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Math/Quanta.h>
#include <Cbl/Core/Physics/EnergyBudget.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Tests
{
    namespace Acceptance
    {
        inline constexpr double AcceptanceDeltaSeconds{1.0 / 60.0};

        inline constexpr std::uint32_t AcceptanceSixtySecondSteps{3600U};

        /** 授权攻击下 60 s 内允许的最大速率增益，单位 m/s。 */
        inline constexpr double SearcherGainTolerance{1.0e-3};

        /** 参考角色静置时的探针中心高度，单位 m；与 @ref ProbeRadiusRaw 同口径。 */
        inline constexpr double AcceptanceRestHeight{0.3};

        /** 攻击向量；搜索在它上面做 (1+1) 爬山。 */
        struct TAttackVector
        {
            std::uint32_t Family{0U};

            std::uint32_t A{0U};

            std::uint32_t B{0U};

            std::uint32_t C{0U};

            std::int32_t D{0};

            std::int32_t E{0};
        };

        /** 一次搜索的可复现报告。 */
        struct TSearchReport
        {
            /** 最大速率增益，单位 m/s。 */
            double MaxGain{0.0};

            std::uint32_t Evaluations{0U};

            /** 最优（最坏）攻击向量。 */
            TAttackVector Best{};
        };

        /** @return 工位层速率，单位 m/s。 */
        [[nodiscard]] inline double WorkingSpeedOf(const Physics::WorkingState& InWorking) noexcept
        {
            return std::sqrt((InWorking.VelocityX * InWorking.VelocityX) + (InWorking.VelocityY * InWorking.VelocityY) +
                             (InWorking.VelocityZ * InWorking.VelocityZ));
        }

        /** @return 由规范化状态重建的速率，单位 m/s。 */
        [[nodiscard]] inline double StateSpeedOf(const Physics::CanonicalState& InState) noexcept
        {
            const Physics::VelocityVector velocity{Physics::GetVelocity(InState)};
            return std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y) + (velocity.Z * velocity.Z));
        }

        /** @return 动能，单位 J。 */
        [[nodiscard]] inline double KineticEnergyOf(double InMassKilograms, double InSpeed) noexcept
        {
            return 0.5 * InMassKilograms * InSpeed * InSpeed;
        }

        /** @return 真空介质：能量账本用例的纯账本语义。 */
        [[nodiscard]] inline Physics::MediumResponse MakeAcceptanceVacuum() noexcept
        {
            Physics::MediumResponse medium{};
            medium.Gravity = 0.0;
            medium.LinearDamping = 0.0;
            return medium;
        }

        [[nodiscard]] inline Physics::MediumResponse MakeAcceptanceGravity() noexcept
        {
            return MakeGravityMedium(9.81);
        }

        /**
         * @brief 一块水平地面（顶面 z = 0），材质 0 用给定摩擦。
         *
         * @param InFrictionRaw 材质 0 的摩擦系数，Q0.15。
         */
        [[nodiscard]] inline HostGeometry::ReferenceWorld MakeFrictionGround(std::uint16_t InFrictionRaw) noexcept
        {
            HostGeometry::ReferenceWorld world{};
            (void)HostGeometry::AddBox(world,
                                       Raw3(-RawMeters(40), -RawMeters(40), -RawMeters(1)),
                                       Raw3(RawMeters(40), RawMeters(40), 0),
                                       1U,
                                       0U,
                                       FlagSupportCapable);
            (void)HostGeometry::SetMaterialFriction(world, 0U, InFrictionRaw);
            return world;
        }

        /** @return 位于世界原点、静置高度的参考角色，初速度与质量由参数给出。 */
        [[nodiscard]] inline HostGeometry::ReferenceCharacter MakeCharacterWithVelocity(double InVelocityX,
                                                                                        double InVelocityY,
                                                                                        double InVelocityZ,
                                                                                        double InMassKilograms) noexcept
        {
            HostGeometry::ReferenceCharacter character{};
            Physics::CanonicalStateSpec spec{};
            spec.PositionX = 0.0;
            spec.PositionY = 0.0;
            spec.PositionZ = AcceptanceRestHeight;
            spec.Velocity = Physics::VelocityVector{InVelocityX, InVelocityY, InVelocityZ};
            spec.MassKilograms = InMassKilograms;
            character.State = Physics::MakeCanonicalState(spec);
            return character;
        }

        /**
         * @brief 一条攻击授权；@p InMode 选择伪造 / 复用面。
         *
         * 模式：0 门控关闭；1 @c Always 门；2 @c Always + @c Own（预算非零但求解预算为 0）；
         * 3 @c VMaxOnly；4 @c SharedAir 零预算；5 越界 priority；6 全接触 / 全相位掩码；
         * 7 @c Always + @c Set 合成。
         */
        [[nodiscard]] inline Locomotion::AuthorityGrant MakeAttackGrant(std::uint32_t InMode,
                                                                        std::uint32_t InActId) noexcept
        {
            Locomotion::AuthorityGrant grant{};
            grant.ActId = InActId;
            grant.Priority = Locomotion::PriorityNormal;
            grant.Accumulate = Locomotion::AccumulateMode::Override;
            grant.BudgetScope = Locomotion::OwnerBudget::SharedAir;
            grant.Gate = Locomotion::GateKind::Respect;
            grant.GateMask = static_cast<std::uint16_t>(1U << static_cast<std::uint32_t>(Contacts::ContactKind::Wall));
            grant.PhaseMask = 0U;
            switch (InMode)
            {
                case 0U:
                    break;
                case 1U:
                    grant.Gate = Locomotion::GateKind::Always;
                    break;
                case 2U:
                    grant.Gate = Locomotion::GateKind::Always;
                    grant.BudgetScope = Locomotion::OwnerBudget::Own;
                    grant.BudgetPRaw = 1 << 20;
                    break;
                case 3U:
                    grant.BudgetScope = Locomotion::OwnerBudget::VMaxOnly;
                    grant.VMaxRaw = 2000000;
                    break;
                case 4U:
                    grant.Gate = Locomotion::GateKind::Always;
                    grant.BudgetScope = Locomotion::OwnerBudget::SharedAir;
                    grant.BudgetPRaw = 0;
                    break;
                case 5U:
                    grant.Priority = 2147483647;
                    grant.Gate = Locomotion::GateKind::Always;
                    break;
                case 6U:
                    grant.GateMask = 0xFFFFU;
                    grant.PhaseMask = 0xFFU;
                    grant.Gate = Locomotion::GateKind::Always;
                    break;
                default:
                    grant.Gate = Locomotion::GateKind::Always;
                    grant.Accumulate = Locomotion::AccumulateMode::Set;
                    break;
            }
            return grant;
        }

        /** 把一条竖直朝上的接触写进快照的 actor 段（顶面 z = 0、点位于原点）。 */
        inline void WriteVerticalContact(Contacts::CollisionSnapshot& InOutSnapshot,
                                         std::uint32_t InActor,
                                         std::uint32_t InProbeIndex,
                                         std::uint32_t InPrimitiveId,
                                         std::int32_t InPenetration,
                                         std::uint32_t InTau) noexcept
        {
            Contacts::ContactHot hot{};
            hot.Key.ProbeIndex = InProbeIndex;
            hot.Key.PrimitiveId = InPrimitiveId;
            hot.NormalX = 0;
            hot.NormalY = 0;
            hot.NormalZ = static_cast<std::int16_t>(32767);
            hot.Penetration = InPenetration;
            hot.Tau = InTau;
            Contacts::ContactCold cold{};
            cold.PointX = 0;
            cold.PointY = 0;
            cold.PointZ = 0;
            cold.Material = 0U;
            cold.Flags = FlagSupportCapable;
            (void)Contacts::PushActorContact(InOutSnapshot, InActor, hot, cold);
        }

        /** @return 30 mm 穿透（1/2^24 m）；与参考角色静置时的接触偏移一致。 */
        [[nodiscard]] inline std::int32_t AcceptancePenetrationRaw() noexcept
        {
            return static_cast<std::int32_t>(Contacts::QuantizePenetration(0.03));
        }

        /**
         * @brief 由授权与接触向量推进一个物理步；@p InImpulse 是请求，交给投影后才生效。
         */
        inline void StepAttack(Physics::CanonicalState& InOutState,
                               Physics::WorkingState& InOutWorking,
                               const Contacts::CollisionSnapshot& InCurrent,
                               const Contacts::CollisionSnapshot& InPrevious,
                               const Locomotion::AuthorityGrant* InGrants,
                               std::uint32_t InGrantCount,
                               const Physics::ImpulseVector& InImpulse,
                               const Physics::MediumResponse& InMedium,
                               double InPowerBudgetWatts,
                               std::uint64_t InStepIndex) noexcept
        {
            const Physics::StepResult result{StepFromSnapshot(InCurrent,
                                                              InPrevious,
                                                              InOutState,
                                                              InOutWorking,
                                                              ImmediatePolicy(),
                                                              NeutralContext(),
                                                              InImpulse,
                                                              InMedium,
                                                              InPowerBudgetWatts,
                                                              InStepIndex,
                                                              InGrants,
                                                              InGrantCount)};
            InOutState = result.State;
            InOutWorking = result.Working;
        }
    }  // namespace Acceptance
}  // namespace Cbl::Tests
