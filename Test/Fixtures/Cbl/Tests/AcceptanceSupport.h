// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AcceptanceSupport.h
 * @brief M0 退出门槛验收套件（M0-B / B7）的公共装配：参考角色与快照装配、授权构造、
 *        能量账本读法与攻击向量。
 *
 * 只服务测试。随机数一律用 @ref TDeterministicRng（固定种子 ⇒ 逐位相同），不用 @c std::random：
 * 搜索器攻击（规范 §7.5 / S6）要求「同种子、同预算 ⇒ 同结果」。
 *
 * 依赖方向：本文件只依赖 @ref ContactSolveSupport.h 与 @ref RawQuantities.h 这一层的装配，
 * **不依赖宿主一致性套件**（@ref HostHarness.h）——验收套件自己构造场景，不借用宿主那套
 * 「参考世界 + 角色」的脚手架，否则验收会悄悄依赖它本不该依赖的层次。
 *
 * 三个约定在文件里显式钉死，避免结果无法解释：
 *   1. **物理步长恒为 1/60 s**（@ref AcceptanceDeltaSeconds），提交率只决定采样边界；
 *   2. **攻击搜索的零授权口径**：@c PowerBudgetWatts == 0、@c BaseImpulse 只作为「请求」交给
 *      §7.1 投影、支撑面静止（@c SurfaceVelocity == 0）、地面法线竖直朝上——因此没有任何
 *      外部做功来源（重力与支撑反力在水平地面上平衡）；
 *   3. **能量账本**：任意步满足 @c KE_after ≤ KE_before + W(授权输入) + 容差；@ref GetEnergyDelta
 *      给出冲量对动能增量的解析值，可直接与积分器结果对账。
 */

#pragma once

#include <Cbl/Tests/ContactSolveSupport.h>
#include <Cbl/Tests/DeterministicRng.h>
#include <Cbl/Tests/RawQuantities.h>
#include <Cbl/Tests/TestSimulation.h>

#include <Host/Geometry/ReferenceCharacter.h>
#include <Host/Geometry/ReferenceGeometry.h>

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
        /** 恒定物理步长，单位 s（规范 §16.6 默认 60 Hz）。 */
        inline constexpr double AcceptanceDeltaSeconds{1.0 / 60.0};

        /** 60 秒对应的物理步数（60 Hz）。 */
        inline constexpr std::uint32_t AcceptanceSixtySecondSteps{3600U};

        /** S6 判据：@c max_gain < 1e-3 m/s over 60 s（规范 §7.5 / §18 S6）。 */
        inline constexpr double SearcherGainTolerance{1.0e-3};

        /** 参考角色的静置探针中心高度 0.3 m（与 @ref ProbeRadiusRaw 同口径的正常站立高度）。 */
        inline constexpr double AcceptanceRestHeight{0.3};

        /** 一条攻击向量：族 + 四个整数坐标 + 两个有符号参数；搜索在它上面做 (1+1) 爬山。 */
        struct TAttackVector
        {
            /** 攻击族编号，取值见各搜索用例。 */
            std::uint32_t Family{0U};

            /** 族内主坐标 A。 */
            std::uint32_t A{0U};

            /** 族内主坐标 B。 */
            std::uint32_t B{0U};

            /** 族内主坐标 C。 */
            std::uint32_t C{0U};

            /** 族内有符号参数 D。 */
            std::int32_t D{0};

            /** 族内有符号参数 E。 */
            std::int32_t E{0};
        };

        /** 一次搜索的可复现报告。 */
        struct TSearchReport
        {
            /** 搜索得到的最大速度增益，单位 m/s。 */
            double MaxGain{0.0};

            /** 实际评估次数（搜索预算）。 */
            std::uint32_t Evaluations{0U};

            /** 最优（最坏）攻击向量。 */
            TAttackVector Best{};
        };

        /** @return 工位层三维速率，单位 m/s。 */
        [[nodiscard]] inline double WorkingSpeedOf(const Physics::WorkingState& InWorking) noexcept
        {
            return std::sqrt((InWorking.VelocityX * InWorking.VelocityX) + (InWorking.VelocityY * InWorking.VelocityY) +
                             (InWorking.VelocityZ * InWorking.VelocityZ));
        }

        /** @return 规范化状态重建的三维速率，单位 m/s。 */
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

        /** @return 真空介质（无重力、无阻尼）：纯账本语义。 */
        [[nodiscard]] inline Physics::MediumResponse MakeAcceptanceVacuum() noexcept
        {
            Physics::MediumResponse medium{};
            medium.Gravity = 0.0;
            medium.LinearDamping = 0.0;
            return medium;
        }

        /** @return 标准重力介质（9.81 m/s²，无阻尼）。 */
        [[nodiscard]] inline Physics::MediumResponse MakeAcceptanceGravity() noexcept
        {
            return MakeGravityMedium(9.81);
        }

        /**
         * @brief 一块水平地面（顶面 z = 0），材质 0 使用给定 Q0.15 摩擦。
         *
         * @param InFrictionRaw 材质 0 的摩擦系数，Q0.15。
         * @return 参考世界。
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

        /** @return 一个位于世界原点、静置高度、带初速度与质量的参考角色。 */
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
         * @brief 一条攻击授权；@p InMode 覆盖规范 §10.3 的伪造 / 复用面。
         *
         * 模式：0 门控关闭；1 @c Always 门；2 @c Always + @c Own（预算非零但求解预算为 0）；
         * 3 @c VMaxOnly；4 @c SharedAir 零预算；5 越界 priority；6 全接触 / 全相位掩码；
         * 7 @c Always + @c Set 合成。
         *
         * @param InMode 模式编号。
         * @param InActId act 编号。
         * @return 授权。
         */
        [[nodiscard]] inline Locomotion::AuthorityGrant MakeAttackGrant(std::uint32_t InMode,
                                                                        std::uint32_t InActId) noexcept
        {
            Locomotion::AuthorityGrant grant{};
            grant.ActId = InActId;
            grant.Priority = Locomotion::PriorityNormal;
            grant.Accumulate = Locomotion::EAccumulateMode::Override;
            grant.BudgetScope = Locomotion::EOwnerBudget::SharedAir;
            grant.GateKind = Locomotion::EGateKind::Respect;
            grant.GateMask = static_cast<std::uint16_t>(1U << static_cast<std::uint32_t>(Contacts::EContactKind::Wall));
            grant.PhaseMask = 0U;
            switch (InMode)
            {
                case 0U:
                    break;
                case 1U:
                    grant.GateKind = Locomotion::EGateKind::Always;
                    break;
                case 2U:
                    grant.GateKind = Locomotion::EGateKind::Always;
                    grant.BudgetScope = Locomotion::EOwnerBudget::Own;
                    grant.BudgetPRaw = 1 << 20;
                    break;
                case 3U:
                    grant.BudgetScope = Locomotion::EOwnerBudget::VMaxOnly;
                    grant.VMaxRaw = 2000000;
                    break;
                case 4U:
                    grant.GateKind = Locomotion::EGateKind::Always;
                    grant.BudgetScope = Locomotion::EOwnerBudget::SharedAir;
                    grant.BudgetPRaw = 0;
                    break;
                case 5U:
                    grant.Priority = 2147483647;
                    grant.GateKind = Locomotion::EGateKind::Always;
                    break;
                case 6U:
                    grant.GateMask = 0xFFFFU;
                    grant.PhaseMask = 0xFFU;
                    grant.GateKind = Locomotion::EGateKind::Always;
                    break;
                default:
                    grant.GateKind = Locomotion::EGateKind::Always;
                    grant.Accumulate = Locomotion::EAccumulateMode::Set;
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
         * @brief 由授权与接触向量推进一个物理步；装配沿用 @ref StepFromSnapshot。
         *
         * @param InOutState 规范化状态。
         * @param InOutWorking 工位层。
         * @param InCurrent 本步快照。
         * @param InPrevious 上一步快照。
         * @param InGrants 授权数组。
         * @param InGrantCount 授权数。
         * @param InImpulse 请求的主动冲量（交给 §7.1 投影）。
         * @param InMedium 介质。
         * @param InPowerBudgetWatts 求解层功率预算。
         * @param InStepIndex 物理步序号。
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
