// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AcceptanceSupport.h
 * @brief M0 退出门槛验收套件（M0-B / B7）的公共装配：确定性随机源、参考角色与快照装配、
 *        授权构造、能量账本读法与攻击向量。
 *
 * 只服务测试。全部随机数使用自写 LCG（固定种子 ⇒ 逐位相同），不使用 @c std::random：
 * 搜索器攻击（规范 §7.5 / S6）要求「同种子、同预算 ⇒ 同结果」。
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

#include <Geometry/ReferenceCharacter.h>
#include <Geometry/ReferenceGeometry.h>

#include <cbl/authority/AuthorityGrant.h>
#include <cbl/contact/CollisionSnapshot.h>
#include <cbl/contact/ContactBudget.h>
#include <cbl/contact/ContactTypes.h>
#include <cbl/contact/ImpulseSolve.h>
#include <cbl/contact/PeerCoupling.h>
#include <cbl/contact/SupportFrame.h>
#include <cbl/contact/SupportPolicy.h>
#include <cbl/fixed/Quanta.h>
#include <cbl/impulse/EnergyBudget.h>
#include <cbl/impulse/Integrator.h>
#include <cbl/impulse/MediumResponse.h>
#include <cbl/state/StateOps.h>
#include <cbl/time/StepSchedule.h>
#include <cbl/time/TickConfig.h>

#include <host/HostHarness.h>
#include <support/ContactSolveSupport.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Kernel::Tests
{
    namespace Acceptance
    {
        /** 参考几何适配器的命名空间别名。 */
        namespace HostGeometry = Cbl::Demo::Geometry;

        /** 内核接触契约的命名空间别名。 */
        namespace Contact = Cbl::Kernel::Contact;

        /** 内核授权契约的命名空间别名。 */
        namespace Authority = Cbl::Kernel::Authority;

        /** 内核积分契约的命名空间别名。 */
        namespace Impulse = Cbl::Kernel::Impulse;

        /** 内核状态契约的命名空间别名。 */
        namespace State = Cbl::Kernel::State;

        /** 内核工位层标量的命名空间别名。 */
        namespace Numeric = Cbl::Kernel::Numeric;

        /** 内核时间契约的命名空间别名。 */
        namespace Time = Cbl::Kernel::Time;

        /** 恒定物理步长，单位 s（规范 §16.6 默认 60 Hz）。 */
        inline constexpr double AcceptanceDeltaSeconds{1.0 / 60.0};

        /** 60 秒对应的物理步数（60 Hz）。 */
        inline constexpr std::uint32_t AcceptanceSixtySecondSteps{3600U};

        /** S6 判据：@c max_gain < 1e-3 m/s over 60 s（规范 §7.5 / §18 S6）。 */
        inline constexpr double SearcherGainTolerance{1.0e-3};

        /** 参考角色的名义探针半径 0.3 m（1/2^24 m）。 */
        inline constexpr std::int64_t AcceptanceProbeRadiusRaw{HostGeometry::RawLength(3, 10)};

        /** 参考角色的静置探针中心高度 0.3 m。 */
        inline constexpr double AcceptanceRestHeight{0.3};

        /** 确定性 64 位 LCG（Knuth MMIX 乘子）；同种子逐位相同。 */
        class TAcceptanceRng
        {
        public:
            /** @param InSeed 种子；内部先做一次雪崩混合。 */
            explicit TAcceptanceRng(std::uint64_t InSeed) noexcept
                : StateValue(InSeed ^ 0x9E3779B97F4A7C15ULL)
            {
            }

            /** @return 下一个 32 位无符号随机数。 */
            [[nodiscard]] std::uint32_t Next() noexcept
            {
                StateValue = (StateValue * 6364136223846793005ULL) + 1442695040888963407ULL;
                return static_cast<std::uint32_t>(StateValue >> 33U);
            }

            /** @return @c [0, InBound) 内的确定性整数；@p InBound 为 0 时返回 0。 */
            [[nodiscard]] std::uint32_t Below(std::uint32_t InBound) noexcept
            {
                return (InBound == 0U) ? 0U : (Next() % InBound);
            }

            /** @return @c [-InRange, InRange] 内的确定性整数。 */
            [[nodiscard]] std::int32_t Range(std::int32_t InRange) noexcept
            {
                const std::uint32_t span{static_cast<std::uint32_t>((2 * InRange) + 1)};
                return static_cast<std::int32_t>(Next() % span) - InRange;
            }

        private:
            /** 当前状态。 */
            std::uint64_t StateValue;
        };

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
        [[nodiscard]] inline double WorkingSpeedOf(const Numeric::WorkingState& InWorking) noexcept
        {
            return std::sqrt((InWorking.VelocityX * InWorking.VelocityX) + (InWorking.VelocityY * InWorking.VelocityY) +
                             (InWorking.VelocityZ * InWorking.VelocityZ));
        }

        /** @return 规范化状态重建的三维速率，单位 m/s。 */
        [[nodiscard]] inline double StateSpeedOf(const State::CanonicalState& InState) noexcept
        {
            const State::VelocityVector velocity{State::GetVelocity(InState)};
            return std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y) + (velocity.Z * velocity.Z));
        }

        /** @return 动能，单位 J。 */
        [[nodiscard]] inline double KineticEnergyOf(double InMassKilograms, double InSpeed) noexcept
        {
            return 0.5 * InMassKilograms * InSpeed * InSpeed;
        }

        /** @return 真空介质（无重力、无阻尼）：纯账本语义。 */
        [[nodiscard]] inline Impulse::MediumResponse MakeAcceptanceVacuum() noexcept
        {
            Impulse::MediumResponse medium{};
            medium.Gravity = 0.0;
            medium.LinearDamping = 0.0;
            return medium;
        }

        /** @return 标准重力介质（9.81 m/s²，无阻尼）。 */
        [[nodiscard]] inline Impulse::MediumResponse MakeAcceptanceGravity() noexcept
        {
            Impulse::MediumResponse medium{};
            medium.Gravity = 9.81;
            medium.LinearDamping = 0.0;
            return medium;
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
            (void)HostGeometry::AddBox(
                world,
                HostGeometry::KernelRaw3{
                    -HostGeometry::RawMeters(40), -HostGeometry::RawMeters(40), -HostGeometry::RawMeters(1)},
                HostGeometry::KernelRaw3{HostGeometry::RawMeters(40), HostGeometry::RawMeters(40), 0},
                1U,
                0U,
                static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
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
            State::CanonicalStateSpec spec{};
            spec.PositionX = 0.0;
            spec.PositionY = 0.0;
            spec.PositionZ = AcceptanceRestHeight;
            spec.Velocity = State::VelocityVector{InVelocityX, InVelocityY, InVelocityZ};
            spec.MassKilograms = InMassKilograms;
            character.State = State::MakeCanonicalState(spec);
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
        [[nodiscard]] inline Authority::AuthorityGrant MakeAttackGrant(std::uint32_t InMode,
                                                                       std::uint32_t InActId) noexcept
        {
            Authority::AuthorityGrant grant{};
            grant.ActId = InActId;
            grant.Priority = Authority::PriorityNormal;
            grant.Accumulate = Authority::EAccumulateMode::Override;
            grant.BudgetScope = Authority::EOwnerBudget::SharedAir;
            grant.GateKind = Authority::EGateKind::Respect;
            grant.GateMask = static_cast<std::uint16_t>(1U << static_cast<std::uint32_t>(Contact::EContactKind::Wall));
            grant.PhaseMask = 0U;
            switch (InMode)
            {
                case 0U:
                    break;
                case 1U:
                    grant.GateKind = Authority::EGateKind::Always;
                    break;
                case 2U:
                    grant.GateKind = Authority::EGateKind::Always;
                    grant.BudgetScope = Authority::EOwnerBudget::Own;
                    grant.BudgetPRaw = 1 << 20;
                    break;
                case 3U:
                    grant.BudgetScope = Authority::EOwnerBudget::VMaxOnly;
                    grant.VMaxRaw = 2000000;
                    break;
                case 4U:
                    grant.GateKind = Authority::EGateKind::Always;
                    grant.BudgetScope = Authority::EOwnerBudget::SharedAir;
                    grant.BudgetPRaw = 0;
                    break;
                case 5U:
                    grant.Priority = 2147483647;
                    grant.GateKind = Authority::EGateKind::Always;
                    break;
                case 6U:
                    grant.GateMask = 0xFFFFU;
                    grant.PhaseMask = 0xFFU;
                    grant.GateKind = Authority::EGateKind::Always;
                    break;
                default:
                    grant.GateKind = Authority::EGateKind::Always;
                    grant.Accumulate = Authority::EAccumulateMode::Set;
                    break;
            }
            return grant;
        }

        /** 把一条竖直朝上的接触写进快照的 actor 段（顶面 z = 0、点位于原点）。 */
        inline void WriteVerticalContact(Contact::CollisionSnapshot& InOutSnapshot,
                                         std::uint32_t InActor,
                                         std::uint32_t InProbeIndex,
                                         std::uint32_t InPrimitiveId,
                                         std::int32_t InPenetration,
                                         std::uint32_t InTau) noexcept
        {
            Contact::ContactHot hot{};
            hot.Key.ProbeIndex = InProbeIndex;
            hot.Key.PrimitiveId = InPrimitiveId;
            hot.NormalX = 0;
            hot.NormalY = 0;
            hot.NormalZ = static_cast<std::int16_t>(32767);
            hot.Penetration = InPenetration;
            hot.Tau = InTau;
            Contact::ContactCold cold{};
            cold.PointX = 0;
            cold.PointY = 0;
            cold.PointZ = 0;
            cold.Material = 0U;
            cold.Flags = static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable);
            (void)Contact::PushActorContact(InOutSnapshot, InActor, hot, cold);
        }

        /** @return 30 mm 穿透（1/2^24 m）；与参考角色静置时的接触偏移一致。 */
        [[nodiscard]] inline std::int32_t AcceptancePenetrationRaw() noexcept
        {
            return static_cast<std::int32_t>(Contact::QuantizePenetration(0.03));
        }

        /**
         * @brief 由授权与接触向量推进一个物理步；使用 @c StepFromSnapshot 的既有装配。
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
        inline void StepAttack(State::CanonicalState& InOutState,
                               Numeric::WorkingState& InOutWorking,
                               const Contact::CollisionSnapshot& InCurrent,
                               const Contact::CollisionSnapshot& InPrevious,
                               const Authority::AuthorityGrant* InGrants,
                               std::uint32_t InGrantCount,
                               const Impulse::ImpulseVector& InImpulse,
                               const Impulse::MediumResponse& InMedium,
                               double InPowerBudgetWatts,
                               std::uint64_t InStepIndex) noexcept
        {
            const Impulse::StepResult result{StepFromSnapshot(InCurrent,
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
}  // namespace Cbl::Kernel::Tests
