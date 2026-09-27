// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AuthorityGrant.cpp
 * @brief 仲裁四条规则（规范 §10.3）与四项输入一致性校验（规范 §10.2）的实现。
 */

#include <cbl/authority/AuthorityGrant.h>

#include <cstddef>
#include <cstdint>

namespace Cbl::Kernel::Authority
{
    namespace
    {
        /** @return 批量规则的公共入参检查结果。 */
        [[nodiscard]] EAuthorityError CheckOwnershipArguments(const AuthorityGrant* InGrants,
                                                              std::size_t InCount) noexcept
        {
            if ((InGrants == nullptr) && (InCount > 0U))
            {
                return EAuthorityError::NullInput;
            }
            if (InCount > MaxArbitrationCandidates)
            {
                return EAuthorityError::CountOverflow;
            }
            return EAuthorityError::None;
        }

        /**
         * @brief 按预算归属校验功率预算（规范 §10.3 ③、§8.1）。
         *
         * @c Own 必须为正（独占角色功率预算）；@c VMaxOnly 与 @c None 必须为 0（不施加功率）；
         * @c SharedAir 必须非负（从共享 P_air 池取用）。
         *
         * @param InGrant 待校验授权。
         * @return 预算与归属匹配时返回 @c EAuthorityError::None。
         */
        [[nodiscard]] EAuthorityError CheckBudget(const AuthorityGrant& InGrant) noexcept
        {
            switch (InGrant.BudgetScope)
            {
                case EOwnerBudget::Own:
                {
                    return (InGrant.BudgetPRaw > 0) ? EAuthorityError::None : EAuthorityError::InvalidBudget;
                }
                case EOwnerBudget::SharedAir:
                {
                    return (InGrant.BudgetPRaw >= 0) ? EAuthorityError::None : EAuthorityError::InvalidBudget;
                }
                case EOwnerBudget::VMaxOnly:
                case EOwnerBudget::None:
                {
                    return (InGrant.BudgetPRaw == 0) ? EAuthorityError::None : EAuthorityError::InvalidBudget;
                }
                default:
                {
                    return EAuthorityError::InvalidBudgetScope;
                }
            }
        }

        /**
         * @brief 候选与已保留集合之间的全部冲突位。
         *
         * 只读已保留前缀，因此可以在一次线性扫描里同时收集多类冲突。预算冲突只在两侧都是
         * @c Own 时成立：@c SharedAir 共享 P_air、@c VMaxOnly 与 @c None 不占预算。
         *
         * @param InKept 已保留授权数组。
         * @param InKeptCount 已保留数量。
         * @param InCandidate 待检查候选。
         * @return 冲突位掩码。
         */
        [[nodiscard]] std::uint32_t FindConflictFlags(const AuthorityGrant* InKept,
                                                      std::size_t InKeptCount,
                                                      const AuthorityGrant& InCandidate) noexcept
        {
            std::uint32_t conflicts{0U};
            for (std::size_t index = 0U; index < InKeptCount; ++index)
            {
                const AuthorityGrant& other{InKept[index]};
                if (other.ActId == InCandidate.ActId)
                {
                    conflicts = WithConflict(conflicts, EAuthorityConflict::DuplicateActId);
                }
                if (IsSameOwner(other.LinearOwner, other.ActId, InCandidate.LinearOwner, InCandidate.ActId))
                {
                    conflicts = WithConflict(conflicts, EAuthorityConflict::DuplicateLinearOwner);
                }
                if (IsSameOwner(other.AngularOwner, other.ActId, InCandidate.AngularOwner, InCandidate.ActId))
                {
                    conflicts = WithConflict(conflicts, EAuthorityConflict::DuplicateAngularOwner);
                }
                if ((other.BudgetScope == EOwnerBudget::Own) && (InCandidate.BudgetScope == EOwnerBudget::Own) &&
                    IsSameOwner(other.LinearOwner, other.ActId, InCandidate.LinearOwner, InCandidate.ActId))
                {
                    conflicts = WithConflict(conflicts, EAuthorityConflict::DuplicateBudgetOwner);
                }
            }
            return conflicts;
        }

        /**
         * @brief 只对**输出缓冲**做显式插入排序（规范 §10.3 ① 的单次遍历口径）。
         *
         * 用插入排序而不是 @c std::sort：后者不稳定，会破坏「同键按规范字节序」的显式
         * 全序，从而让重复 @c actId 的保留规则依赖输入顺序。输入数组在这里不被触碰。
         *
         * @param InOutGrants 待排序数组，按 (priority 降序, actId 升序) 就位。
         * @param InCount 元素数量。
         */
        void SortGrants(AuthorityGrant* InOutGrants, std::size_t InCount) noexcept
        {
            for (std::size_t index = 1U; index < InCount; ++index)
            {
                const AuthorityGrant key{InOutGrants[index]};
                std::size_t position{index};
                while (position > 0U)
                {
                    if (!IsGrantBefore(key, InOutGrants[position - 1U]))
                    {
                        break;
                    }
                    InOutGrants[position] = InOutGrants[position - 1U];
                    --position;
                }
                InOutGrants[position] = key;
            }
        }
    }  // namespace

    EAuthorityError ValidateGrant(const AuthorityGrant& InGrant) noexcept
    {
        if (InGrant.ActId == 0U)
        {
            return EAuthorityError::InvalidActId;
        }
        if (static_cast<std::uint8_t>(InGrant.LinearOwner) >= static_cast<std::uint8_t>(EOwnerKind::Count))
        {
            return EAuthorityError::InvalidOwnerKind;
        }
        if (static_cast<std::uint8_t>(InGrant.AngularOwner) >= static_cast<std::uint8_t>(EOwnerKind::Count))
        {
            return EAuthorityError::InvalidOwnerKind;
        }
        if (static_cast<std::uint8_t>(InGrant.Accumulate) >= static_cast<std::uint8_t>(EAccumulateMode::Count))
        {
            return EAuthorityError::InvalidAccumulateMode;
        }

        const EAuthorityError gateError{ValidateGate(InGrant)};
        if (gateError != EAuthorityError::None)
        {
            return gateError;
        }

        const EAuthorityError budgetError{CheckBudget(InGrant)};
        if (budgetError != EAuthorityError::None)
        {
            return budgetError;
        }

        if (InGrant.VMaxRaw < 0)
        {
            return EAuthorityError::InvalidSpeedLimit;
        }
        if (HasAuthorityFlag(InGrant.Flags, EAuthorityFlag::HasTimeline))
        {
            const LocomotionTimeline& timeline{InGrant.Timeline};
            if ((timeline.WindupRaw == 0U) && (timeline.ImpulseRaw == 0U) && (timeline.SustainRaw == 0U) &&
                (timeline.RecoveryRaw == 0U))
            {
                return EAuthorityError::InvalidTimeline;
            }
        }
        return EAuthorityError::None;
    }

    EAuthorityError ValidateLinearOwnership(const AuthorityGrant* InGrants, std::size_t InCount) noexcept
    {
        const EAuthorityError arguments{CheckOwnershipArguments(InGrants, InCount)};
        if (arguments != EAuthorityError::None)
        {
            return arguments;
        }

        for (std::size_t index = 0U; index < InCount; ++index)
        {
            if (static_cast<std::uint8_t>(InGrants[index].LinearOwner) >= static_cast<std::uint8_t>(EOwnerKind::Count))
            {
                return EAuthorityError::InvalidOwnerKind;
            }
        }
        for (std::size_t index = 0U; index < InCount; ++index)
        {
            if ((InGrants[index].LinearOwner == EOwnerKind::ActId) && (InGrants[index].ActId == 0U))
            {
                return EAuthorityError::InvalidActId;
            }
        }
        for (std::size_t left = 0U; left < InCount; ++left)
        {
            for (std::size_t right = left + 1U; right < InCount; ++right)
            {
                if (IsSameOwner(InGrants[left].LinearOwner,
                                InGrants[left].ActId,
                                InGrants[right].LinearOwner,
                                InGrants[right].ActId))
                {
                    return EAuthorityError::DuplicateLinearOwner;
                }
            }
        }
        return EAuthorityError::None;
    }

    EAuthorityError ValidateAngularOwnership(const AuthorityGrant* InGrants, std::size_t InCount) noexcept
    {
        const EAuthorityError arguments{CheckOwnershipArguments(InGrants, InCount)};
        if (arguments != EAuthorityError::None)
        {
            return arguments;
        }

        for (std::size_t index = 0U; index < InCount; ++index)
        {
            if (static_cast<std::uint8_t>(InGrants[index].AngularOwner) >= static_cast<std::uint8_t>(EOwnerKind::Count))
            {
                return EAuthorityError::InvalidOwnerKind;
            }
        }
        for (std::size_t index = 0U; index < InCount; ++index)
        {
            if ((InGrants[index].AngularOwner == EOwnerKind::ActId) && (InGrants[index].ActId == 0U))
            {
                return EAuthorityError::InvalidActId;
            }
        }
        for (std::size_t left = 0U; left < InCount; ++left)
        {
            for (std::size_t right = left + 1U; right < InCount; ++right)
            {
                if (IsSameOwner(InGrants[left].AngularOwner,
                                InGrants[left].ActId,
                                InGrants[right].AngularOwner,
                                InGrants[right].ActId))
                {
                    return EAuthorityError::DuplicateAngularOwner;
                }
            }
        }
        return EAuthorityError::None;
    }

    EAuthorityError ValidateGate(const AuthorityGrant& InGrant) noexcept
    {
        if (static_cast<std::uint8_t>(InGrant.GateKind) >= static_cast<std::uint8_t>(EGateKind::Count))
        {
            return EAuthorityError::InvalidGateKind;
        }
        if (InGrant.GateKind == EGateKind::Respect)
        {
            if (InGrant.GateMask == 0U)
            {
                return EAuthorityError::InvalidContactGate;
            }
            if ((static_cast<std::uint32_t>(InGrant.GateMask) >> ContactKindCount) != 0U)
            {
                return EAuthorityError::InvalidContactGate;
            }
        }
        if ((static_cast<std::uint32_t>(InGrant.PhaseMask) >> PhaseBitCount) != 0U)
        {
            return EAuthorityError::InvalidPhaseMask;
        }
        return EAuthorityError::None;
    }

    EAuthorityError EvaluateGate(const AuthorityGrant& InGrant,
                                 EContactKind InContactKind,
                                 ETimelinePhase InPhase,
                                 bool& OutOpen) noexcept
    {
        OutOpen = false;

        const EAuthorityError gateError{ValidateGate(InGrant)};
        if (gateError != EAuthorityError::None)
        {
            return gateError;
        }
        if (static_cast<std::uint8_t>(InContactKind) >= ContactKindCount)
        {
            return EAuthorityError::InvalidContactKind;
        }
        if (static_cast<std::uint8_t>(InPhase) >= static_cast<std::uint8_t>(ETimelinePhase::Count))
        {
            return EAuthorityError::InvalidTimelinePhase;
        }

        if (InGrant.GateKind == EGateKind::Always)
        {
            // 旁路两个掩码（规范 §8.1 的 always）。
            OutOpen = true;
            return EAuthorityError::None;
        }

        const bool contactOpen{(InGrant.GateMask & ToContactGateBit(InContactKind)) != 0U};
        const bool phaseOpen{(InGrant.PhaseMask == 0U) || ((InGrant.PhaseMask & ToPhaseBit(InPhase)) != 0U)};
        OutOpen = contactOpen && phaseOpen;
        return EAuthorityError::None;
    }

    EAuthorityError ValidateBudgetOwnership(const AuthorityGrant* InGrants, std::size_t InCount) noexcept
    {
        const EAuthorityError arguments{CheckOwnershipArguments(InGrants, InCount)};
        if (arguments != EAuthorityError::None)
        {
            return arguments;
        }

        for (std::size_t index = 0U; index < InCount; ++index)
        {
            const EAuthorityError budgetError{CheckBudget(InGrants[index])};
            if (budgetError != EAuthorityError::None)
            {
                return budgetError;
            }
        }
        for (std::size_t left = 0U; left < InCount; ++left)
        {
            if (InGrants[left].BudgetScope != EOwnerBudget::Own)
            {
                continue;
            }
            for (std::size_t right = left + 1U; right < InCount; ++right)
            {
                if (InGrants[right].BudgetScope != EOwnerBudget::Own)
                {
                    continue;
                }
                if (IsSameOwner(InGrants[left].LinearOwner,
                                InGrants[left].ActId,
                                InGrants[right].LinearOwner,
                                InGrants[right].ActId))
                {
                    return EAuthorityError::DuplicateBudgetOwner;
                }
            }
        }
        return EAuthorityError::None;
    }

    EAuthorityError Arbitrate(const AuthorityGrant* InCandidates,
                              std::size_t InCount,
                              AuthorityGrant* OutSorted,
                              std::size_t InCapacity,
                              ArbitrationReport& OutReport) noexcept
    {
        OutReport = ArbitrationReport{};
        OutReport.CandidateCount = InCount;

        if ((InCandidates == nullptr) && (InCount > 0U))
        {
            return EAuthorityError::NullInput;
        }
        if (InCount > MaxArbitrationCandidates)
        {
            return EAuthorityError::CountOverflow;
        }
        if ((InCount > 0U) && ((OutSorted == nullptr) || (InCapacity < InCount)))
        {
            return EAuthorityError::BufferTooSmall;
        }

        bool hasFirstError{false};
        AuthorityGrant firstErrorGrant{};

        // §10.3 ① 单次遍历：候选数组只在这里被读取，读出后立即校验并前向追加。
        std::size_t validCount{0U};
        for (std::size_t index = 0U; index < InCount; ++index)
        {
            ++OutReport.InputTouches;
            const AuthorityGrant candidate{InCandidates[index]};
            if (!IsPriorityInBand(candidate.Priority))
            {
                OutReport.DiagnosticFlags =
                    WithDiagnostic(OutReport.DiagnosticFlags, EAuthorityDiagnostic::PriorityOutOfBand);
            }
            const EAuthorityError error{ValidateGrant(candidate)};
            if (error != EAuthorityError::None)
            {
                ++OutReport.RejectedCount;
                OutReport.ConflictFlags = WithConflict(OutReport.ConflictFlags, EAuthorityConflict::RejectedInvalid);
                if ((!hasFirstError) || IsGrantBefore(candidate, firstErrorGrant))
                {
                    hasFirstError = true;
                    firstErrorGrant = candidate;
                    OutReport.FirstError = error;
                }
                continue;
            }
            OutSorted[validCount] = candidate;
            ++validCount;
        }

        // §10.3 ① 排序只触碰输出缓冲，输入数组不再被读取。
        SortGrants(OutSorted, validCount);

        // 冲突规范化：每个归属的第一个声明保留，其余确定性剔除。
        std::size_t keptCount{0U};
        for (std::size_t index = 0U; index < validCount; ++index)
        {
            const AuthorityGrant candidate{OutSorted[index]};
            const std::uint32_t conflicts{FindConflictFlags(OutSorted, keptCount, candidate)};
            if (conflicts != 0U)
            {
                OutReport.ConflictFlags |= conflicts;
                ++OutReport.RejectedCount;
                continue;
            }
            OutSorted[keptCount] = candidate;
            ++keptCount;
        }

        // §10.3 ④：输出中至多保留一个 Own 发力授权（规范序最前者），其余撤销。
        std::size_t authorizedCount{0U};
        bool hasThrustHolder{false};
        for (std::size_t index = 0U; index < keptCount; ++index)
        {
            const AuthorityGrant candidate{OutSorted[index]};
            if (candidate.BudgetScope == EOwnerBudget::Own)
            {
                if (hasThrustHolder)
                {
                    OutReport.ConflictFlags =
                        WithConflict(OutReport.ConflictFlags, EAuthorityConflict::ThrustCancelled);
                    ++OutReport.RejectedCount;
                    continue;
                }
                hasThrustHolder = true;
            }
            OutSorted[authorizedCount] = candidate;
            ++authorizedCount;
        }

        OutReport.AcceptedCount = authorizedCount;
        return OutReport.FirstError;
    }
}  // namespace Cbl::Kernel::Authority
