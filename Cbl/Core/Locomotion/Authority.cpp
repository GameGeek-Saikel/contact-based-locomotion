// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Authority.cpp
 * @brief 仲裁四条规则与四项输入一致性校验的实现。
 */

#include <Cbl/Core/Locomotion/Authority.h>

#include <cstddef>
#include <cstdint>

#include <Cbl/Math/Detail/Algorithm.h>

namespace Cbl::Kernel::Locomotion
{
    namespace
    {
        using Math::Detail::InsertionSort;

        [[nodiscard]] AuthorityError CheckOwnershipArguments(const AuthorityGrant* InGrants,
                                                             std::size_t InCount) noexcept;

        using OwnerField = OwnerKind AuthorityGrant::*;

        /**
         * @brief 某一归属字段的唯一性校验。
         *
         * 两趟结构（先逐条查类别与 @c ActId，再两两查归属冲突）保证返回码与输入顺序无关；
         * 线动量与角动量两条规则只差比较哪个字段，因此共用这一份实现。
         *
         * @param InDuplicateError 发现重复归属时返回的错误码。
         * @return 首个不满足的规则；全部满足时返回 @c AuthorityError::None。
         */
        [[nodiscard]] AuthorityError ValidateOwnershipField(const AuthorityGrant* InGrants,
                                                            std::size_t InCount,
                                                            OwnerField InField,
                                                            AuthorityError InDuplicateError) noexcept
        {
            const AuthorityError arguments{CheckOwnershipArguments(InGrants, InCount)};
            if (arguments != AuthorityError::None)
            {
                return arguments;
            }

            for (std::size_t index = 0U; index < InCount; ++index)
            {
                if (static_cast<std::uint8_t>(InGrants[index].*InField) >= static_cast<std::uint8_t>(OwnerKind::Count))
                {
                    return AuthorityError::InvalidOwnerKind;
                }
            }
            for (std::size_t index = 0U; index < InCount; ++index)
            {
                if (((InGrants[index].*InField) == OwnerKind::ActId) && (InGrants[index].ActId == 0U))
                {
                    return AuthorityError::InvalidActId;
                }
            }
            for (std::size_t left = 0U; left < InCount; ++left)
            {
                for (std::size_t right = left + 1U; right < InCount; ++right)
                {
                    if (IsSameOwner(InGrants[left].*InField,
                                    InGrants[left].ActId,
                                    InGrants[right].*InField,
                                    InGrants[right].ActId))
                    {
                        return InDuplicateError;
                    }
                }
            }
            return AuthorityError::None;
        }

        [[nodiscard]] AuthorityError CheckOwnershipArguments(const AuthorityGrant* InGrants,
                                                             std::size_t InCount) noexcept
        {
            if ((InGrants == nullptr) && (InCount > 0U))
            {
                return AuthorityError::NullInput;
            }
            if (InCount > MaxArbitrationCandidates)
            {
                return AuthorityError::CountOverflow;
            }
            return AuthorityError::None;
        }

        /**
         * @c Own 必须为正（独占角色功率预算）；@c VMaxOnly 与 @c None 必须为 0（不施加功率）；
         * @c SharedAir 必须非负（从共享 P_air 池取用）。
         */
        [[nodiscard]] AuthorityError CheckBudget(const AuthorityGrant& InGrant) noexcept
        {
            switch (InGrant.BudgetScope)
            {
                case OwnerBudget::Own:
                {
                    return (InGrant.BudgetPRaw > 0) ? AuthorityError::None : AuthorityError::InvalidBudget;
                }
                case OwnerBudget::SharedAir:
                {
                    return (InGrant.BudgetPRaw >= 0) ? AuthorityError::None : AuthorityError::InvalidBudget;
                }
                case OwnerBudget::VMaxOnly:
                case OwnerBudget::None:
                {
                    return (InGrant.BudgetPRaw == 0) ? AuthorityError::None : AuthorityError::InvalidBudget;
                }
                default:
                {
                    return AuthorityError::InvalidBudgetScope;
                }
            }
        }

        /**
         * @brief 候选与已保留集合之间的全部冲突位。
         *
         * 只读已保留前缀，因此可在一次线性扫描里同时收集多类冲突；预算冲突只在两侧都是
         * @c Own 时成立（@c SharedAir 共享 P_air，@c VMaxOnly 与 @c None 不占预算）。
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
                    conflicts = WithConflict(conflicts, AuthorityConflict::DuplicateActId);
                }
                if (IsSameOwner(other.LinearOwner, other.ActId, InCandidate.LinearOwner, InCandidate.ActId))
                {
                    conflicts = WithConflict(conflicts, AuthorityConflict::DuplicateLinearOwner);
                }
                if (IsSameOwner(other.AngularOwner, other.ActId, InCandidate.AngularOwner, InCandidate.ActId))
                {
                    conflicts = WithConflict(conflicts, AuthorityConflict::DuplicateAngularOwner);
                }
                if ((other.BudgetScope == OwnerBudget::Own) && (InCandidate.BudgetScope == OwnerBudget::Own) &&
                    IsSameOwner(other.LinearOwner, other.ActId, InCandidate.LinearOwner, InCandidate.ActId))
                {
                    conflicts = WithConflict(conflicts, AuthorityConflict::DuplicateBudgetOwner);
                }
            }
            return conflicts;
        }
    }  // namespace

    AuthorityError ValidateGrant(const AuthorityGrant& InGrant) noexcept
    {
        if (InGrant.ActId == 0U)
        {
            return AuthorityError::InvalidActId;
        }
        if (static_cast<std::uint8_t>(InGrant.LinearOwner) >= static_cast<std::uint8_t>(OwnerKind::Count))
        {
            return AuthorityError::InvalidOwnerKind;
        }
        if (static_cast<std::uint8_t>(InGrant.AngularOwner) >= static_cast<std::uint8_t>(OwnerKind::Count))
        {
            return AuthorityError::InvalidOwnerKind;
        }
        if (static_cast<std::uint8_t>(InGrant.Accumulate) >= static_cast<std::uint8_t>(AccumulateMode::Count))
        {
            return AuthorityError::InvalidAccumulateMode;
        }

        const AuthorityError gateError{ValidateGate(InGrant)};
        if (gateError != AuthorityError::None)
        {
            return gateError;
        }

        const AuthorityError budgetError{CheckBudget(InGrant)};
        if (budgetError != AuthorityError::None)
        {
            return budgetError;
        }

        if (InGrant.VMaxRaw < 0)
        {
            return AuthorityError::InvalidSpeedLimit;
        }
        if (HasAuthorityFlag(InGrant.Flags, AuthorityFlag::HasTimeline))
        {
            const LocomotionTimeline& timeline{InGrant.Timeline};
            if ((timeline.WindupRaw == 0U) && (timeline.ImpulseRaw == 0U) && (timeline.SustainRaw == 0U) &&
                (timeline.RecoveryRaw == 0U))
            {
                return AuthorityError::InvalidTimeline;
            }
        }
        return AuthorityError::None;
    }

    AuthorityError ValidateLinearOwnership(const AuthorityGrant* InGrants, std::size_t InCount) noexcept
    {
        return ValidateOwnershipField(
            InGrants, InCount, &AuthorityGrant::LinearOwner, AuthorityError::DuplicateLinearOwner);
    }

    AuthorityError ValidateAngularOwnership(const AuthorityGrant* InGrants, std::size_t InCount) noexcept
    {
        return ValidateOwnershipField(
            InGrants, InCount, &AuthorityGrant::AngularOwner, AuthorityError::DuplicateAngularOwner);
    }

    AuthorityError ValidateGate(const AuthorityGrant& InGrant) noexcept
    {
        if (static_cast<std::uint8_t>(InGrant.Gate) >= static_cast<std::uint8_t>(GateKind::Count))
        {
            return AuthorityError::InvalidGateKind;
        }
        if (InGrant.Gate == GateKind::Respect)
        {
            if (InGrant.GateMask == 0U)
            {
                return AuthorityError::InvalidContactGate;
            }
            // 位域划分（见 Contacts/Types.h）：[0..9] ContactKind；[10..13] ChannelRole（全 0 = 不限角色）；
            // [14..15] 保留，置位即非法。原先"第 10 位及以上必须为 0"的检查被本行取代——
            // 第 10..13 位现在承载角色域，是**有意放宽**（规范 §9.2）。
            if ((InGrant.GateMask & Contacts::GateMaskReservedField) != 0U)
            {
                return AuthorityError::InvalidContactGate;
            }
        }
        if ((static_cast<std::uint32_t>(InGrant.PhaseMask) >> PhaseBitCount) != 0U)
        {
            return AuthorityError::InvalidPhaseMask;
        }
        return AuthorityError::None;
    }

    AuthorityError EvaluateGate(const AuthorityGrant& InGrant,
                                ContactKind InContactKind,
                                TimelinePhase InPhase,
                                bool& OutOpen,
                                std::uint8_t InRoleMask) noexcept
    {
        OutOpen = false;

        const AuthorityError gateError{ValidateGate(InGrant)};
        if (gateError != AuthorityError::None)
        {
            return gateError;
        }
        if (static_cast<std::uint8_t>(InContactKind) >= ContactKindCount)
        {
            return AuthorityError::InvalidContactKind;
        }
        if (static_cast<std::uint8_t>(InPhase) >= static_cast<std::uint8_t>(TimelinePhase::Count))
        {
            return AuthorityError::InvalidTimelinePhase;
        }

        if (InGrant.Gate == GateKind::Always)
        {
            OutOpen = true;
            return AuthorityError::None;
        }

        // 角色位：宿主显式给出则用它；否则按 ContactKind → ChannelRole 的默认映射折算。
        // 角色域为 0（既有配置）时 IsChannelGatedOpen 只看 kind 域 ⇒ 与引入 ChannelRole 之前逐位相同。
        const std::uint8_t effectiveRole{(InRoleMask != 0U) ? InRoleMask
                                                            : Contacts::ContactKindToChannelRole(InContactKind)};
        const bool ContactOpen{IsChannelGatedOpen(InGrant.GateMask, InContactKind, effectiveRole)};
        const bool PhaseOpen{(InGrant.PhaseMask == 0U) || ((InGrant.PhaseMask & ToPhaseBit(InPhase)) != 0U)};
        OutOpen = ContactOpen && PhaseOpen;
        return AuthorityError::None;
    }

    AuthorityError ValidateBudgetOwnership(const AuthorityGrant* InGrants, std::size_t InCount) noexcept
    {
        const AuthorityError arguments{CheckOwnershipArguments(InGrants, InCount)};
        if (arguments != AuthorityError::None)
        {
            return arguments;
        }

        for (std::size_t index = 0U; index < InCount; ++index)
        {
            const AuthorityError budgetError{CheckBudget(InGrants[index])};
            if (budgetError != AuthorityError::None)
            {
                return budgetError;
            }
        }
        for (std::size_t left = 0U; left < InCount; ++left)
        {
            if (InGrants[left].BudgetScope != OwnerBudget::Own)
            {
                continue;
            }
            for (std::size_t right = left + 1U; right < InCount; ++right)
            {
                if (InGrants[right].BudgetScope != OwnerBudget::Own)
                {
                    continue;
                }
                if (IsSameOwner(InGrants[left].LinearOwner,
                                InGrants[left].ActId,
                                InGrants[right].LinearOwner,
                                InGrants[right].ActId))
                {
                    return AuthorityError::DuplicateBudgetOwner;
                }
            }
        }
        return AuthorityError::None;
    }

    AuthorityError Arbitrate(const AuthorityGrant* InCandidates,
                             std::size_t InCount,
                             AuthorityGrant* OutSorted,
                             std::size_t InCapacity,
                             ArbitrationReport& OutReport) noexcept
    {
        OutReport = ArbitrationReport{};
        OutReport.CandidateCount = InCount;

        if ((InCandidates == nullptr) && (InCount > 0U))
        {
            return AuthorityError::NullInput;
        }
        if (InCount > MaxArbitrationCandidates)
        {
            return AuthorityError::CountOverflow;
        }
        if ((InCount > 0U) && ((OutSorted == nullptr) || (InCapacity < InCount)))
        {
            return AuthorityError::BufferTooSmall;
        }

        bool HasFirstError{false};
        AuthorityGrant firstErrorGrant{};

        // 单次遍历：候选数组只在这里被读取，读出后立即校验并前向追加。
        std::size_t validCount{0U};
        for (std::size_t index = 0U; index < InCount; ++index)
        {
            ++OutReport.InputTouches;
            const AuthorityGrant candidate{InCandidates[index]};
            if (!IsPriorityInBand(candidate.Priority))
            {
                OutReport.DiagnosticFlags =
                    WithDiagnostic(OutReport.DiagnosticFlags, AuthorityDiagnostic::PriorityOutOfBand);
            }
            const AuthorityError error{ValidateGrant(candidate)};
            if (error != AuthorityError::None)
            {
                ++OutReport.RejectedCount;
                OutReport.ConflictFlags = WithConflict(OutReport.ConflictFlags, AuthorityConflict::RejectedInvalid);
                if ((!HasFirstError) || IsGrantBefore(candidate, firstErrorGrant))
                {
                    HasFirstError = true;
                    firstErrorGrant = candidate;
                    OutReport.FirstError = error;
                }
                continue;
            }
            OutSorted[validCount] = candidate;
            ++validCount;
        }

        // 排序只触碰输出缓冲，输入数组不再被读取。用稳定插入排序而不是 std::sort：后者不稳定，
        // 会破坏「同键按序列化字节序」的显式全序，从而让重复 actId 的保留规则依赖输入顺序。
        InsertionSort(OutSorted,
                      validCount,
                      [](const AuthorityGrant& InLeft, const AuthorityGrant& InRight)
                      { return IsGrantBefore(InLeft, InRight); });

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

        // 规则 ④：输出中至多保留一个 Own 发力授权（全序最前者），其余撤销。
        std::size_t authorizedCount{0U};
        bool HasThrustHolder{false};
        for (std::size_t index = 0U; index < keptCount; ++index)
        {
            const AuthorityGrant candidate{OutSorted[index]};
            if (candidate.BudgetScope == OwnerBudget::Own)
            {
                if (HasThrustHolder)
                {
                    OutReport.ConflictFlags = WithConflict(OutReport.ConflictFlags, AuthorityConflict::ThrustCancelled);
                    ++OutReport.RejectedCount;
                    continue;
                }
                HasThrustHolder = true;
            }
            OutSorted[authorizedCount] = candidate;
            ++authorizedCount;
        }

        OutReport.AcceptedCount = authorizedCount;
        return OutReport.FirstError;
    }
}  // namespace Cbl::Kernel::Locomotion
