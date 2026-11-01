// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AuthorityArbitrationTest.cpp
 * @brief 权威仲裁的验收测试：裁决规则、输入一致性校验、排序键与顺序无关性。
 */

#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Replay/HashBytes.h>
#include <Cbl/Core/Contacts/Types.h>

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Contacts::ContactKind;
    using Locomotion::AccumulateMode;
    using Locomotion::Arbitrate;
    using Locomotion::ArbitrationReport;
    using Locomotion::AuthorityConflict;
    using Locomotion::AuthorityDiagnostic;
    using Locomotion::AuthorityError;
    using Locomotion::AuthorityFlag;
    using Locomotion::AuthorityGrant;
    using Locomotion::ContactKindCount;
    using Locomotion::DequantizePowerRaw;
    using Locomotion::DequantizeTimelineRaw;
    using Locomotion::DequantizeVMaxRaw;
    using Locomotion::EvaluateGate;
    using Locomotion::GateKind;
    using Locomotion::GrantSerializedSize;
    using Locomotion::HasConflict;
    using Locomotion::HasDiagnostic;
    using Locomotion::IsChannelGatedOpen;
    using Locomotion::IsGrantBefore;
    using Locomotion::IsSameOwner;
    using Locomotion::LocomotionTimeline;
    using Locomotion::MaxArbitrationCandidates;
    using Locomotion::OwnerBudget;
    using Locomotion::OwnerKind;
    using Locomotion::QuantizePowerRaw;
    using Locomotion::QuantizeTimelineRaw;
    using Locomotion::QuantizeVMaxRaw;
    using Locomotion::SerializeGrant;
    using Locomotion::TimelinePhase;
    using Locomotion::ToContactGateBit;
    using Locomotion::ToPhaseBit;
    using Locomotion::ValidateAngularOwnership;
    using Locomotion::ValidateBudgetOwnership;
    using Locomotion::ValidateGate;
    using Locomotion::ValidateGrant;
    using Locomotion::ValidateLinearOwnership;
    using Locomotion::WithAuthorityFlag;
    using Replay::HashBytes;

    namespace
    {
        /**
         * @return 一条合法授权：ActId 归属、Always 门控、Override 合成、共享 P_air、1 W / 1 m/s。
         *
         * 默认 SharedAir 是为了让多 grant 的排序 / 冲突测试不被「单一 Own 发力授权」规则误伤；
         * 需要该规则的用例自行置 OwnerBudget::Own。
         */
        AuthorityGrant MakeGrant(std::uint32_t InActId, std::int32_t InPriority)
        {
            AuthorityGrant grant{};
            grant.ActId = InActId;
            grant.Priority = InPriority;
            grant.BudgetPRaw = 1024;
            grant.VMaxRaw = 65536;
            grant.LinearOwner = OwnerKind::ActId;
            grant.AngularOwner = OwnerKind::None;
            grant.Gate = GateKind::Always;
            grant.Accumulate = AccumulateMode::Override;
            grant.BudgetScope = OwnerBudget::SharedAir;
            return grant;
        }

        bool SameGrant(const AuthorityGrant& InLeft, const AuthorityGrant& InRight)
        {
            std::uint8_t left[GrantSerializedSize]{};
            std::uint8_t right[GrantSerializedSize]{};
            SerializeGrant(InLeft, left);
            SerializeGrant(InRight, right);
            for (std::size_t index = 0U; index < GrantSerializedSize; ++index)
            {
                if (left[index] != right[index])
                {
                    return false;
                }
            }
            return true;
        }

        /** @return 已排序授权列表的折叠哈希（逐条规范字节序，种子接续）。 */
        std::uint64_t HashGrants(const AuthorityGrant* InGrants, std::size_t InCount)
        {
            std::uint64_t hash{0U};
            std::uint8_t bytes[GrantSerializedSize]{};
            for (std::size_t index = 0U; index < InCount; ++index)
            {
                SerializeGrant(InGrants[index], bytes);
                hash = HashBytes(bytes, sizeof(bytes), hash);
            }
            return hash;
        }

        /**
         * @brief 按给定下标顺序喂入同一批候选，返回输出的折叠哈希。
         */
        template<std::size_t N>
        std::uint64_t ArbitrateInOrder(const std::array<AuthorityGrant, N>& InCandidates,
                                       const std::array<std::size_t, N>& InOrder,
                                       std::array<AuthorityGrant, N>& OutSorted,
                                       ArbitrationReport& OutReport)
        {
            std::array<AuthorityGrant, N> ordered{};
            for (std::size_t index = 0U; index < N; ++index)
            {
                ordered[index] = InCandidates[InOrder[index]];
            }
            (void)Arbitrate(ordered.data(), ordered.size(), OutSorted.data(), OutSorted.size(), OutReport);
            return HashGrants(OutSorted.data(), OutReport.AcceptedCount);
        }

        /** @return 含线/角/预算冲突的 6 条候选（顺序无关的真值集合）。 */
        std::array<AuthorityGrant, 6U> MakeConflictSet()
        {
            std::array<AuthorityGrant, 6U> candidates{MakeGrant(3U, 10),
                                                      MakeGrant(1U, 10),
                                                      MakeGrant(7U, 50),
                                                      MakeGrant(5U, 20),
                                                      MakeGrant(2U, 50),
                                                      MakeGrant(4U, 20)};
            candidates[2].LinearOwner = OwnerKind::Player;  // 与 candidates[3] 抢线动量与 Own 预算
            candidates[2].BudgetScope = OwnerBudget::Own;
            candidates[3].LinearOwner = OwnerKind::Player;
            candidates[3].BudgetScope = OwnerBudget::Own;
            candidates[4].AngularOwner = OwnerKind::Player;  // 与 candidates[5] 抢角动量
            candidates[5].AngularOwner = OwnerKind::Player;
            return candidates;
        }

        /** @return 优先级平局集合：priority 9 与 5 各有两条以上，用于排序键断言。 */
        std::array<AuthorityGrant, 6U> MakeTieSet()
        {
            return std::array<AuthorityGrant, 6U>{MakeGrant(9U, 5),
                                                  MakeGrant(1U, 5),
                                                  MakeGrant(4U, 9),
                                                  MakeGrant(2U, 1),
                                                  MakeGrant(7U, 9),
                                                  MakeGrant(3U, 5)};
        }
    }  // namespace

    TEST(AuthorityGrant, LayoutIsFrozen)
    {
        EXPECT_EQ(sizeof(AuthorityGrant), 44U);
        EXPECT_EQ(alignof(AuthorityGrant), 4U);
        EXPECT_EQ(sizeof(LocomotionTimeline), 16U);
        EXPECT_EQ(offsetof(AuthorityGrant, ActId), 0U);
        EXPECT_EQ(offsetof(AuthorityGrant, Priority), 4U);
        EXPECT_EQ(offsetof(AuthorityGrant, BudgetPRaw), 8U);
        EXPECT_EQ(offsetof(AuthorityGrant, VMaxRaw), 12U);
        EXPECT_EQ(offsetof(AuthorityGrant, Timeline), 16U);
        EXPECT_EQ(offsetof(AuthorityGrant, GateMask), 32U);
        EXPECT_EQ(offsetof(AuthorityGrant, Flags), 34U);
        EXPECT_EQ(offsetof(AuthorityGrant, LinearOwner), 36U);
        EXPECT_EQ(offsetof(AuthorityGrant, AngularOwner), 37U);
        EXPECT_EQ(offsetof(AuthorityGrant, Gate), 38U);
        EXPECT_EQ(offsetof(AuthorityGrant, Accumulate), 39U);
        EXPECT_EQ(offsetof(AuthorityGrant, BudgetScope), 40U);
        EXPECT_EQ(offsetof(AuthorityGrant, PhaseMask), 41U);
        EXPECT_EQ(offsetof(AuthorityGrant, Reserved), 42U);
        EXPECT_EQ(GrantSerializedSize, offsetof(AuthorityGrant, Reserved));
        EXPECT_TRUE(std::is_trivially_copyable_v<AuthorityGrant>);
        EXPECT_TRUE(std::is_standard_layout_v<AuthorityGrant>);

        std::printf("AUTHORITY_GRANT sizeof=%llu align=%llu serialized=%llu timeline=%llu\n",
                    static_cast<unsigned long long>(sizeof(AuthorityGrant)),
                    static_cast<unsigned long long>(alignof(AuthorityGrant)),
                    static_cast<unsigned long long>(GrantSerializedSize),
                    static_cast<unsigned long long>(sizeof(LocomotionTimeline)));
        std::printf("AUTHORITY_GRANT offsets act=%llu prio=%llu budget=%llu vmax=%llu tl=%llu gate=%llu flags=%llu "
                    "lin=%llu ang=%llu gk=%llu acc=%llu scope=%llu phase=%llu reserved=%llu\n",
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, ActId)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, Priority)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, BudgetPRaw)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, VMaxRaw)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, Timeline)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, GateMask)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, Flags)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, LinearOwner)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, AngularOwner)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, Gate)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, Accumulate)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, BudgetScope)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, PhaseMask)),
                    static_cast<unsigned long long>(offsetof(AuthorityGrant, Reserved)));
    }

    TEST(AuthorityGrant, QuantaRoundTrip)
    {
        EXPECT_EQ(QuantizePowerRaw(1.0), 1024);
        EXPECT_DOUBLE_EQ(DequantizePowerRaw(1024), 1.0);
        EXPECT_EQ(QuantizeVMaxRaw(1.0), 65536);
        EXPECT_DOUBLE_EQ(DequantizeVMaxRaw(65536), 1.0);
        EXPECT_EQ(QuantizeTimelineRaw(1.0), 1048576U);
        EXPECT_DOUBLE_EQ(DequantizeTimelineRaw(1048576U), 1.0);

        const double nan{std::numeric_limits<double>::quiet_NaN()};
        EXPECT_EQ(QuantizePowerRaw(nan), 0);
        EXPECT_EQ(QuantizeTimelineRaw(nan), 0U);
        EXPECT_EQ(QuantizeTimelineRaw(-1.0), 0U);
        EXPECT_EQ(QuantizeTimelineRaw(std::numeric_limits<double>::infinity()),
                  std::numeric_limits<std::uint32_t>::max());
        EXPECT_EQ(QuantizeTimelineRaw(-std::numeric_limits<double>::infinity()), 0U);
    }

    // 排序键 (priority 降序, actId 升序)，平局完全由 actId 决定。
    TEST(AuthorityArbitration, SortKeyIsPriorityDescendingThenActIdAscending)
    {
        const std::array<AuthorityGrant, 6U> candidates{MakeTieSet()};
        std::array<AuthorityGrant, 6U> sorted{};
        ArbitrationReport report{};
        EXPECT_EQ(Arbitrate(candidates.data(), candidates.size(), sorted.data(), sorted.size(), report),
                  AuthorityError::None);
        ASSERT_EQ(report.AcceptedCount, 6U);
        EXPECT_EQ(report.RejectedCount, 0U);
        EXPECT_EQ(report.DiagnosticFlags, 0U);

        const std::array<std::uint32_t, 6U> expected{4U, 7U, 1U, 3U, 9U, 2U};
        for (std::size_t index = 0U; index < expected.size(); ++index)
        {
            EXPECT_EQ(sorted[index].ActId, expected[index]) << "位置 " << index;
        }

        for (std::size_t index = 1U; index < report.AcceptedCount; ++index)
        {
            EXPECT_FALSE(IsGrantBefore(sorted[index], sorted[index - 1U])) << "位置 " << index;
        }
    }

    // 仲裁结果与输入顺序（system 注册顺序）无关。
    TEST(AuthorityArbitration, OutputIsIndependentOfInputOrder)
    {
        const std::array<AuthorityGrant, 6U> candidates{MakeConflictSet()};
        const std::array<std::array<std::size_t, 6U>, 5U> orders{{
            {0U, 1U, 2U, 3U, 4U, 5U},
            {5U, 4U, 3U, 2U, 1U, 0U},
            {0U, 2U, 4U, 1U, 3U, 5U},
            {3U, 0U, 5U, 2U, 4U, 1U},
            {2U, 5U, 0U, 4U, 1U, 3U},
        }};

        std::array<AuthorityGrant, 6U> reference{};
        ArbitrationReport referenceReport{};
        const std::uint64_t referenceHash{ArbitrateInOrder(candidates, orders[0], reference, referenceReport)};

        ASSERT_EQ(referenceReport.AcceptedCount, 4U);
        ASSERT_EQ(referenceReport.RejectedCount, 2U);
        ASSERT_TRUE(HasConflict(referenceReport.ConflictFlags, AuthorityConflict::DuplicateLinearOwner));
        ASSERT_TRUE(HasConflict(referenceReport.ConflictFlags, AuthorityConflict::DuplicateAngularOwner));
        ASSERT_TRUE(HasConflict(referenceReport.ConflictFlags, AuthorityConflict::DuplicateBudgetOwner));
        EXPECT_FALSE(HasConflict(referenceReport.ConflictFlags, AuthorityConflict::ThrustCancelled));
        EXPECT_EQ(referenceReport.DiagnosticFlags, 0U);
        EXPECT_EQ(referenceReport.FirstError, AuthorityError::None);

        for (std::size_t order = 1U; order < orders.size(); ++order)
        {
            std::array<AuthorityGrant, 6U> sorted{};
            ArbitrationReport report{};
            const std::uint64_t hash{ArbitrateInOrder(candidates, orders[order], sorted, report)};
            EXPECT_EQ(hash, referenceHash) << "输入顺序 " << order;
            EXPECT_EQ(report.CandidateCount, referenceReport.CandidateCount);
            EXPECT_EQ(report.AcceptedCount, referenceReport.AcceptedCount);
            EXPECT_EQ(report.RejectedCount, referenceReport.RejectedCount);
            EXPECT_EQ(report.InputTouches, referenceReport.InputTouches);
            EXPECT_EQ(report.ConflictFlags, referenceReport.ConflictFlags);
            EXPECT_EQ(report.DiagnosticFlags, referenceReport.DiagnosticFlags);
            EXPECT_EQ(report.FirstError, referenceReport.FirstError);
            for (std::size_t index = 0U; index < referenceReport.AcceptedCount; ++index)
            {
                EXPECT_TRUE(SameGrant(sorted[index], reference[index])) << "输入顺序 " << order << " 位置 " << index;
            }
        }

        std::printf("ARBITRATION order-independent hash = 0x%016llX (acc=%zu rej=%zu flags=0x%X diag=0x%X)\n",
                    static_cast<unsigned long long>(referenceHash),
                    referenceReport.AcceptedCount,
                    referenceReport.RejectedCount,
                    referenceReport.ConflictFlags,
                    referenceReport.DiagnosticFlags);
    }

    // 单次遍历：候选数组只被读一遍，排序只发生在输出缓冲上。
    TEST(AuthorityArbitration, SingleTraversalAndSortedness)
    {
        std::array<AuthorityGrant, 8U> candidates{MakeGrant(5U, 3),
                                                  MakeGrant(2U, 7),
                                                  MakeGrant(9U, 1),
                                                  MakeGrant(1U, 7),
                                                  MakeGrant(6U, 3),
                                                  MakeGrant(4U, 5),
                                                  MakeGrant(8U, 2),
                                                  MakeGrant(3U, 5)};
        std::array<AuthorityGrant, 8U> sorted{};
        ArbitrationReport report{};
        EXPECT_EQ(Arbitrate(candidates.data(), candidates.size(), sorted.data(), sorted.size(), report),
                  AuthorityError::None);

        EXPECT_EQ(report.InputTouches, candidates.size());
        EXPECT_EQ(report.CandidateCount, candidates.size());
        EXPECT_EQ(report.AcceptedCount + report.RejectedCount, candidates.size());

        const std::array<std::uint32_t, 8U> expected{1U, 2U, 3U, 4U, 5U, 6U, 8U, 9U};
        ASSERT_EQ(report.AcceptedCount, expected.size());
        for (std::size_t index = 0U; index < expected.size(); ++index)
        {
            EXPECT_EQ(sorted[index].ActId, expected[index]) << "位置 " << index;
        }
        for (std::size_t index = 1U; index < report.AcceptedCount; ++index)
        {
            EXPECT_FALSE(IsGrantBefore(sorted[index], sorted[index - 1U]));
        }

        std::printf("ARBITRATION single-pass input touches = %zu / %zu\n", report.InputTouches, report.CandidateCount);
    }

    // 四种合成模式都必须显式声明；合法模式原样写入输出。
    TEST(AuthorityArbitration, AccumulateModesAreValidatedAndCarried)
    {
        std::array<AuthorityGrant, 4U> candidates{
            MakeGrant(1U, 4), MakeGrant(2U, 3), MakeGrant(3U, 2), MakeGrant(4U, 1)};
        candidates[1].Accumulate = AccumulateMode::Additive;
        candidates[2].Accumulate = AccumulateMode::Set;
        candidates[3].Accumulate = AccumulateMode::Ignore;
        std::array<AuthorityGrant, 4U> sorted{};
        ArbitrationReport report{};
        EXPECT_EQ(Arbitrate(candidates.data(), candidates.size(), sorted.data(), sorted.size(), report),
                  AuthorityError::None);
        ASSERT_EQ(report.AcceptedCount, 4U);
        EXPECT_EQ(sorted[0].Accumulate, AccumulateMode::Override);
        EXPECT_EQ(sorted[1].Accumulate, AccumulateMode::Additive);
        EXPECT_EQ(sorted[2].Accumulate, AccumulateMode::Set);
        EXPECT_EQ(sorted[3].Accumulate, AccumulateMode::Ignore);

        std::array<AuthorityGrant, 2U> invalid{MakeGrant(1U, 2), MakeGrant(2U, 1)};
        invalid[1].Accumulate = static_cast<AccumulateMode>(99U);
        ArbitrationReport invalidReport{};
        EXPECT_EQ(Arbitrate(invalid.data(), invalid.size(), sorted.data(), sorted.size(), invalidReport),
                  AuthorityError::InvalidAccumulateMode);
        EXPECT_EQ(invalidReport.AcceptedCount, 1U);
        EXPECT_EQ(invalidReport.RejectedCount, 1U);
        EXPECT_TRUE(HasConflict(invalidReport.ConflictFlags, AuthorityConflict::RejectedInvalid));
    }

    // 高优先级 act 取消低优先级的发力授权（输出中至多一个 Own）。
    TEST(AuthorityArbitration, HighPriorityCancelsLowerThrustAuthority)
    {
        std::array<AuthorityGrant, 3U> candidates{MakeGrant(1U, 10), MakeGrant(2U, 20), MakeGrant(3U, 30)};
        for (AuthorityGrant& grant : candidates)
        {
            grant.BudgetScope = OwnerBudget::Own;
        }
        std::array<AuthorityGrant, 3U> sorted{};
        ArbitrationReport report{};
        EXPECT_EQ(Arbitrate(candidates.data(), candidates.size(), sorted.data(), sorted.size(), report),
                  AuthorityError::None);
        EXPECT_EQ(report.AcceptedCount, 1U);
        EXPECT_EQ(report.RejectedCount, 2U);
        EXPECT_TRUE(HasConflict(report.ConflictFlags, AuthorityConflict::ThrustCancelled));
        EXPECT_EQ(report.FirstError, AuthorityError::None);
        ASSERT_EQ(report.AcceptedCount, 1U);
        EXPECT_EQ(sorted[0].ActId, 3U);
        EXPECT_EQ(sorted[0].Priority, 30);

        const std::array<AuthorityGrant, 3U> reversed{candidates[2], candidates[1], candidates[0]};
        std::array<AuthorityGrant, 3U> sortedReversed{};
        ArbitrationReport reversedReport{};
        EXPECT_EQ(
            Arbitrate(reversed.data(), reversed.size(), sortedReversed.data(), sortedReversed.size(), reversedReport),
            AuthorityError::None);
        EXPECT_EQ(reversedReport.AcceptedCount, 1U);
        EXPECT_EQ(reversedReport.RejectedCount, 2U);
        EXPECT_TRUE(HasConflict(reversedReport.ConflictFlags, AuthorityConflict::ThrustCancelled));
        EXPECT_TRUE(SameGrant(sorted[0], sortedReversed[0]));
    }

    // SharedAir 与 VMaxOnly 不占角色 Own 预算，不被发力撤销规则波及。
    TEST(AuthorityArbitration, SharedAirAndVMaxOnlySurviveThrustCancellation)
    {
        std::array<AuthorityGrant, 4U> candidates{
            MakeGrant(1U, 50), MakeGrant(2U, 40), MakeGrant(3U, 30), MakeGrant(4U, 20)};
        candidates[0].BudgetScope = OwnerBudget::Own;
        candidates[1].BudgetScope = OwnerBudget::SharedAir;
        candidates[2].BudgetScope = OwnerBudget::VMaxOnly;
        candidates[2].BudgetPRaw = 0;
        candidates[3].BudgetScope = OwnerBudget::Own;
        std::array<AuthorityGrant, 4U> sorted{};
        ArbitrationReport report{};
        EXPECT_EQ(Arbitrate(candidates.data(), candidates.size(), sorted.data(), sorted.size(), report),
                  AuthorityError::None);
        EXPECT_EQ(report.AcceptedCount, 3U);
        EXPECT_EQ(report.RejectedCount, 1U);
        EXPECT_TRUE(HasConflict(report.ConflictFlags, AuthorityConflict::ThrustCancelled));
        const std::array<std::uint32_t, 3U> expected{1U, 2U, 3U};
        for (std::size_t index = 0U; index < expected.size(); ++index)
        {
            EXPECT_EQ(sorted[index].ActId, expected[index]) << "位置 " << index;
        }

        candidates[3].BudgetScope = OwnerBudget::SharedAir;
        ArbitrationReport sharedReport{};
        EXPECT_EQ(Arbitrate(candidates.data(), candidates.size(), sorted.data(), sorted.size(), sharedReport),
                  AuthorityError::None);
        EXPECT_EQ(sharedReport.AcceptedCount, 4U);
        EXPECT_EQ(sharedReport.RejectedCount, 0U);
        EXPECT_FALSE(HasConflict(sharedReport.ConflictFlags, AuthorityConflict::ThrustCancelled));
    }

    // 同一 actId 出现两次：保留 (priority 降序, 规范字节序) 更前者，并置冲突标志，不静默丢弃。
    TEST(AuthorityArbitration, DuplicateActIdIsResolvedDeterministically)
    {
        std::array<AuthorityGrant, 2U> candidates{MakeGrant(4U, 10), MakeGrant(4U, 20)};
        candidates[0].VMaxRaw = 65536;
        candidates[1].VMaxRaw = 131072;
        std::array<AuthorityGrant, 2U> sorted{};
        ArbitrationReport report{};
        EXPECT_EQ(Arbitrate(candidates.data(), candidates.size(), sorted.data(), sorted.size(), report),
                  AuthorityError::None);
        EXPECT_EQ(report.AcceptedCount, 1U);
        EXPECT_EQ(report.RejectedCount, 1U);
        EXPECT_TRUE(HasConflict(report.ConflictFlags, AuthorityConflict::DuplicateActId));
        EXPECT_EQ(report.FirstError, AuthorityError::None);
        ASSERT_EQ(report.AcceptedCount, 1U);
        EXPECT_EQ(sorted[0].ActId, 4U);
        EXPECT_EQ(sorted[0].Priority, 20);
        EXPECT_EQ(sorted[0].VMaxRaw, 131072);

        std::array<AuthorityGrant, 2U> reversed{candidates[1], candidates[0]};
        std::array<AuthorityGrant, 2U> sortedReversed{};
        ArbitrationReport reversedReport{};
        EXPECT_EQ(
            Arbitrate(reversed.data(), reversed.size(), sortedReversed.data(), sortedReversed.size(), reversedReport),
            AuthorityError::None);
        EXPECT_TRUE(SameGrant(sorted[0], sortedReversed[0]));
        EXPECT_EQ(reversedReport.RejectedCount, report.RejectedCount);
    }

    // 两个不同 actId 的 grant 抢同一线动量归属（且都是 Own 预算）：保留规范序更前者。
    TEST(AuthorityArbitration, ConflictingLinearOwnerKeepsCanonicalWinner)
    {
        std::array<AuthorityGrant, 2U> candidates{MakeGrant(1U, 5), MakeGrant(2U, 9)};
        candidates[0].LinearOwner = OwnerKind::Player;
        candidates[0].BudgetScope = OwnerBudget::Own;
        candidates[1].LinearOwner = OwnerKind::Player;
        candidates[1].BudgetScope = OwnerBudget::Own;
        std::array<AuthorityGrant, 2U> sorted{};
        ArbitrationReport report{};
        EXPECT_EQ(Arbitrate(candidates.data(), candidates.size(), sorted.data(), sorted.size(), report),
                  AuthorityError::None);
        EXPECT_EQ(report.AcceptedCount, 1U);
        EXPECT_EQ(report.RejectedCount, 1U);
        EXPECT_TRUE(HasConflict(report.ConflictFlags, AuthorityConflict::DuplicateLinearOwner));
        EXPECT_TRUE(HasConflict(report.ConflictFlags, AuthorityConflict::DuplicateBudgetOwner));
        EXPECT_EQ(report.FirstError, AuthorityError::None);
        ASSERT_EQ(report.AcceptedCount, 1U);
        EXPECT_EQ(sorted[0].ActId, 2U);
        EXPECT_EQ(sorted[0].Priority, 9);
    }

    TEST(AuthorityArbitration, InvalidCandidatesAreRejectedNotDropped)
    {
        std::array<AuthorityGrant, 5U> candidates{
            MakeGrant(1U, 10), MakeGrant(2U, 9), MakeGrant(3U, 8), MakeGrant(4U, 7), MakeGrant(5U, 6)};
        candidates[1].BudgetScope = OwnerBudget::Own;
        candidates[1].BudgetPRaw = 0;  // Own 预算必须为正
        candidates[2].LinearOwner = static_cast<OwnerKind>(99U);
        candidates[3].VMaxRaw = -1;
        candidates[4].BudgetScope = static_cast<OwnerBudget>(99U);
        std::array<AuthorityGrant, 5U> sorted{};
        ArbitrationReport report{};
        const AuthorityError error{
            Arbitrate(candidates.data(), candidates.size(), sorted.data(), sorted.size(), report)};
        EXPECT_EQ(error, AuthorityError::InvalidBudget);
        EXPECT_EQ(report.AcceptedCount, 1U);
        EXPECT_EQ(report.RejectedCount, 4U);
        EXPECT_EQ(report.AcceptedCount + report.RejectedCount, candidates.size());
        EXPECT_TRUE(HasConflict(report.ConflictFlags, AuthorityConflict::RejectedInvalid));
        // FirstError 取规范序最前的校验剔除项：priority 9 那条（InvalidBudget）。
        EXPECT_EQ(report.FirstError, AuthorityError::InvalidBudget);
        EXPECT_EQ(sorted[0].ActId, 1U);
    }

    // priority 是完整 int32，极端值不报错，只置推荐档位诊断位并照常排序。
    TEST(AuthorityArbitration, ExtremePriorityIsFlaggedNotRejected)
    {
        std::array<AuthorityGrant, 2U> candidates{MakeGrant(1U, std::numeric_limits<std::int32_t>::lowest()),
                                                  MakeGrant(2U, std::numeric_limits<std::int32_t>::max())};
        std::array<AuthorityGrant, 2U> sorted{};
        ArbitrationReport report{};
        EXPECT_EQ(Arbitrate(candidates.data(), candidates.size(), sorted.data(), sorted.size(), report),
                  AuthorityError::None);
        EXPECT_EQ(report.AcceptedCount, 2U);
        EXPECT_EQ(report.RejectedCount, 0U);
        EXPECT_TRUE(HasDiagnostic(report.DiagnosticFlags, AuthorityDiagnostic::PriorityOutOfBand));
        EXPECT_EQ(report.FirstError, AuthorityError::None);
        ASSERT_EQ(report.AcceptedCount, 2U);
        EXPECT_EQ(sorted[0].ActId, 2U);
        EXPECT_EQ(sorted[1].ActId, 1U);

        AuthorityGrant extreme{MakeGrant(1U, std::numeric_limits<std::int32_t>::max())};
        EXPECT_EQ(ValidateGrant(extreme), AuthorityError::None);
    }

    TEST(AuthorityArbitration, CountAndBufferLimitsAreReported)
    {
        std::array<AuthorityGrant, 4U> candidates{
            MakeGrant(1U, 4), MakeGrant(2U, 3), MakeGrant(3U, 2), MakeGrant(4U, 1)};
        std::array<AuthorityGrant, 4U> sorted{};
        ArbitrationReport report{};

        EXPECT_EQ(Arbitrate(nullptr, 4U, sorted.data(), sorted.size(), report), AuthorityError::NullInput);
        EXPECT_EQ(Arbitrate(candidates.data(), 4U, nullptr, 0U, report), AuthorityError::BufferTooSmall);
        EXPECT_EQ(Arbitrate(candidates.data(), 4U, sorted.data(), 2U, report), AuthorityError::BufferTooSmall);
        EXPECT_EQ(Arbitrate(candidates.data(), MaxArbitrationCandidates + 1U, sorted.data(), sorted.size(), report),
                  AuthorityError::CountOverflow);

        EXPECT_EQ(Arbitrate(nullptr, 0U, nullptr, 0U, report), AuthorityError::None);
        EXPECT_EQ(report.CandidateCount, 0U);
        EXPECT_EQ(report.AcceptedCount, 0U);
        EXPECT_EQ(report.RejectedCount, 0U);
        EXPECT_EQ(report.InputTouches, 0U);
        EXPECT_EQ(report.ConflictFlags, 0U);
        EXPECT_EQ(report.DiagnosticFlags, 0U);
        EXPECT_EQ(report.FirstError, AuthorityError::None);
    }

    TEST(AuthorityArbitration, ArbitrationIsReplayableByHash)
    {
        const std::array<AuthorityGrant, 6U> candidates{MakeConflictSet()};
        const std::array<std::size_t, 6U> order{2U, 0U, 5U, 1U, 3U, 4U};
        std::array<AuthorityGrant, 6U> first{};
        std::array<AuthorityGrant, 6U> second{};
        ArbitrationReport firstReport{};
        ArbitrationReport secondReport{};
        const std::uint64_t firstHash{ArbitrateInOrder(candidates, order, first, firstReport)};
        const std::uint64_t secondHash{ArbitrateInOrder(candidates, order, second, secondReport)};
        EXPECT_EQ(firstHash, secondHash);
        EXPECT_EQ(firstReport.AcceptedCount, secondReport.AcceptedCount);
        EXPECT_EQ(firstReport.ConflictFlags, secondReport.ConflictFlags);
        for (std::size_t index = 0U; index < firstReport.AcceptedCount; ++index)
        {
            EXPECT_TRUE(SameGrant(first[index], second[index]));
        }
        std::printf("ARBITRATION replay hash = 0x%016llX\n", static_cast<unsigned long long>(firstHash));
    }

    TEST(AuthorityRules, LinearOwnershipUniqueness)
    {
        std::array<AuthorityGrant, 2U> distinct{MakeGrant(1U, 0), MakeGrant(2U, 0)};
        EXPECT_EQ(ValidateLinearOwnership(distinct.data(), distinct.size()), AuthorityError::None);

        std::array<AuthorityGrant, 2U> noneOwners{MakeGrant(1U, 0), MakeGrant(2U, 0)};
        noneOwners[0].LinearOwner = OwnerKind::None;
        noneOwners[1].LinearOwner = OwnerKind::None;
        EXPECT_EQ(ValidateLinearOwnership(noneOwners.data(), noneOwners.size()), AuthorityError::None);

        std::array<AuthorityGrant, 2U> sharedPlayer{MakeGrant(1U, 0), MakeGrant(2U, 0)};
        sharedPlayer[0].LinearOwner = OwnerKind::Player;
        sharedPlayer[1].LinearOwner = OwnerKind::Player;
        EXPECT_EQ(ValidateLinearOwnership(sharedPlayer.data(), sharedPlayer.size()),
                  AuthorityError::DuplicateLinearOwner);

        std::array<AuthorityGrant, 2U> sharedAct{MakeGrant(4U, 0), MakeGrant(4U, 1)};
        EXPECT_EQ(ValidateLinearOwnership(sharedAct.data(), sharedAct.size()), AuthorityError::DuplicateLinearOwner);

        std::array<AuthorityGrant, 1U> badKind{MakeGrant(1U, 0)};
        badKind[0].LinearOwner = static_cast<OwnerKind>(200U);
        EXPECT_EQ(ValidateLinearOwnership(badKind.data(), badKind.size()), AuthorityError::InvalidOwnerKind);

        std::array<AuthorityGrant, 1U> zeroAct{MakeGrant(1U, 0)};
        zeroAct[0].ActId = 0U;
        EXPECT_EQ(ValidateLinearOwnership(zeroAct.data(), zeroAct.size()), AuthorityError::InvalidActId);
        EXPECT_TRUE(IsSameOwner(OwnerKind::AI, 1U, OwnerKind::AI, 2U));
        EXPECT_FALSE(IsSameOwner(OwnerKind::None, 1U, OwnerKind::None, 1U));
        EXPECT_FALSE(IsSameOwner(OwnerKind::ActId, 1U, OwnerKind::ActId, 2U));
    }

    TEST(AuthorityRules, AngularOwnershipUniqueness)
    {
        std::array<AuthorityGrant, 2U> distinct{MakeGrant(1U, 0), MakeGrant(2U, 0)};
        distinct[0].AngularOwner = OwnerKind::ActId;
        distinct[1].AngularOwner = OwnerKind::ActId;
        EXPECT_EQ(ValidateAngularOwnership(distinct.data(), distinct.size()), AuthorityError::None);

        std::array<AuthorityGrant, 2U> sharedAct{MakeGrant(4U, 0), MakeGrant(4U, 1)};
        sharedAct[0].AngularOwner = OwnerKind::ActId;
        sharedAct[1].AngularOwner = OwnerKind::ActId;
        EXPECT_EQ(ValidateAngularOwnership(sharedAct.data(), sharedAct.size()), AuthorityError::DuplicateAngularOwner);

        std::array<AuthorityGrant, 2U> sharedExternal{MakeGrant(1U, 0), MakeGrant(2U, 0)};
        sharedExternal[0].AngularOwner = OwnerKind::External;
        sharedExternal[1].AngularOwner = OwnerKind::External;
        EXPECT_EQ(ValidateAngularOwnership(sharedExternal.data(), sharedExternal.size()),
                  AuthorityError::DuplicateAngularOwner);

        std::array<AuthorityGrant, 1U> badKind{MakeGrant(1U, 0)};
        badKind[0].AngularOwner = OwnerKind::Count;
        EXPECT_EQ(ValidateAngularOwnership(badKind.data(), badKind.size()), AuthorityError::InvalidOwnerKind);
    }

    TEST(AuthorityRules, BudgetOwnershipUniqueness)
    {
        std::array<AuthorityGrant, 2U> distinctOwn{MakeGrant(1U, 0), MakeGrant(2U, 0)};
        distinctOwn[0].BudgetScope = OwnerBudget::Own;
        distinctOwn[1].BudgetScope = OwnerBudget::Own;
        EXPECT_EQ(ValidateBudgetOwnership(distinctOwn.data(), distinctOwn.size()), AuthorityError::None);

        std::array<AuthorityGrant, 2U> sharedOwn{MakeGrant(1U, 0), MakeGrant(2U, 0)};
        sharedOwn[0].LinearOwner = OwnerKind::Player;
        sharedOwn[0].BudgetScope = OwnerBudget::Own;
        sharedOwn[1].LinearOwner = OwnerKind::Player;
        sharedOwn[1].BudgetScope = OwnerBudget::Own;
        EXPECT_EQ(ValidateBudgetOwnership(sharedOwn.data(), sharedOwn.size()), AuthorityError::DuplicateBudgetOwner);

        std::array<AuthorityGrant, 2U> sharedAir{MakeGrant(1U, 0), MakeGrant(2U, 0)};
        sharedAir[0].LinearOwner = OwnerKind::Player;
        sharedAir[1].LinearOwner = OwnerKind::Player;
        EXPECT_EQ(ValidateBudgetOwnership(sharedAir.data(), sharedAir.size()), AuthorityError::None);

        std::array<AuthorityGrant, 1U> ownZero{MakeGrant(1U, 0)};
        ownZero[0].BudgetScope = OwnerBudget::Own;
        ownZero[0].BudgetPRaw = 0;
        EXPECT_EQ(ValidateBudgetOwnership(ownZero.data(), ownZero.size()), AuthorityError::InvalidBudget);

        std::array<AuthorityGrant, 1U> vMaxOnly{MakeGrant(1U, 0)};
        vMaxOnly[0].BudgetScope = OwnerBudget::VMaxOnly;
        vMaxOnly[0].BudgetPRaw = 0;
        EXPECT_EQ(ValidateBudgetOwnership(vMaxOnly.data(), vMaxOnly.size()), AuthorityError::None);
        vMaxOnly[0].BudgetPRaw = 1024;
        EXPECT_EQ(ValidateBudgetOwnership(vMaxOnly.data(), vMaxOnly.size()), AuthorityError::InvalidBudget);

        std::array<AuthorityGrant, 1U> noBudget{MakeGrant(1U, 0)};
        noBudget[0].BudgetScope = OwnerBudget::None;
        noBudget[0].BudgetPRaw = 0;
        EXPECT_EQ(ValidateBudgetOwnership(noBudget.data(), noBudget.size()), AuthorityError::None);
        noBudget[0].BudgetPRaw = 1;
        EXPECT_EQ(ValidateBudgetOwnership(noBudget.data(), noBudget.size()), AuthorityError::InvalidBudget);

        std::array<AuthorityGrant, 1U> badScope{MakeGrant(1U, 0)};
        badScope[0].BudgetScope = static_cast<OwnerBudget>(200U);
        EXPECT_EQ(ValidateBudgetOwnership(badScope.data(), badScope.size()), AuthorityError::InvalidBudgetScope);
    }

    TEST(AuthorityRules, GateMatchesContactAndPhase)
    {
        AuthorityGrant grant{MakeGrant(1U, 0)};
        grant.Gate = GateKind::Respect;
        grant.GateMask = ToContactGateBit(ContactKind::FootToe) | ToContactGateBit(ContactKind::Anchor);
        grant.PhaseMask = ToPhaseBit(TimelinePhase::Impulse);
        bool open{false};

        EXPECT_EQ(EvaluateGate(grant, ContactKind::FootToe, TimelinePhase::Impulse, open), AuthorityError::None);
        EXPECT_TRUE(open);
        EXPECT_EQ(EvaluateGate(grant, ContactKind::Anchor, TimelinePhase::Impulse, open), AuthorityError::None);
        EXPECT_TRUE(open);
        EXPECT_EQ(EvaluateGate(grant, ContactKind::FootToe, TimelinePhase::Windup, open), AuthorityError::None);
        EXPECT_FALSE(open);
        EXPECT_EQ(EvaluateGate(grant, ContactKind::Hand, TimelinePhase::Impulse, open), AuthorityError::None);
        EXPECT_FALSE(open);

        // PhaseMask 为 0 表示不限相位。
        grant.PhaseMask = 0U;
        EXPECT_EQ(EvaluateGate(grant, ContactKind::FootToe, TimelinePhase::Recovery, open), AuthorityError::None);
        EXPECT_TRUE(open);

        // Always 旁路两个掩码：接触不在掩码里、相位也不在掩码里，仍然恒开。
        grant.Gate = GateKind::Always;
        grant.GateMask = 0U;
        grant.PhaseMask = ToPhaseBit(TimelinePhase::Windup);
        EXPECT_EQ(EvaluateGate(grant, ContactKind::Hand, TimelinePhase::Recovery, open), AuthorityError::None);
        EXPECT_TRUE(open);

        EXPECT_EQ(EvaluateGate(grant, ContactKind::FootToe, static_cast<TimelinePhase>(TimelinePhase::Count), open),
                  AuthorityError::InvalidTimelinePhase);
        EXPECT_FALSE(open);
        EXPECT_EQ(EvaluateGate(grant, static_cast<ContactKind>(ContactKindCount), TimelinePhase::Windup, open),
                  AuthorityError::InvalidContactKind);

        grant.Gate = GateKind::Respect;
        grant.GateMask = 0U;
        EXPECT_EQ(ValidateGate(grant), AuthorityError::InvalidContactGate);
        // vNext Stage 0.5：GateMask 的 [10..13] 位现在是 ChannelRole 角色域（合法）；
        // 保留位是 [10 + ChannelRoleCount .. 15] = [14..15]。用例改为验证**保留位**被拒绝。
        grant.GateMask = static_cast<std::uint16_t>(1U) << (ContactKindCount + Contacts::ChannelRoleCount);
        EXPECT_EQ(ValidateGate(grant), AuthorityError::InvalidContactGate);
        // 角色域本身合法：只置角色位、不置 kind 位也通过结构校验（判定另见下一条用例）。
        grant.GateMask = Contacts::WithChannelRoleMask(0U, static_cast<std::uint8_t>(Contacts::ChannelRole::Ground));
        EXPECT_EQ(ValidateGate(grant), AuthorityError::None);
        grant.Gate = GateKind::Always;
        grant.PhaseMask = static_cast<std::uint8_t>(1U) << Locomotion::PhaseBitCount;
        EXPECT_EQ(ValidateGate(grant), AuthorityError::InvalidPhaseMask);
        grant.PhaseMask = 0U;
        grant.Gate = static_cast<GateKind>(9U);
        EXPECT_EQ(ValidateGate(grant), AuthorityError::InvalidGateKind);
    }

    TEST(AuthorityRules, ChannelRoleMappingIsBackwardCompatible)
    {
        // 角色域为 0（全部既有配置）时，IsChannelGatedOpen 必须与"只看 kind 域"逐位等价。
        const std::uint16_t masks[]{
            Contacts::KindMaskField,
            0U,
            1U,
            static_cast<std::uint16_t>(ToContactGateBit(ContactKind::FootToe) | ToContactGateBit(ContactKind::Water)),
            static_cast<std::uint16_t>(0x0155U),
        };
        for (std::uint32_t index = 0U; index < ContactKindCount; ++index)
        {
            const ContactKind kind{static_cast<ContactKind>(index)};
            const std::uint8_t role{Contacts::ContactKindToChannelRole(kind)};
            EXPECT_NE(role, 0U) << "kind=" << index;  // 每个 kind 都有角色
            EXPECT_EQ(role & static_cast<std::uint8_t>(~((1U << Contacts::ChannelRoleCount) - 1U)), 0U)
                << "kind=" << index;  // 角色位不越域
            for (const std::uint16_t mask : masks)
            {
                const bool legacy{(mask & ToContactGateBit(kind)) != 0U};
                EXPECT_EQ(IsChannelGatedOpen(mask, kind, role), legacy) << "kind=" << index << " mask=" << mask;
            }
        }
    }

    TEST(AuthorityRules, ChannelRoleFieldFiltersByRoleClass)
    {
        // kind 位同时给了脚与水；角色域只给 Ground ⇒ 脚开、水关（尽管水的 kind 位是开的）。
        const std::uint16_t kindBits{
            static_cast<std::uint16_t>(ToContactGateBit(ContactKind::FootToe) | ToContactGateBit(ContactKind::Water))};
        const std::uint16_t groundOnly{
            Contacts::WithChannelRoleMask(kindBits, static_cast<std::uint8_t>(Contacts::ChannelRole::Ground))};
        EXPECT_EQ(Contacts::ChannelRoleMaskOf(groundOnly), static_cast<std::uint8_t>(Contacts::ChannelRole::Ground));
        EXPECT_EQ(Contacts::KindMaskOf(groundOnly), kindBits);
        EXPECT_TRUE(IsChannelGatedOpen(
            groundOnly, ContactKind::FootToe, Contacts::ContactKindToChannelRole(ContactKind::FootToe)));
        EXPECT_FALSE(
            IsChannelGatedOpen(groundOnly, ContactKind::Water, Contacts::ContactKindToChannelRole(ContactKind::Water)));

        AuthorityGrant grant{MakeGrant(1U, 0)};
        grant.Gate = GateKind::Respect;
        grant.GateMask = groundOnly;
        bool open{true};
        EXPECT_EQ(EvaluateGate(grant, ContactKind::FootToe, TimelinePhase::Impulse, open), AuthorityError::None);
        EXPECT_TRUE(open);
        EXPECT_EQ(EvaluateGate(grant, ContactKind::Water, TimelinePhase::Impulse, open), AuthorityError::None);
        EXPECT_FALSE(open);

        // InRoleMask **声明通道的角色**（覆盖 ContactKind 的默认映射），但它不能放宽授权的角色域。
        // 这里宿主显式声明"这个通道承重"：kind 是 Water（默认 Touch），仍能通过只允许 Ground 的门。
        EXPECT_EQ(EvaluateGate(grant,
                               ContactKind::Water,
                               TimelinePhase::Impulse,
                               open,
                               static_cast<std::uint8_t>(Contacts::ChannelRole::Ground)),
                  AuthorityError::None);
        EXPECT_TRUE(open);

        // 反向：把脚声明成 Touch，则被只允许 Ground 的门挡住——声明只能收窄到"授权允许的角色"。
        EXPECT_EQ(EvaluateGate(grant,
                               ContactKind::FootToe,
                               TimelinePhase::Impulse,
                               open,
                               static_cast<std::uint8_t>(Contacts::ChannelRole::Touch)),
                  AuthorityError::None);
        EXPECT_FALSE(open);

        // 角色域为 0（不限角色）时，InRoleMask 怎么声明都开——既有配置逐位等价。
        grant.GateMask = kindBits;
        EXPECT_EQ(EvaluateGate(grant,
                               ContactKind::Water,
                               TimelinePhase::Impulse,
                               open,
                               static_cast<std::uint8_t>(Contacts::ChannelRole::Touch)),
                  AuthorityError::None);
        EXPECT_TRUE(open);
    }

    TEST(AuthorityRules, MorphologyNeutralChannelSetNeedsNoNewContactKind)
    {
        // 形态中立性（S13）：门控语法不随通道数量增长——角色域宽度恒为 ChannelRoleCount = 4，
        // 通道**身份**由 ProbeIndex 承担（容量 = MaxProbesPerActor），与 ContactKindCount 无关。
        static_assert(Contacts::KindMaskField == 0x03FFU, "kind 域必须是低 10 位");
        static_assert(Contacts::ChannelRoleMaskField == 0x3C00U, "角色域必须是第 10..13 位");
        static_assert(Contacts::GateMaskReservedField == 0xC000U, "保留位必须是第 14..15 位");
        EXPECT_EQ(Contacts::ChannelRoleCount, 4U);
        EXPECT_EQ(Contacts::ChannelRoleMaskShift, static_cast<std::uint32_t>(ContactKindCount));

        // "所有角色都允许"的配置对任何 kind 都开——包括未来新增的角色语义。
        const std::uint16_t allRoles{Contacts::WithChannelRoleMask(
            Contacts::KindMaskField, static_cast<std::uint8_t>((1U << Contacts::ChannelRoleCount) - 1U))};
        EXPECT_EQ(Contacts::ChannelRoleMaskOf(allRoles), 0x0FU);
        for (std::uint32_t index = 0U; index < ContactKindCount; ++index)
        {
            const ContactKind kind{static_cast<ContactKind>(index)};
            EXPECT_TRUE(IsChannelGatedOpen(allRoles, kind, Contacts::ContactKindToChannelRole(kind)));
        }
        EXPECT_FALSE(
            IsChannelGatedOpen(Contacts::WithChannelRoleMask(Contacts::KindMaskField,
                                                             static_cast<std::uint8_t>(Contacts::ChannelRole::Grip)),
                               ContactKind::Water,
                               Contacts::ContactKindToChannelRole(ContactKind::Water)));
    }

    TEST(AuthorityRules, GrantValidationRejectsIllegalFields)
    {
        AuthorityGrant grant{MakeGrant(1U, 0)};
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::None);

        grant.ActId = 0U;
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::InvalidActId);
        grant.ActId = 1U;

        grant.LinearOwner = static_cast<OwnerKind>(255U);
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::InvalidOwnerKind);
        grant.LinearOwner = OwnerKind::ActId;

        grant.Accumulate = static_cast<AccumulateMode>(9U);
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::InvalidAccumulateMode);
        grant.Accumulate = AccumulateMode::Override;

        grant.Gate = static_cast<GateKind>(9U);
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::InvalidGateKind);
        grant.Gate = GateKind::Always;

        grant.BudgetScope = static_cast<OwnerBudget>(9U);
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::InvalidBudgetScope);

        grant.BudgetScope = OwnerBudget::Own;
        grant.BudgetPRaw = 0;
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::InvalidBudget);
        grant.BudgetPRaw = 1024;
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::None);

        grant.BudgetScope = OwnerBudget::VMaxOnly;
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::InvalidBudget);
        grant.BudgetPRaw = 0;
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::None);
        grant.BudgetScope = OwnerBudget::SharedAir;
        grant.BudgetPRaw = 1024;

        grant.VMaxRaw = -1;
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::InvalidSpeedLimit);
        grant.VMaxRaw = 65536;

        grant.Flags = WithAuthorityFlag(grant.Flags, AuthorityFlag::HasTimeline);
        grant.Timeline = LocomotionTimeline{};
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::InvalidTimeline);
        grant.Timeline.ImpulseRaw = QuantizeTimelineRaw(0.1);
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::None);
        EXPECT_TRUE(Locomotion::HasAuthorityFlag(grant.Flags, AuthorityFlag::HasTimeline));

        // priority 是完整 int32：极端值也不报错（只由 Arbitrate 置推荐档位诊断位）。
        grant.Priority = std::numeric_limits<std::int32_t>::lowest();
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::None);
        grant.Priority = std::numeric_limits<std::int32_t>::max();
        EXPECT_EQ(ValidateGrant(grant), AuthorityError::None);
    }

    TEST(AuthorityRules, EmptyAndSingleBatchesAreValid)
    {
        const std::array<AuthorityGrant, 1U> single{MakeGrant(3U, 2)};
        std::array<AuthorityGrant, 1U> sorted{};
        ArbitrationReport report{};
        EXPECT_EQ(Arbitrate(single.data(), single.size(), sorted.data(), sorted.size(), report), AuthorityError::None);
        EXPECT_EQ(report.AcceptedCount, 1U);
        EXPECT_EQ(report.RejectedCount, 0U);
        EXPECT_EQ(report.InputTouches, 1U);
        EXPECT_EQ(report.FirstError, AuthorityError::None);
        EXPECT_TRUE(SameGrant(sorted[0], single[0]));

        EXPECT_EQ(ValidateLinearOwnership(nullptr, 0U), AuthorityError::None);
        EXPECT_EQ(ValidateAngularOwnership(nullptr, 0U), AuthorityError::None);
        EXPECT_EQ(ValidateBudgetOwnership(nullptr, 0U), AuthorityError::None);
        EXPECT_EQ(ValidateLinearOwnership(nullptr, 1U), AuthorityError::NullInput);

        std::array<AuthorityGrant, 1U> empty{};
        empty[0] = MakeGrant(1U, 0);
        EXPECT_EQ(ValidateLinearOwnership(empty.data(), MaxArbitrationCandidates + 1U), AuthorityError::CountOverflow);
    }
}  // namespace Cbl::Tests
