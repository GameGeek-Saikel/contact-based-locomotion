// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PodPaddingTest.cpp
 * @brief POD 布局守卫：同一内容的两个实例必须在垃圾背景下逐位相同（无隐式填充）。
 *
 * 构造用聚合初始化 T{}：T() 值初始化会先清零，掩盖隐式填充。
 * 确需允许隐式填充的类型必须在调用处加 "// CBL-ALLOW: <类型> <理由>"，当前无豁免。
 */

#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Abi/CblAbi.h>
#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Contacts/Types.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Contacts/Peer.h>
#include <Cbl/Core/Contacts/Slide.h>
#include <Cbl/Core/Contacts/Support.h>

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <new>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace
    {
        /** 故意带隐式填充（偏移 1-3）的对照类型，用于证明守卫在本编译器上确实灵敏。 */
        struct DeliberatelyPadded
        {
            std::uint8_t A{0U};

            /** 其宽度使对象在偏移 1-3 处出现隐式填充。 */
            std::uint32_t B{0U};
        };

        /**
         * @brief 在垃圾背景上构造同一内容的两个实例，返回首个差异字节偏移。
         *
         * @tparam T 待检查的 POD 类型；必须是聚合且可平凡复制。
         * @return 首个差异字节偏移；逐位相同时返回 @c sizeof(T)。
         */
        template<class T> [[nodiscard]] std::size_t FirstDifferingByte() noexcept
        {
            alignas(T) unsigned char left[sizeof(T)];
            alignas(T) unsigned char right[sizeof(T)];
            std::memset(left, 0xCD, sizeof(T));
            std::memset(right, 0xAB, sizeof(T));
            ::new (static_cast<void*>(left)) T{};
            ::new (static_cast<void*>(right)) T{};

            for (std::size_t index = 0U; index < sizeof(T); ++index)
            {
                if (left[index] != right[index])
                {
                    return index;
                }
            }
            return sizeof(T);
        }

        /**
         * @brief 断言 @p T 在垃圾背景下逐位相同（无隐式填充）。
         *
         * @tparam T 待检查的 POD 类型；必须是聚合且可平凡复制。
         */
        template<class T> void ExpectNoImplicitPadding(const char* InTypeName)
        {
            const std::size_t firstDifference{FirstDifferingByte<T>()};
            EXPECT_EQ(firstDifference, sizeof(T))
                << InTypeName << "：垃圾背景下的首个差异字节偏移 = " << firstDifference << "（sizeof = " << sizeof(T)
                << "），说明该偏移落在未被显式 Reserved 吸收的隐式填充上";
        }
    }  // namespace

    TEST(PodPadding, SlideCore)
    {
        // 负向对照：故意带填充的局部类型必须被检出，否则守卫在本编译器上会空转。
        // 不能对负向类型用 T{}：GCC 15 起聚合值初始化会清零填充，守卫就测不到填充。
        // 这里用默认初始化再逐字段赋值，保留垃圾背景中的填充字节。
        alignas(DeliberatelyPadded) unsigned char left[sizeof(DeliberatelyPadded)];
        alignas(DeliberatelyPadded) unsigned char right[sizeof(DeliberatelyPadded)];
        std::memset(left, 0xCD, sizeof(DeliberatelyPadded));
        std::memset(right, 0xAB, sizeof(DeliberatelyPadded));
        auto* leftPadded{::new (static_cast<void*>(left)) DeliberatelyPadded};
        auto* rightPadded{::new (static_cast<void*>(right)) DeliberatelyPadded};
        leftPadded->A = 0U;
        leftPadded->B = 0U;
        rightPadded->A = 0U;
        rightPadded->B = 0U;
        EXPECT_NE(std::memcmp(left, right, sizeof(DeliberatelyPadded)), 0)
            << "本编译器在本判据下也测不到隐式填充，需要改用其它判据";

        ExpectNoImplicitPadding<Contacts::SlideCommand>("SlideCommand");
        ExpectNoImplicitPadding<Contacts::SweepHit>("SweepHit");
        ExpectNoImplicitPadding<Contacts::SlideConfig>("SlideConfig");
        ExpectNoImplicitPadding<Contacts::SlideState>("SlideState");
        ExpectNoImplicitPadding<Contacts::SlideResult>("SlideResult");
    }

    TEST(PodPadding, SlideLedger)
    {
        ExpectNoImplicitPadding<Contacts::SlideLedgerEntry>("SlideLedgerEntry");
        ExpectNoImplicitPadding<Contacts::DisplacementLedger>("DisplacementLedger");
    }

    TEST(PodPadding, Teleport)
    {
        ExpectNoImplicitPadding<Contacts::TeleportEvent>("TeleportEvent");
        ExpectNoImplicitPadding<Contacts::TeleportResult>("TeleportResult");
    }

    TEST(PodPadding, ContactTypes)
    {
        // 快照头部靠显式 Reserved 词补齐：重排后的字段之间不允许留下隐式空洞。
        ExpectNoImplicitPadding<Contacts::CollisionSnapshot>("CollisionSnapshot");
        ExpectNoImplicitPadding<Contacts::SupportFrame>("SupportFrame");
        ExpectNoImplicitPadding<Contacts::TractionBasis>("TractionBasis");
        ExpectNoImplicitPadding<Contacts::ContactHot>("ContactHot");
        ExpectNoImplicitPadding<Contacts::ContactCold>("ContactCold");
        ExpectNoImplicitPadding<Contacts::ContactKey>("ContactKey");
        ExpectNoImplicitPadding<Contacts::ActorContactIndex>("ActorContactIndex");
        ExpectNoImplicitPadding<Contacts::SnapshotCapacity>("SnapshotCapacity");
    }

    TEST(PodPadding, AuthorityTypes)
    {
        ExpectNoImplicitPadding<Locomotion::AuthorityGrant>("AuthorityGrant");
        ExpectNoImplicitPadding<Locomotion::LocomotionTimeline>("LocomotionTimeline");
    }

    TEST(PodPadding, ContactBudgetTypes)
    {
        ExpectNoImplicitPadding<Contacts::BudgetPoint>("BudgetPoint");
        ExpectNoImplicitPadding<Contacts::TractionAccount>("TractionAccount");
        ExpectNoImplicitPadding<Contacts::ContactBudget>("ContactBudget");
        ExpectNoImplicitPadding<Contacts::ContactBudgetConfig>("ContactBudgetConfig");
    }

    TEST(PodPadding, ImpulseSolveTypes)
    {
        ExpectNoImplicitPadding<Contacts::ThrustLimit>("ThrustLimit");
        ExpectNoImplicitPadding<Contacts::ContactSolveConfig>("ContactSolveConfig");
        ExpectNoImplicitPadding<Contacts::ContactWrench>("ContactWrench");
        ExpectNoImplicitPadding<Contacts::ContactLedger>("ContactLedger");
        ExpectNoImplicitPadding<Contacts::ContactSolveInput>("ContactSolveInput");
        ExpectNoImplicitPadding<Contacts::ContactSolveResult>("ContactSolveResult");
    }

    TEST(PodPadding, PeerCouplingTypes)
    {
        ExpectNoImplicitPadding<Contacts::PeerBodyState>("PeerBodyState");
        ExpectNoImplicitPadding<Contacts::PeerEdge>("PeerEdge");
        ExpectNoImplicitPadding<Contacts::PeerCouplingInput>("PeerCouplingInput");
        ExpectNoImplicitPadding<Contacts::PeerEdgeCorrection>("PeerEdgeCorrection");
        ExpectNoImplicitPadding<Contacts::PeerBodyCorrection>("PeerBodyCorrection");
        ExpectNoImplicitPadding<Contacts::PeerCouplingResult>("PeerCouplingResult");
    }

    TEST(PodPadding, AbiTypes)
    {
        ExpectNoImplicitPadding<CblCanonicalState>("CblCanonicalState");
        ExpectNoImplicitPadding<CblVelocityVector>("CblVelocityVector");
        ExpectNoImplicitPadding<CblWorkingState>("CblWorkingState");
        ExpectNoImplicitPadding<CblImpulseVector>("CblImpulseVector");
        ExpectNoImplicitPadding<CblMediumResponse>("CblMediumResponse");
        ExpectNoImplicitPadding<CblTickDelta>("CblTickDelta");
        ExpectNoImplicitPadding<CblContactKey>("CblContactKey");
        ExpectNoImplicitPadding<CblContactHot>("CblContactHot");
        ExpectNoImplicitPadding<CblContactCold>("CblContactCold");
        ExpectNoImplicitPadding<CblActorContactIndex>("CblActorContactIndex");
        ExpectNoImplicitPadding<CblSnapshotCapacity>("CblSnapshotCapacity");
        ExpectNoImplicitPadding<CblTractionBasis>("CblTractionBasis");
        ExpectNoImplicitPadding<CblSupportFrame>("CblSupportFrame");
        ExpectNoImplicitPadding<CblSupportPolicy>("CblSupportPolicy");
        ExpectNoImplicitPadding<CblSupportContext>("CblSupportContext");
        ExpectNoImplicitPadding<CblLocomotionTimeline>("CblLocomotionTimeline");
        ExpectNoImplicitPadding<CblAuthorityGrant>("CblAuthorityGrant");
        ExpectNoImplicitPadding<CblBudgetPoint>("CblBudgetPoint");
        ExpectNoImplicitPadding<CblTractionAccount>("CblTractionAccount");
        ExpectNoImplicitPadding<CblContactBudget>("CblContactBudget");
        ExpectNoImplicitPadding<CblContactBudgetConfig>("CblContactBudgetConfig");
        ExpectNoImplicitPadding<CblThrustLimit>("CblThrustLimit");
        ExpectNoImplicitPadding<CblContactSolveConfig>("CblContactSolveConfig");
        ExpectNoImplicitPadding<CblContactWrench>("CblContactWrench");
        ExpectNoImplicitPadding<CblContactLedger>("CblContactLedger");
        ExpectNoImplicitPadding<CblStepInput>("CblStepInput");
        ExpectNoImplicitPadding<CblStepResult>("CblStepResult");
        ExpectNoImplicitPadding<CblContactSolveInput>("CblContactSolveInput");
        ExpectNoImplicitPadding<CblContactSolveResult>("CblContactSolveResult");
        ExpectNoImplicitPadding<CblArbitrationReport>("CblArbitrationReport");
        ExpectNoImplicitPadding<CblCollisionSnapshot>("CblCollisionSnapshot");
    }
}  // namespace Cbl::Tests
