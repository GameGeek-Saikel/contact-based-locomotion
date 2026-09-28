// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PodPaddingTest.cpp
 * @brief POD 布局守卫：同一内容的两个实例必须在**垃圾背景**下逐位相同（无隐式填充）。
 *
 * **为什么需要这条守卫**：只有被 @c memcmp / 逐位哈希的类型才会暴露隐式填充。此前 @c SweepHit 与
 * @c SlideState 的对齐空洞靠"MSVC 恰好一致"过日子，换到 clang-cl 23.1.2 就出现"同一内容、不同字节"。
 * 「同一内容 ⇒ 逐位相同字节」在本仓库是**契约**（N10 可回放、M1 接触日志、黄金哈希），所以每个公开
 * POD 的对齐空洞都必须由**显式 @c Reserved 字段**吸收，而不是交给编译器。
 *
 * **做法**：把两个实例分别放在 @c 0xCD 与 @c 0xAB 的垃圾背景上，用聚合初始化写入同一份内容
 * （@c T{}，成员由默认成员初始化器给出），再 @c memcmp。若存在隐式填充，第一次差异的字节偏移会被打印，
 * 直接指到那个空洞。注意**不能用值初始化**：@c T{} 对聚合是聚合初始化，不会清零填充；而
 * @c T() / value-init 会先把对象清零，反而掩盖问题。
 *
 * **豁免**：若某个类型**确实**允许隐式填充（例如将来有意留白以对齐外部布局），必须在该类型的调用处加
 * @c "// CBL-ALLOW: <类型> 允许隐式填充：<理由>" 行并写明理由，而不是默默放过。当前**无任何豁免**。
 *
 * @note 这条守卫与 @c Scripts/build-clang.ps1 互补：clang-cl 有严格告警，但填充本身不是告警；
 *       本用例在 MSVC 与 clang 上都能红（两边的 @c T{} 都保留垃圾背景，实测）。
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
            /** 1 字节字段。 */
            std::uint8_t A{0U};

            /** 4 字节字段：使对象出现偏移 1-3 的隐式填充。 */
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
         * @param InTypeName 类型名，仅用于失败信息。
         */
        template<class T> void ExpectNoImplicitPadding(const char* InTypeName)
        {
            const std::size_t firstDifference{FirstDifferingByte<T>()};
            EXPECT_EQ(firstDifference, sizeof(T))
                << InTypeName << "：垃圾背景下的首个差异字节偏移 = " << firstDifference << "（sizeof = " << sizeof(T)
                << "），说明该偏移落在未被显式 Reserved 吸收的隐式填充上";
        }
    }  // namespace

    // 滑动核心类型：命令、命中、配置、状态、结果。
    TEST(PodPadding, SlideCore)
    {
        // 负向对照：故意带填充的局部类型必须被检出，否则守卫在本编译器上会空转。
        EXPECT_EQ(FirstDifferingByte<DeliberatelyPadded>(), 1U)
            << "本编译器在聚合初始化时清零了填充：垃圾背景守卫会失真，需改用其它判据";

        ExpectNoImplicitPadding<Contacts::SlideCommand>("SlideCommand");
        ExpectNoImplicitPadding<Contacts::SweepHit>("SweepHit");
        ExpectNoImplicitPadding<Contacts::SlideConfig>("SlideConfig");
        ExpectNoImplicitPadding<Contacts::SlideState>("SlideState");
        ExpectNoImplicitPadding<Contacts::SlideResult>("SlideResult");
    }

    // 位移账本：单条记录与汇总。
    TEST(PodPadding, SlideLedger)
    {
        ExpectNoImplicitPadding<Contacts::SlideLedgerEntry>("SlideLedgerEntry");
        ExpectNoImplicitPadding<Contacts::DisplacementLedger>("DisplacementLedger");
    }

    // 传送：事件与结果。
    TEST(PodPadding, Teleport)
    {
        ExpectNoImplicitPadding<Contacts::TeleportEvent>("TeleportEvent");
        ExpectNoImplicitPadding<Contacts::TeleportResult>("TeleportResult");
    }

    // 接触契约与聚合：热/冷分区、键、索引、支撑帧与牵引基。
    TEST(PodPadding, ContactTypes)
    {
        ExpectNoImplicitPadding<Contacts::SupportFrame>("SupportFrame");
        ExpectNoImplicitPadding<Contacts::TractionBasis>("TractionBasis");
        ExpectNoImplicitPadding<Contacts::ContactHot>("ContactHot");
        ExpectNoImplicitPadding<Contacts::ContactCold>("ContactCold");
        ExpectNoImplicitPadding<Contacts::ContactKey>("ContactKey");
        ExpectNoImplicitPadding<Contacts::ActorContactIndex>("ActorContactIndex");
        ExpectNoImplicitPadding<Contacts::SnapshotCapacity>("SnapshotCapacity");
    }

    // 权威仲裁：授权与前摇/后摇时间轴。
    TEST(PodPadding, AuthorityTypes)
    {
        ExpectNoImplicitPadding<Locomotion::AuthorityGrant>("AuthorityGrant");
        ExpectNoImplicitPadding<Locomotion::LocomotionTimeline>("LocomotionTimeline");
    }

    // 接触预算（B5）：逐点条目、牵引记账、预算与配置。
    TEST(PodPadding, ContactBudgetTypes)
    {
        ExpectNoImplicitPadding<Contacts::BudgetPoint>("BudgetPoint");
        ExpectNoImplicitPadding<Contacts::TractionAccount>("TractionAccount");
        ExpectNoImplicitPadding<Contacts::ContactBudget>("ContactBudget");
        ExpectNoImplicitPadding<Contacts::ContactBudgetConfig>("ContactBudgetConfig");
    }

    // 接触冲量求解（B5）：上限、配置、力旋量、账本、输入与结果。
    TEST(PodPadding, ImpulseSolveTypes)
    {
        ExpectNoImplicitPadding<Contacts::ThrustLimit>("ThrustLimit");
        ExpectNoImplicitPadding<Contacts::ContactSolveConfig>("ContactSolveConfig");
        ExpectNoImplicitPadding<Contacts::ContactWrench>("ContactWrench");
        ExpectNoImplicitPadding<Contacts::ContactLedger>("ContactLedger");
        ExpectNoImplicitPadding<Contacts::ContactSolveInput>("ContactSolveInput");
        ExpectNoImplicitPadding<Contacts::ContactSolveResult>("ContactSolveResult");
    }

    // 对等耦合（B5）：actor 状态、边、输入、逐边/逐 actor 结果与汇总。
    TEST(PodPadding, PeerCouplingTypes)
    {
        ExpectNoImplicitPadding<Contacts::PeerBodyState>("PeerBodyState");
        ExpectNoImplicitPadding<Contacts::PeerEdge>("PeerEdge");
        ExpectNoImplicitPadding<Contacts::PeerCouplingInput>("PeerCouplingInput");
        ExpectNoImplicitPadding<Contacts::PeerEdgeCorrection>("PeerEdgeCorrection");
        ExpectNoImplicitPadding<Contacts::PeerBodyCorrection>("PeerBodyCorrection");
        ExpectNoImplicitPadding<Contacts::PeerCouplingResult>("PeerCouplingResult");
    }

    // C ABI 门面（B6a）：镜像类型与调用边界信封都必须在垃圾背景下逐位相同。
    //
    // 信封（StepInput / StepResult / ContactSolveInput / ContactSolveResult / ArbitrationReport）首字段是
    // struct_size，其后的载荷与内核结构体逐字段对齐；StepInput 的原生隐式对齐空洞由显式 Reserved0 吸收。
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
