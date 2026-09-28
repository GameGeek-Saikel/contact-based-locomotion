// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CblAbiTest.cpp
 * @brief C ABI 门面的回归锁（M0-B / B6a）：
 *        - **逐位一致**：同一输入分别走 C ABI 与直接 C++ 调用，结果必须逐字节相同，状态哈希相同；
 *        - **自描述协议**：错误 @c struct_size、错误 ABI 版本、空指针、计数越界、缓冲不足
 *          ⇒ 对应错误码，绝不崩溃；
 *        - **快照**：@c cbl_snapshot_bytes 与 @c sizeof 一致；@c cbl_reset_snapshot /
 *          @c cbl_hash_snapshot 与 C++ 路径一致；@c cbl_push_actor_contact 与 @c PushActorContact 一致；
 *        - **仲裁**：@c cbl_arbitrate 与 C++ @c Arbitrate 输出逐位相同（含容量不足返回码）；
 *        - **符号清单**：@c CBL_ABI_FUNCTIONS 里的每个符号都能取到地址（声明/定义不一致会链接失败）。
 */

#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Abi/CblAbi.h>
#include <Cbl/Core/Replay/HashBytes.h>
#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <Cbl/Tests/ContactSolveSupport.h>
#include <Cbl/Tests/GeometryGenerators.h>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Contacts::AggregateSupport;
    using Contacts::CollisionSnapshot;
    using Contacts::ComputeContentHash;
    using Contacts::ContactCold;
    using Contacts::ContactHot;
    using Contacts::ContactSolveInput;
    using Contacts::ContactSolveResult;
    using Contacts::EContactKind;
    using Contacts::PushActorContact;
    using Contacts::ResetSnapshot;
    using Contacts::SolveContacts;
    using Contacts::StepWithContacts;
    using Contacts::SupportContext;
    using Contacts::SupportFrame;
    using Contacts::SupportPolicy;
    using Locomotion::Arbitrate;
    using Locomotion::ArbitrationReport;
    using Locomotion::AuthorityGrant;
    using Locomotion::EAccumulateMode;
    using Locomotion::EAuthorityError;
    using Locomotion::EOwnerBudget;
    using Locomotion::ETimelinePhase;
    using Physics::CanonicalStateSpec;
    using Physics::ImpulseVector;
    using Physics::MakeCanonicalState;
    using Physics::MediumResponse;
    using Physics::Step;
    using Physics::StepAuthorized;
    using Physics::StepInput;
    using Physics::StepResult;
    using Physics::VelocityVector;
    using Replay::HashBytes;
    using Replay::HashState;
    using Time::TickDelta;

    namespace
    {
        /** @return 一份非平凡的物理步输入（位置、速率、方向、冲量、介质、预算都非默认）。 */
        [[nodiscard]] StepInput MakeStepInput() noexcept
        {
            CanonicalStateSpec spec{};
            spec.PositionX = 12.5;
            spec.PositionY = -4.25;
            spec.PositionZ = 1.75;
            spec.Velocity = VelocityVector{3.5, -0.75, 0.25};
            spec.MassKilograms = 80.0;
            spec.YawRate = 0.5;

            StepInput input{};
            input.State = MakeCanonicalState(spec);
            Physics::LoadFromCanonical(input.State, input.Working);
            input.Delta = TickDelta{1U, 60U, 0U};
            input.Impulse = ImpulseVector{0.5, -0.25, 6.0};
            input.Medium = MediumResponse{};
            input.Medium.LinearDamping = 0.15;
            input.PowerBudgetWatts = 1500.0;
            input.StepIndex = 7U;
            return input;
        }

        /** @brief 把内核结构体逐字段搬到带 @c struct_size 头部的 ABI 信封（与门面同口径）。 */
        template<class TAbi, class TKernel> void FillEnvelope(TAbi& outAbi, const TKernel& inKernel) noexcept
        {
            outAbi = TAbi{};
            outAbi.struct_size = sizeof(TAbi);
            std::memcpy(reinterpret_cast<unsigned char*>(&outAbi) + sizeof(std::size_t), &inKernel, sizeof(inKernel));
        }

        /** @return ABI 信封载荷区首地址（跳过 @c struct_size）。 */
        template<class TAbi> [[nodiscard]] const unsigned char* AbiPayload(const TAbi& inAbi) noexcept
        {
            return reinterpret_cast<const unsigned char*>(&inAbi) + sizeof(std::size_t);
        }

        /** @brief 把接触列表写入默认容量内核快照的 actor 段（沿用测试装配，保留物理顺序）。 */
        void WriteContacts(CollisionSnapshot& OutSnapshot, const ContactList& InList) noexcept
        {
            WriteSnapshotSegment(OutSnapshot, HarnessActor, InList);
        }

        /** @return 一份含 4 条平面支撑接触、可驱动的接触求解输入（内核类型）。 */
        [[nodiscard]] ContactSolveInput MakeSolveInput(const CollisionSnapshot& InCurrent,
                                                       const CollisionSnapshot& InPrevious,
                                                       const AuthorityGrant& InGrant,
                                                       const SupportPolicy& InPolicy,
                                                       const SupportContext& InContext,
                                                       const SupportFrame& InFrame) noexcept
        {
            ContactSolveInput input{};
            input.Snapshot = &InCurrent;
            input.PreviousSnapshot = &InPrevious;
            input.ActorIndex = HarnessActor;
            input.PreviousActorIndex = HarnessActor;
            input.Grants = &InGrant;
            input.GrantCount = 1U;
            input.Frame = InFrame;
            input.Support = InPolicy;
            input.Context = InContext;
            input.Velocity = VelocityVector{0.4, -0.1, -0.2};
            input.BaseImpulse = ImpulseVector{12.0, 0.0, 6.0};
            input.Config = MakeSolveConfig();
            input.Config.ContactKind = EContactKind::FootToe;
            input.Config.Phase = ETimelinePhase::Impulse;
            return input;
        }

        /** @return 稳定哈希：按结果字节折叠，用于「C ABI vs C++」的逐位比较。 */
        template<class T> [[nodiscard]] std::uint64_t HashObject(const T& InValue) noexcept
        {
            return HashBytes(&InValue, sizeof(T), 0U);
        }

        /**
         * @brief 取函数指针并断言非空。
         *
         * 不能直接比较「函数地址 == nullptr」——那是恒真表达式，GCC/clang 的 @c -Waddress 会直接报错。
         * 经过模板参数后，编译器不再把它当常量表达式处理，既不告警又能在链接期强制符号存在。
         */
        template<class TFunction> [[nodiscard]] bool IsSymbolPresent(TFunction InFunction) noexcept
        {
            return InFunction != nullptr;
        }
    }  // namespace

    // 版本与尺寸自描述：绑定的启动期三步里的前两步。
    TEST(CblAbi, VersionAndStructSizes)
    {
        EXPECT_EQ(cbl_get_abi_version(), static_cast<std::uint32_t>(CBL_ABI_VERSION_CURRENT));
        EXPECT_EQ(cbl_get_abi_version() >> 16U, static_cast<std::uint32_t>(CBL_ABI_VERSION_MAJOR));
        EXPECT_EQ(cbl_check_abi_version(CBL_ABI_VERSION_CURRENT), ECblStatus_Ok);
        EXPECT_EQ(cbl_check_abi_version(CBL_ABI_VERSION_ENCODE(CBL_ABI_VERSION_MAJOR + 1U, 0U, 0U)),
                  ECblStatus_AbiVersionMismatch);
        // 次版本更旧/更新都接受：只追加的演进靠 struct_size 兜底。
        EXPECT_EQ(cbl_check_abi_version(CBL_ABI_VERSION_ENCODE(CBL_ABI_VERSION_MAJOR, 0U, 0U)), ECblStatus_Ok);

        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_CanonicalState), sizeof(CblCanonicalState));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_CanonicalState), 48U);
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_WorkingState), sizeof(CblWorkingState));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_VelocityVector), sizeof(CblVelocityVector));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ImpulseVector), sizeof(CblImpulseVector));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_MediumResponse), sizeof(CblMediumResponse));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_TickDelta), sizeof(CblTickDelta));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_StepInput), sizeof(CblStepInput));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_StepResult), sizeof(CblStepResult));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ContactKey), sizeof(CblContactKey));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ContactHot), sizeof(CblContactHot));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ContactCold), sizeof(CblContactCold));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ActorContactIndex), sizeof(CblActorContactIndex));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_SnapshotCapacity), sizeof(CblSnapshotCapacity));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_CollisionSnapshot), sizeof(CblCollisionSnapshot));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_TractionBasis), sizeof(CblTractionBasis));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_SupportFrame), sizeof(CblSupportFrame));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_SupportPolicy), sizeof(CblSupportPolicy));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_SupportContext), sizeof(CblSupportContext));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_LocomotionTimeline), sizeof(CblLocomotionTimeline));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_AuthorityGrant), sizeof(CblAuthorityGrant));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ArbitrationReport), sizeof(CblArbitrationReport));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_BudgetPoint), sizeof(CblBudgetPoint));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_TractionAccount), sizeof(CblTractionAccount));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ContactBudget), sizeof(CblContactBudget));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ContactBudgetConfig), sizeof(CblContactBudgetConfig));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ThrustLimit), sizeof(CblThrustLimit));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ContactSolveConfig), sizeof(CblContactSolveConfig));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ContactWrench), sizeof(CblContactWrench));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ContactLedger), sizeof(CblContactLedger));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ContactSolveInput), sizeof(CblContactSolveInput));
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_ContactSolveResult), sizeof(CblContactSolveResult));

        // 未知 kind 与哨兵都返回 0，绝不越界读尺寸表。
        EXPECT_EQ(cbl_get_struct_size(ECblStructKind_Count), 0U);
        EXPECT_EQ(cbl_get_struct_size(0xFFFFFFFFU), 0U);

        // 快照尺寸：ABI 与内核、与文档常量三方一致。
        EXPECT_EQ(cbl_snapshot_bytes(CBL_DEFAULT_MAX_ACTORS, CBL_DEFAULT_MAX_CONTACTS),
                  static_cast<std::uint64_t>(sizeof(CblCollisionSnapshot)));
        EXPECT_EQ(cbl_default_snapshot_bytes(), 37928U);
        EXPECT_EQ(cbl_snapshot_bytes(256U, 2048U), 151592U);
        EXPECT_EQ(cbl_snapshot_bytes(0U, 1U), 0U);
        EXPECT_EQ(cbl_snapshot_bytes(1U, 0U), 0U);
    }

    // 错误码矩阵：尺寸/空指针/计数/缓冲。
    TEST(CblAbi, ErrorCodeMatrix)
    {
        const StepInput kernelInput{MakeStepInput()};
        CblStepInput abiInput{};
        CblStepResult abiResult{};
        FillEnvelope(abiInput, kernelInput);
        abiResult.struct_size = sizeof(CblStepResult);

        // struct_size 太小 ⇒ StructSizeMismatch（而不是按错误尺寸读取）。
        CblStepInput tooSmall{};
        tooSmall.struct_size = sizeof(CblStepInput) - 1U;
        EXPECT_EQ(cbl_step(&tooSmall, &abiResult), ECblStatus_StructSizeMismatch);
        CblStepResult tooSmallOut{};
        tooSmallOut.struct_size = 1U;
        EXPECT_EQ(cbl_step(&abiInput, &tooSmallOut), ECblStatus_StructSizeMismatch);
        // 更大的 struct_size（更新的绑定）被接受，只读已知前缀。
        CblStepInput larger{};
        FillEnvelope(larger, kernelInput);
        larger.struct_size = sizeof(CblStepInput) + 64U;
        EXPECT_EQ(cbl_step(&larger, &abiResult), ECblStatus_Ok);

        // 空指针 ⇒ NullArgument。
        EXPECT_EQ(cbl_step(nullptr, &abiResult), ECblStatus_NullArgument);
        EXPECT_EQ(cbl_step(&abiInput, nullptr), ECblStatus_NullArgument);
        EXPECT_EQ(cbl_solve_contacts(nullptr, nullptr), ECblStatus_NullArgument);
        EXPECT_EQ(cbl_step_with_contacts(&abiInput, nullptr, &abiResult), ECblStatus_NullArgument);
        EXPECT_EQ(cbl_reset_snapshot(nullptr), ECblStatus_NullArgument);
        EXPECT_EQ(cbl_push_actor_contact(nullptr, 0U, nullptr, nullptr, nullptr), ECblStatus_NullArgument);

        // 哈希函数没有错误通道：空指针返回 0。
        EXPECT_EQ(cbl_hash_state(nullptr, 0U), 0U);
        EXPECT_EQ(cbl_hash_snapshot(nullptr, 0U), 0U);

        // 支撑聚合：计数越界 / 空指针 / 空策略。
        CblSupportFrame frame{};
        CblSupportPolicy policy{};
        EXPECT_EQ(cbl_aggregate_support(nullptr, nullptr, 0U, nullptr, nullptr, 0U, nullptr, nullptr, &frame),
                  ECblStatus_NullArgument);
        EXPECT_EQ(cbl_aggregate_support(nullptr, nullptr, 0U, nullptr, nullptr, 0U, &policy, nullptr, nullptr),
                  ECblStatus_NullArgument);
        CblContactHot hot{};
        CblContactCold cold{};
        EXPECT_EQ(cbl_aggregate_support(
                      &hot, &cold, CBL_MAX_SUPPORT_CONTACTS + 1U, nullptr, nullptr, 0U, &policy, nullptr, &frame),
                  ECblStatus_CountOutOfRange);
        EXPECT_EQ(cbl_aggregate_support(nullptr, nullptr, 1U, nullptr, nullptr, 0U, &policy, nullptr, &frame),
                  ECblStatus_NullArgument);

        // 仲裁：计数越界 / 缓冲不足 / 空指针。
        CblAuthorityGrant candidates[CBL_MAX_ARBITRATION_CANDIDATES + 1U]{};
        CblAuthorityGrant sorted[CBL_MAX_ARBITRATION_CANDIDATES + 1U]{};
        std::uint32_t accepted{0U};
        EXPECT_EQ(cbl_arbitrate(nullptr, 1U, sorted, 1U, &accepted), ECblStatus_NullArgument);
        EXPECT_EQ(cbl_arbitrate(candidates, 1U, sorted, 1U, nullptr), ECblStatus_NullArgument);
        EXPECT_EQ(cbl_arbitrate(candidates,
                                CBL_MAX_ARBITRATION_CANDIDATES + 1U,
                                sorted,
                                CBL_MAX_ARBITRATION_CANDIDATES + 1U,
                                &accepted),
                  ECblStatus_CountOutOfRange);
        EXPECT_EQ(cbl_arbitrate(candidates, 2U, sorted, 1U, &accepted), ECblStatus_BufferTooSmall);
        EXPECT_EQ(cbl_arbitrate_ex(candidates, 2U, sorted, 2U, &accepted, nullptr), ECblStatus_NullArgument);
        EXPECT_EQ(cbl_arbitrate(nullptr, 0U, nullptr, 0U, &accepted), ECblStatus_Ok);
        EXPECT_EQ(accepted, 0U);

        // 快照写入：actor 下标越界 ⇒ CountOutOfRange，且结果位为 InvalidActor。
        CblCollisionSnapshot snapshot{};
        ECblPushResult pushResult{ECblPushResult_Added};
        EXPECT_EQ(cbl_push_actor_contact(&snapshot, CBL_DEFAULT_MAX_ACTORS, &hot, &cold, &pushResult),
                  ECblStatus_CountOutOfRange);
        EXPECT_EQ(pushResult, ECblPushResult_InvalidActor);
    }

    // 物理步：C ABI 与直接 C++ 调用逐位一致（状态哈希相同）。
    TEST(CblAbi, StepMatchesCppBitwise)
    {
        const StepInput kernelInput{MakeStepInput()};
        const StepResult kernelResult{Step(kernelInput)};

        CblStepInput abiInput{};
        FillEnvelope(abiInput, kernelInput);
        CblStepResult abiResult{};
        abiResult.struct_size = sizeof(CblStepResult);

        ASSERT_EQ(cbl_step(&abiInput, &abiResult), ECblStatus_Ok);
        EXPECT_EQ(std::memcmp(AbiPayload(abiResult), &kernelResult, sizeof(kernelResult)), 0);

        const std::uint64_t abiHash{cbl_hash_state(&abiResult.State, 0U)};
        const std::uint64_t cppHash{HashState(kernelResult.State, 0U)};
        std::printf("CBL-ABI Step hash = 0x%016llX\n", static_cast<unsigned long long>(abiHash));
        EXPECT_EQ(abiHash, cppHash);
        EXPECT_NE(abiHash, 0U);

        // 已授权步（不投影）也必须逐位一致。
        const StepResult authorizedResult{StepAuthorized(kernelInput)};
        ASSERT_EQ(cbl_step_authorized(&abiInput, &abiResult), ECblStatus_Ok);
        EXPECT_EQ(std::memcmp(AbiPayload(abiResult), &authorizedResult, sizeof(authorizedResult)), 0);
        EXPECT_EQ(cbl_hash_state(&abiResult.State, 0U), HashState(authorizedResult.State, 0U));
    }

    // 带接触的物理步：C ABI 与 C++ 逐位一致。
    TEST(CblAbi, StepWithContactsMatchesCppBitwise)
    {
        const ContactList list{MakeFlatPlane(0.0, 0.0, 1.0, 4U, 3145728)};
        CollisionSnapshot current{};
        CollisionSnapshot previous{};
        WriteContacts(current, list);
        WriteContacts(previous, list);

        const SupportPolicy policy{ImmediatePolicy()};
        const SupportContext context{NeutralContext()};
        const SupportFrame frame{MakeSupportFrame(current, previous, HarnessActor, policy, context)};
        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveInput kernelSolve{MakeSolveInput(current, previous, grant, policy, context, frame)};
        const StepInput kernelStep{MakeStepInput()};
        const StepResult kernelResult{StepWithContacts(kernelStep, kernelSolve)};

        CblStepInput abiStep{};
        FillEnvelope(abiStep, kernelStep);
        CblContactSolveInput abiSolve{};
        FillEnvelope(abiSolve, kernelSolve);
        CblStepResult abiResult{};
        abiResult.struct_size = sizeof(CblStepResult);

        ASSERT_EQ(cbl_step_with_contacts(&abiStep, &abiSolve, &abiResult), ECblStatus_Ok);
        EXPECT_EQ(std::memcmp(AbiPayload(abiResult), &kernelResult, sizeof(kernelResult)), 0);

        const std::uint64_t abiHash{cbl_hash_state(&abiResult.State, 0U)};
        const std::uint64_t cppHash{HashState(kernelResult.State, 0U)};
        std::printf("CBL-ABI StepWithContacts hash = 0x%016llX\n", static_cast<unsigned long long>(abiHash));
        EXPECT_EQ(abiHash, cppHash);
    }

    // 接触求解：C ABI 与 C++ 的整份结果逐位一致（哈希 + 字节）。
    TEST(CblAbi, SolveContactsMatchesCppBitwise)
    {
        const ContactList list{MakeRidgedSlope(0.0, 6U)};
        CollisionSnapshot current{};
        CollisionSnapshot previous{};
        WriteContacts(current, list);
        WriteContacts(previous, list);

        const SupportPolicy policy{ImmediatePolicy()};
        const SupportContext context{NeutralContext()};
        const SupportFrame frame{MakeSupportFrame(current, previous, HarnessActor, policy, context)};
        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveInput kernelInput{MakeSolveInput(current, previous, grant, policy, context, frame)};
        const ContactSolveResult kernelResult{SolveContacts(kernelInput)};

        CblContactSolveInput abiInput{};
        FillEnvelope(abiInput, kernelInput);
        CblContactSolveResult abiResult{};
        abiResult.struct_size = sizeof(CblContactSolveResult);

        ASSERT_EQ(cbl_solve_contacts(&abiInput, &abiResult), ECblStatus_Ok);
        EXPECT_EQ(std::memcmp(AbiPayload(abiResult), &kernelResult, sizeof(kernelResult)), 0);

        const std::uint64_t abiHash{HashBytes(AbiPayload(abiResult), sizeof(kernelResult), 0U)};
        const std::uint64_t cppHash{HashObject(kernelResult)};
        std::printf("CBL-ABI SolveContacts hash = 0x%016llX\n", static_cast<unsigned long long>(abiHash));
        EXPECT_EQ(abiHash, cppHash);
        EXPECT_NE(abiResult.JInt.X, 0.0);
    }

    // 快照：字节数、重置、内容哈希、写入接触四条路径都与 C++ 一致。
    TEST(CblAbi, SnapshotMatchesCppBitwise)
    {
        EXPECT_EQ(cbl_default_snapshot_bytes(), static_cast<std::uint64_t>(sizeof(CblCollisionSnapshot)));
        EXPECT_EQ(cbl_snapshot_bytes(CBL_DEFAULT_MAX_ACTORS, CBL_DEFAULT_MAX_CONTACTS),
                  static_cast<std::uint64_t>(sizeof(CollisionSnapshot)));

        const ContactList list{MakePebbleField(0x1234U, 8U, 0.01, 0x9U)};
        CollisionSnapshot kernelPushed{};
        for (std::uint32_t index = 0U; index < list.Count; ++index)
        {
            ASSERT_EQ(PushActorContact(kernelPushed, index % 3U, list.Hot[index], list.Cold[index]),
                      Contacts::EContactPushResult::Added);
        }

        CblCollisionSnapshot abiSnapshot{};
        std::memcpy(&abiSnapshot, &kernelPushed, sizeof(kernelPushed));
        EXPECT_EQ(cbl_hash_snapshot(&abiSnapshot, 0U), ComputeContentHash(kernelPushed, 0U));
        EXPECT_EQ(cbl_hash_snapshot(&abiSnapshot, 7U), ComputeContentHash(kernelPushed, 7U));

        // 重置：ABI 与 C++ 的 ResetSnapshot 结果逐位一致。
        ResetSnapshot(kernelPushed);
        ASSERT_EQ(cbl_reset_snapshot(&abiSnapshot), ECblStatus_Ok);
        EXPECT_EQ(cbl_hash_snapshot(&abiSnapshot, 0U), ComputeContentHash(kernelPushed, 0U));
        EXPECT_EQ(abiSnapshot.ActorCount, 0U);
        EXPECT_EQ(abiSnapshot.ContactCount, 0U);
        EXPECT_EQ(abiSnapshot.SchemaVersion, CBL_SNAPSHOT_SCHEMA_VERSION);

        // 写入接触：逐条与 C++ PushActorContact 的结果一致（含两级溢出）。
        CollisionSnapshot kernelWrite{};
        CblCollisionSnapshot abiWrite{};
        // 起点必须一致：内核默认构造会置 SchemaVersion = 1，ABI 的零初始化不会。
        std::memcpy(&abiWrite, &kernelWrite, sizeof(kernelWrite));
        for (std::uint32_t index = 0U; index < list.Count; ++index)
        {
            const Contacts::EContactPushResult kernelPush{
                PushActorContact(kernelWrite, index % 3U, list.Hot[index], list.Cold[index])};
            CblContactHot abiHot{};
            CblContactCold abiCold{};
            std::memcpy(&abiHot, &list.Hot[index], sizeof(abiHot));
            std::memcpy(&abiCold, &list.Cold[index], sizeof(abiCold));
            ECblPushResult abiPush{ECblPushResult_Added};
            ASSERT_EQ(cbl_push_actor_contact(&abiWrite, index % 3U, &abiHot, &abiCold, &abiPush), ECblStatus_Ok);
            EXPECT_EQ(static_cast<std::uint32_t>(abiPush), static_cast<std::uint32_t>(kernelPush));
        }
        EXPECT_EQ(std::memcmp(&abiWrite, &kernelWrite, sizeof(kernelWrite)), 0);
        EXPECT_EQ(cbl_hash_snapshot(&abiWrite, 0U), ComputeContentHash(kernelWrite, 0U));
    }

    // 仲裁：输出逐位相同，容量不足/计数越界/校验拒绝都映射到对应错误码。
    TEST(CblAbi, ArbitrateMatchesCppBitwise)
    {
        constexpr std::uint32_t grantCount{4U};
        AuthorityGrant kernelIn[grantCount]{};
        kernelIn[0].ActId = 3U;
        kernelIn[0].Priority = 0;
        kernelIn[0].BudgetScope = EOwnerBudget::SharedAir;
        kernelIn[0].Accumulate = EAccumulateMode::Override;
        kernelIn[0].GateKind = Locomotion::EGateKind::Always;
        kernelIn[1].ActId = 1U;
        kernelIn[1].Priority = 1;
        kernelIn[1].BudgetPRaw = 4096;
        kernelIn[1].BudgetScope = EOwnerBudget::Own;
        kernelIn[1].Accumulate = EAccumulateMode::Additive;
        kernelIn[1].GateKind = Locomotion::EGateKind::Always;
        kernelIn[2].ActId = 2U;
        kernelIn[2].Priority = 1;
        kernelIn[2].BudgetPRaw = 2048;
        kernelIn[2].BudgetScope = EOwnerBudget::Own;
        kernelIn[2].Accumulate = EAccumulateMode::Override;
        kernelIn[2].GateKind = Locomotion::EGateKind::Always;
        kernelIn[3].ActId = 4U;
        kernelIn[3].Priority = -1;
        kernelIn[3].BudgetScope = EOwnerBudget::VMaxOnly;
        kernelIn[3].VMaxRaw = 131072;
        kernelIn[3].Accumulate = EAccumulateMode::Override;
        kernelIn[3].GateKind = Locomotion::EGateKind::Always;

        AuthorityGrant kernelOut[grantCount]{};
        ArbitrationReport report{};
        const EAuthorityError kernelError{Arbitrate(kernelIn, grantCount, kernelOut, grantCount, report)};
        ASSERT_EQ(kernelError, EAuthorityError::None);
        ASSERT_GT(report.AcceptedCount, 0U);
        EXPECT_TRUE(Locomotion::HasConflict(report.ConflictFlags, Locomotion::EAuthorityConflict::ThrustCancelled));

        CblAuthorityGrant abiIn[grantCount]{};
        std::memcpy(abiIn, kernelIn, sizeof(kernelIn));
        CblAuthorityGrant abiOut[grantCount]{};
        std::uint32_t abiAccepted{0U};
        ASSERT_EQ(cbl_arbitrate(abiIn, grantCount, abiOut, grantCount, &abiAccepted), ECblStatus_Ok);
        EXPECT_EQ(abiAccepted, static_cast<std::uint32_t>(report.AcceptedCount));
        EXPECT_EQ(std::memcmp(abiOut, kernelOut, sizeof(kernelOut)), 0);

        // 报告信封：字段与内核报告逐一相同。
        CblArbitrationReport abiReport{};
        abiReport.struct_size = sizeof(CblArbitrationReport);
        CblAuthorityGrant abiOut2[grantCount]{};
        ASSERT_EQ(cbl_arbitrate_ex(abiIn, grantCount, abiOut2, grantCount, &abiAccepted, &abiReport), ECblStatus_Ok);
        EXPECT_EQ(abiReport.CandidateCount, report.CandidateCount);
        EXPECT_EQ(abiReport.AcceptedCount, report.AcceptedCount);
        EXPECT_EQ(abiReport.RejectedCount, report.RejectedCount);
        EXPECT_EQ(abiReport.InputTouches, report.InputTouches);
        EXPECT_EQ(abiReport.ConflictFlags, report.ConflictFlags);
        EXPECT_EQ(abiReport.DiagnosticFlags, report.DiagnosticFlags);
        EXPECT_EQ(abiReport.FirstError, static_cast<std::uint8_t>(report.FirstError));
        EXPECT_EQ(std::memcmp(abiOut2, kernelOut, sizeof(kernelOut)), 0);

        // 容量不足：内核与 ABI 都报缓冲不足。
        AuthorityGrant kernelShort[grantCount]{};
        ArbitrationReport shortReport{};
        EXPECT_EQ(Arbitrate(kernelIn, grantCount, kernelShort, grantCount - 1U, shortReport),
                  EAuthorityError::BufferTooSmall);
        CblAuthorityGrant abiShort[grantCount]{};
        std::uint32_t shortCount{0U};
        EXPECT_EQ(cbl_arbitrate(abiIn, grantCount, abiShort, grantCount - 1U, &shortCount), ECblStatus_BufferTooSmall);

        // 非法候选（ActId = 0）：内核逐条校验拒绝，ABI 映射为 InvalidArgument，报告带首错。
        AuthorityGrant invalidIn[grantCount]{};
        std::memcpy(invalidIn, kernelIn, sizeof(kernelIn));
        invalidIn[2].ActId = 0U;
        ArbitrationReport invalidReport{};
        EXPECT_EQ(Arbitrate(invalidIn, grantCount, kernelOut, grantCount, invalidReport),
                  EAuthorityError::InvalidActId);
        CblAuthorityGrant abiInvalid[grantCount]{};
        std::memcpy(abiInvalid, invalidIn, sizeof(invalidIn));
        CblArbitrationReport abiInvalidReport{};
        abiInvalidReport.struct_size = sizeof(CblArbitrationReport);
        EXPECT_EQ(cbl_arbitrate_ex(abiInvalid, grantCount, abiOut, grantCount, &abiAccepted, &abiInvalidReport),
                  ECblStatus_InvalidArgument);
        EXPECT_EQ(abiInvalidReport.FirstError, static_cast<std::uint8_t>(ECblAuthorityError_InvalidActId));
        EXPECT_EQ(abiInvalidReport.ConflictFlags, invalidReport.ConflictFlags);
        EXPECT_EQ(abiAccepted, static_cast<std::uint32_t>(invalidReport.AcceptedCount));
    }

    // 支撑聚合：C ABI 与 C++ 的支撑帧逐位一致（含空段）。
    TEST(CblAbi, AggregateSupportMatchesCpp)
    {
        const ContactList list{MakeFlatPlane(0.0, 0.0, 1.0, 5U, 4194304)};
        const SupportPolicy policy{ImmediatePolicy()};
        const SupportContext context{NeutralContext()};

        CblContactHot abiHot[GeneratorCapacity]{};
        CblContactCold abiCold[GeneratorCapacity]{};
        std::memcpy(abiHot, list.Hot, sizeof(abiHot));
        std::memcpy(abiCold, list.Cold, sizeof(abiCold));
        CblSupportPolicy abiPolicy{};
        std::memcpy(&abiPolicy, &policy, sizeof(abiPolicy));
        CblSupportContext abiContext{};
        std::memcpy(&abiContext, &context, sizeof(abiContext));

        CblSupportFrame abiFrame{};
        ASSERT_EQ(cbl_aggregate_support(
                      abiHot, abiCold, list.Count, nullptr, nullptr, 0U, &abiPolicy, &abiContext, &abiFrame),
                  ECblStatus_Ok);
        SupportFrame kernelFrame{};
        const bool grounded{AggregateSupport(Contacts::ActorContacts{list.Hot, list.Cold, list.Count},
                                             Contacts::ActorContacts{nullptr, nullptr, 0U},
                                             policy,
                                             kernelFrame,
                                             context)};
        EXPECT_TRUE(grounded);
        EXPECT_EQ(std::memcmp(&abiFrame, &kernelFrame, sizeof(kernelFrame)), 0);
        EXPECT_EQ(abiFrame.Grounded, 1U);

        // 空段：仍必须完整写入全零帧，且返回 Ok。
        CblSupportFrame emptyFrame{};
        ASSERT_EQ(cbl_aggregate_support(nullptr, nullptr, 0U, nullptr, nullptr, 0U, &abiPolicy, nullptr, &emptyFrame),
                  ECblStatus_Ok);
        EXPECT_EQ(emptyFrame.Grounded, 0U);
        EXPECT_EQ(emptyFrame.ContactCount, 0U);
        EXPECT_EQ(emptyFrame.Reaction, static_cast<std::uint8_t>(policy.Reaction));
    }

    // 符号清单：CBL_ABI_FUNCTIONS 的每一项都必须在链接期真实存在。
    TEST(CblAbi, SymbolTableIsComplete)
    {
        std::size_t checked{0U};
#define CBL_ABI_CHECK_SYMBOL(Name)                                                                                     \
    do                                                                                                                 \
    {                                                                                                                  \
        EXPECT_TRUE(IsSymbolPresent(&Name)) << #Name;                                                                  \
        ++checked;                                                                                                     \
    } while (false);
        CBL_ABI_FUNCTIONS(CBL_ABI_CHECK_SYMBOL)
#undef CBL_ABI_CHECK_SYMBOL
        EXPECT_EQ(checked, 16U);
    }
}  // namespace Cbl::Tests
