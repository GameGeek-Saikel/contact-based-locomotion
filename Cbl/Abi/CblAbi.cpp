// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CblAbi.cpp
 * @brief C ABI 门面的纯转发实现：校验、映射到内核 POD、调用内核纯函数、回填。
 */

#include <Cbl/Abi/CblAbi.h>

#include <array>
#include <bit>
#include <cstddef>
#include <cstring>
#include <type_traits>

#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Replay/StateHash.h>

namespace
{
    using KernelCanonicalState = Cbl::Kernel::Physics::CanonicalState;
    using KernelVelocityVector = Cbl::Kernel::Physics::VelocityVector;
    using KernelWorkingState = Cbl::Kernel::Physics::WorkingState;
    using KernelImpulseVector = Cbl::Kernel::Physics::ImpulseVector;
    using KernelMediumResponse = Cbl::Kernel::Physics::MediumResponse;
    using KernelStepInput = Cbl::Kernel::Physics::StepInput;
    using KernelStepResult = Cbl::Kernel::Physics::StepResult;
    using KernelTickDelta = Cbl::Kernel::Time::TickDelta;
    using KernelContactKey = Cbl::Kernel::Contacts::ContactKey;
    using KernelContactHot = Cbl::Kernel::Contacts::ContactHot;
    using KernelContactCold = Cbl::Kernel::Contacts::ContactCold;
    using KernelActorContactIndex = Cbl::Kernel::Contacts::ActorContactIndex;
    using KernelSnapshotCapacity = Cbl::Kernel::Contacts::SnapshotCapacity;
    using KernelSnapshot = Cbl::Kernel::Contacts::CollisionSnapshot;
    using KernelTractionBasis = Cbl::Kernel::Contacts::TractionBasis;
    using KernelSupportFrame = Cbl::Kernel::Contacts::SupportFrame;
    using KernelSupportPolicy = Cbl::Kernel::Contacts::SupportPolicy;
    using KernelSupportContext = Cbl::Kernel::Contacts::SupportContext;
    using KernelBudgetPoint = Cbl::Kernel::Contacts::BudgetPoint;
    using KernelTractionAccount = Cbl::Kernel::Contacts::TractionAccount;
    using KernelContactBudget = Cbl::Kernel::Contacts::ContactBudget;
    using KernelContactBudgetConfig = Cbl::Kernel::Contacts::ContactBudgetConfig;
    using KernelThrustLimit = Cbl::Kernel::Contacts::ThrustLimit;
    using KernelContactSolveConfig = Cbl::Kernel::Contacts::ContactSolveConfig;
    using KernelContactWrench = Cbl::Kernel::Contacts::ContactWrench;
    using KernelContactLedger = Cbl::Kernel::Contacts::ContactLedger;
    using KernelContactSolveInput = Cbl::Kernel::Contacts::ContactSolveInput;
    using KernelContactSolveResult = Cbl::Kernel::Contacts::ContactSolveResult;
    using KernelLocomotionTimeline = Cbl::Kernel::Locomotion::LocomotionTimeline;
    using KernelAuthorityGrant = Cbl::Kernel::Locomotion::AuthorityGrant;
    using KernelArbitrationReport = Cbl::Kernel::Locomotion::ArbitrationReport;
    using KernelAuthorityError = Cbl::Kernel::Locomotion::AuthorityError;

    constexpr std::size_t AbiHeaderBytes{sizeof(std::size_t)};

    /** @return @c struct_size 是否不小于期望尺寸；更大者接受，以兼容只追加字段的调用方。 */
    [[nodiscard]] bool HasPayload(const void* inStructure, std::size_t inExpectedSize) noexcept
    {
        if (inStructure == nullptr)
        {
            return false;
        }
        return *static_cast<const std::size_t*>(inStructure) >= inExpectedSize;
    }

    [[nodiscard]] const unsigned char* PayloadOf(const void* inStructure) noexcept
    {
        return static_cast<const unsigned char*>(inStructure) + AbiHeaderBytes;
    }

    [[nodiscard]] unsigned char* PayloadOf(void* inStructure) noexcept
    {
        return static_cast<unsigned char*>(inStructure) + AbiHeaderBytes;
    }

    /**
     * @brief 从信封载荷区按位读出内核对象。
     *
     * 不用 @c memcpy 写内核对象：内核 POD 带默认成员初始化器，GCC 的 @c -Wclass-memaccess 会拒绝把
     * 裸内存函数用在类类型目标上（MSVC / clang-cl 不报，属 CI 盲区）。@c std::bit_cast 语义等价，
     * 但额外在编译期强制「双方可平凡复制且尺寸相同」。
     */
    template<class KernelType, class AbiType> [[nodiscard]] KernelType ReadPayload(const AbiType* inAbi) noexcept
    {
        static_assert(std::is_trivially_copyable_v<KernelType>, "内核 POD 必须可平凡复制");
        static_assert(std::is_trivially_copyable_v<AbiType>, "ABI 信封必须可平凡复制");
        static_assert(sizeof(KernelType) + sizeof(std::size_t) == sizeof(AbiType), "信封载荷必须与内核结构体等长");
        std::array<unsigned char, sizeof(KernelType)> bytes{};
        // 目标是 unsigned char 数组（不是类类型），裸内存读取不会触发 -Wclass-memaccess。
        std::memcpy(bytes.data(), PayloadOf(inAbi), sizeof(KernelType));
        return std::bit_cast<KernelType>(bytes);
    }

    /** @brief 校验输入信封尺寸并按位读出内核 POD；尺寸不符返回 false。 */
    template<class KernelType, class AbiType>
    [[nodiscard]] bool LoadEnvelope(const AbiType* inAbi, KernelType& outKernel) noexcept
    {
        if (!HasPayload(inAbi, sizeof(AbiType)))
        {
            return false;
        }
        outKernel = ReadPayload<KernelType>(inAbi);
        return true;
    }

    /** @brief 校验输出信封尺寸并把内核 POD 搬回；调用方已先行校验过输出尺寸。 */
    template<class KernelType, class AbiType> void StoreEnvelope(const KernelType& inKernel, AbiType* outAbi) noexcept
    {
        static_assert(std::is_trivially_copyable_v<KernelType>, "内核 POD 必须可平凡复制");
        static_assert(std::is_trivially_copyable_v<AbiType>, "ABI 信封必须可平凡复制");
        // 目标是 unsigned char 指向的载荷区（不是类类型对象），不会触发 -Wclass-memaccess。
        std::memcpy(PayloadOf(outAbi), &inKernel, sizeof(KernelType));
        outAbi->struct_size = sizeof(AbiType);
    }

    /**
     * @brief 快照的零拷贝内核视图；布局由下面的 @c static_assert 逐字段冻结。
     *
     * 不走整块 @c memcpy：@c cbl_push_actor_contact 是逐接触调用，每次复制 37,928 B 会浪费带宽。
     *
     * @warning 这是「同一地址、两种视图」的重解释：只有 @c CblCollisionSnapshot 与内核快照逐位一致、
     *          且保持标准布局/无指针/无虚函数时才成立，并由非 MSVC 的 @c -fno-strict-aliasing 兜底
     *          （见 @c CMake/CBLHelpers.cmake）。不要给 @c CblCollisionSnapshot 加成员函数或指针。
     */
    [[nodiscard]] KernelSnapshot& AsKernelSnapshot(CblCollisionSnapshot& inSnapshot) noexcept
    {
        return reinterpret_cast<KernelSnapshot&>(inSnapshot);
    }

    /** @brief 快照的零拷贝内核只读视图；约束同上一重载。 */
    [[nodiscard]] const KernelSnapshot& AsKernelSnapshot(const CblCollisionSnapshot& inSnapshot) noexcept
    {
        return reinterpret_cast<const KernelSnapshot&>(inSnapshot);
    }

    [[nodiscard]] CblStatus MapStatus(KernelAuthorityError InError) noexcept
    {
        switch (InError)
        {
            case KernelAuthorityError::None:
                return CblStatus_Ok;
            case KernelAuthorityError::NullInput:
                return CblStatus_NullArgument;
            case KernelAuthorityError::CountOverflow:
                return CblStatus_CountOutOfRange;
            case KernelAuthorityError::BufferTooSmall:
                return CblStatus_BufferTooSmall;
            default:
                return CblStatus_InvalidArgument;
        }
    }

    [[nodiscard]] bool IsNull(const void* InPointer) noexcept
    {
        return InPointer == nullptr;
    }

    /**
     * @brief @ref cbl_arbitrate 与 @ref cbl_arbitrate_ex 的公共实现。
     *
     * @param out_report 可空；非空时额外回填内核报告。
     */
    [[nodiscard]] CblStatus ArbitrateCore(const CblAuthorityGrant* in_candidates,
                                          uint32_t in_count,
                                          CblAuthorityGrant* out_sorted,
                                          uint32_t in_capacity,
                                          uint32_t* out_count,
                                          CblArbitrationReport* out_report) noexcept
    {
        if (IsNull(out_count))
        {
            return CblStatus_NullArgument;
        }
        if ((in_count > 0U) && (IsNull(in_candidates) || IsNull(out_sorted)))
        {
            return CblStatus_NullArgument;
        }
        if (in_count > CBL_MAX_ARBITRATION_CANDIDATES)
        {
            return CblStatus_CountOutOfRange;
        }
        if (in_count > in_capacity)
        {
            return CblStatus_BufferTooSmall;
        }
        if ((out_report != nullptr) && (!HasPayload(out_report, sizeof(CblArbitrationReport))))
        {
            return CblStatus_StructSizeMismatch;
        }

        KernelArbitrationReport report{};
        const KernelAuthorityError error{
            Cbl::Kernel::Locomotion::Arbitrate(reinterpret_cast<const KernelAuthorityGrant*>(in_candidates),
                                               static_cast<std::size_t>(in_count),
                                               reinterpret_cast<KernelAuthorityGrant*>(out_sorted),
                                               static_cast<std::size_t>(in_capacity),
                                               report)};

        *out_count = static_cast<uint32_t>(report.AcceptedCount);
        if (out_report != nullptr)
        {
            out_report->struct_size = sizeof(CblArbitrationReport);
            out_report->CandidateCount = report.CandidateCount;
            out_report->AcceptedCount = report.AcceptedCount;
            out_report->RejectedCount = report.RejectedCount;
            out_report->InputTouches = report.InputTouches;
            out_report->ConflictFlags = report.ConflictFlags;
            out_report->DiagnosticFlags = report.DiagnosticFlags;
            out_report->FirstError = static_cast<uint8_t>(report.FirstError);
            for (std::size_t index = 0U; index < 7U; ++index)
            {
                out_report->Reserved0[index] = 0U;
            }
        }
        return MapStatus(error);
    }
}  // namespace

/* ===== 布局冻结：镜像类型逐字段与内核一致 ===== */

#define CBL_ASSERT_MIRROR(AbiType, KernelType)                                                                         \
    static_assert(sizeof(AbiType) == sizeof(KernelType), #AbiType " 的尺寸必须与内核镜像一致");                        \
    static_assert(alignof(AbiType) == alignof(KernelType), #AbiType " 的对齐必须与内核镜像一致");                      \
    static_assert(std::is_trivially_copyable_v<AbiType>, #AbiType " 必须可平凡复制（逐位搬运 / bit_cast 的前提）");    \
    static_assert(std::is_trivially_copyable_v<KernelType>, #KernelType " 必须可平凡复制（逐位搬运 / bit_cast 的前提）")

#define CBL_ASSERT_FIELD(AbiType, KernelType, Field)                                                                   \
    static_assert(offsetof(AbiType, Field) == offsetof(KernelType, Field),                                             \
                  #AbiType "::" #Field " 的偏移必须与内核镜像一致")

#define CBL_ASSERT_ENVELOPE(AbiType, KernelType)                                                                       \
    static_assert(sizeof(AbiType) == sizeof(std::size_t) + sizeof(KernelType),                                         \
                  #AbiType " 的尺寸必须等于 struct_size 头部 + 内核结构体");                                           \
    static_assert(alignof(AbiType) == alignof(KernelType), #AbiType " 的对齐必须与内核镜像一致");                      \
    static_assert(std::is_trivially_copyable_v<AbiType>, #AbiType " 必须可平凡复制（逐位搬运 / bit_cast 的前提）");    \
    static_assert(std::is_trivially_copyable_v<KernelType>, #KernelType " 必须可平凡复制（逐位搬运 / bit_cast 的前提）")

#define CBL_ASSERT_ENVELOPE_FIELD(AbiType, KernelType, Field)                                                          \
    static_assert(offsetof(AbiType, Field) == sizeof(std::size_t) + offsetof(KernelType, Field),                       \
                  #AbiType "::" #Field " 的偏移必须等于头部 + 内核镜像偏移")

CBL_ASSERT_MIRROR(CblCanonicalState, KernelCanonicalState);
CBL_ASSERT_FIELD(CblCanonicalState, KernelCanonicalState, PositionX);
CBL_ASSERT_FIELD(CblCanonicalState, KernelCanonicalState, PositionY);
CBL_ASSERT_FIELD(CblCanonicalState, KernelCanonicalState, PositionZ);
CBL_ASSERT_FIELD(CblCanonicalState, KernelCanonicalState, Speed);
CBL_ASSERT_FIELD(CblCanonicalState, KernelCanonicalState, YawRate);
CBL_ASSERT_FIELD(CblCanonicalState, KernelCanonicalState, MassGram);
CBL_ASSERT_FIELD(CblCanonicalState, KernelCanonicalState, Flags);
CBL_ASSERT_FIELD(CblCanonicalState, KernelCanonicalState, DirectionX);
CBL_ASSERT_FIELD(CblCanonicalState, KernelCanonicalState, DirectionY);
CBL_ASSERT_FIELD(CblCanonicalState, KernelCanonicalState, DirectionZ);
CBL_ASSERT_FIELD(CblCanonicalState, KernelCanonicalState, Reserved);

CBL_ASSERT_MIRROR(CblVelocityVector, KernelVelocityVector);
CBL_ASSERT_FIELD(CblVelocityVector, KernelVelocityVector, X);
CBL_ASSERT_FIELD(CblVelocityVector, KernelVelocityVector, Y);
CBL_ASSERT_FIELD(CblVelocityVector, KernelVelocityVector, Z);

CBL_ASSERT_MIRROR(CblWorkingState, KernelWorkingState);
CBL_ASSERT_FIELD(CblWorkingState, KernelWorkingState, PositionX);
CBL_ASSERT_FIELD(CblWorkingState, KernelWorkingState, PositionY);
CBL_ASSERT_FIELD(CblWorkingState, KernelWorkingState, PositionZ);
CBL_ASSERT_FIELD(CblWorkingState, KernelWorkingState, VelocityX);
CBL_ASSERT_FIELD(CblWorkingState, KernelWorkingState, VelocityY);
CBL_ASSERT_FIELD(CblWorkingState, KernelWorkingState, VelocityZ);
CBL_ASSERT_FIELD(CblWorkingState, KernelWorkingState, PositionResidualX);
CBL_ASSERT_FIELD(CblWorkingState, KernelWorkingState, PositionResidualY);
CBL_ASSERT_FIELD(CblWorkingState, KernelWorkingState, PositionResidualZ);
CBL_ASSERT_FIELD(CblWorkingState, KernelWorkingState, VelocityResidualX);
CBL_ASSERT_FIELD(CblWorkingState, KernelWorkingState, VelocityResidualY);
CBL_ASSERT_FIELD(CblWorkingState, KernelWorkingState, VelocityResidualZ);

CBL_ASSERT_MIRROR(CblImpulseVector, KernelImpulseVector);
CBL_ASSERT_FIELD(CblImpulseVector, KernelImpulseVector, X);
CBL_ASSERT_FIELD(CblImpulseVector, KernelImpulseVector, Y);
CBL_ASSERT_FIELD(CblImpulseVector, KernelImpulseVector, Z);

CBL_ASSERT_MIRROR(CblMediumResponse, KernelMediumResponse);
CBL_ASSERT_FIELD(CblMediumResponse, KernelMediumResponse, Gravity);
CBL_ASSERT_FIELD(CblMediumResponse, KernelMediumResponse, LinearDamping);
CBL_ASSERT_FIELD(CblMediumResponse, KernelMediumResponse, Density);
CBL_ASSERT_FIELD(CblMediumResponse, KernelMediumResponse, DragCoefficient);
CBL_ASSERT_FIELD(CblMediumResponse, KernelMediumResponse, Area);
CBL_ASSERT_FIELD(CblMediumResponse, KernelMediumResponse, LiftCoefficient);
CBL_ASSERT_FIELD(CblMediumResponse, KernelMediumResponse, DisplacedVolumeCubicMeters);
CBL_ASSERT_FIELD(CblMediumResponse, KernelMediumResponse, StaticFriction);
CBL_ASSERT_FIELD(CblMediumResponse, KernelMediumResponse, KineticFriction);
CBL_ASSERT_FIELD(CblMediumResponse, KernelMediumResponse, TransitionSeconds);

CBL_ASSERT_MIRROR(CblTickDelta, KernelTickDelta);
CBL_ASSERT_FIELD(CblTickDelta, KernelTickDelta, Numerator);
CBL_ASSERT_FIELD(CblTickDelta, KernelTickDelta, Denominator);
CBL_ASSERT_FIELD(CblTickDelta, KernelTickDelta, Reserved);

CBL_ASSERT_MIRROR(CblContactKey, KernelContactKey);
CBL_ASSERT_FIELD(CblContactKey, KernelContactKey, ProbeIndex);
CBL_ASSERT_FIELD(CblContactKey, KernelContactKey, PrimitiveId);

CBL_ASSERT_MIRROR(CblContactHot, KernelContactHot);
CBL_ASSERT_FIELD(CblContactHot, KernelContactHot, Key);
CBL_ASSERT_FIELD(CblContactHot, KernelContactHot, NormalX);
CBL_ASSERT_FIELD(CblContactHot, KernelContactHot, NormalY);
CBL_ASSERT_FIELD(CblContactHot, KernelContactHot, NormalZ);
CBL_ASSERT_FIELD(CblContactHot, KernelContactHot, Reserved);
CBL_ASSERT_FIELD(CblContactHot, KernelContactHot, Penetration);
CBL_ASSERT_FIELD(CblContactHot, KernelContactHot, Tau);

CBL_ASSERT_MIRROR(CblContactCold, KernelContactCold);
CBL_ASSERT_FIELD(CblContactCold, KernelContactCold, PointX);
CBL_ASSERT_FIELD(CblContactCold, KernelContactCold, PointY);
CBL_ASSERT_FIELD(CblContactCold, KernelContactCold, PointZ);
CBL_ASSERT_FIELD(CblContactCold, KernelContactCold, SurfaceVelocityX);
CBL_ASSERT_FIELD(CblContactCold, KernelContactCold, SurfaceVelocityY);
CBL_ASSERT_FIELD(CblContactCold, KernelContactCold, SurfaceVelocityZ);
CBL_ASSERT_FIELD(CblContactCold, KernelContactCold, Material);
CBL_ASSERT_FIELD(CblContactCold, KernelContactCold, Flags);
CBL_ASSERT_FIELD(CblContactCold, KernelContactCold, NormalImpulse);
CBL_ASSERT_FIELD(CblContactCold, KernelContactCold, Reserved);

CBL_ASSERT_MIRROR(CblActorContactIndex, KernelActorContactIndex);
CBL_ASSERT_FIELD(CblActorContactIndex, KernelActorContactIndex, FirstContact);
CBL_ASSERT_FIELD(CblActorContactIndex, KernelActorContactIndex, ContactCount);
CBL_ASSERT_FIELD(CblActorContactIndex, KernelActorContactIndex, Flags);
CBL_ASSERT_FIELD(CblActorContactIndex, KernelActorContactIndex, Reserved);

CBL_ASSERT_MIRROR(CblSnapshotCapacity, KernelSnapshotCapacity);
CBL_ASSERT_FIELD(CblSnapshotCapacity, KernelSnapshotCapacity, MaxActors);
CBL_ASSERT_FIELD(CblSnapshotCapacity, KernelSnapshotCapacity, MaxContacts);

CBL_ASSERT_MIRROR(CblCollisionSnapshot, KernelSnapshot);
CBL_ASSERT_FIELD(CblCollisionSnapshot, KernelSnapshot, ContentHash);
CBL_ASSERT_FIELD(CblCollisionSnapshot, KernelSnapshot, Tick);
CBL_ASSERT_FIELD(CblCollisionSnapshot, KernelSnapshot, SchemaVersion);
CBL_ASSERT_FIELD(CblCollisionSnapshot, KernelSnapshot, ActorCount);
CBL_ASSERT_FIELD(CblCollisionSnapshot, KernelSnapshot, Flags);
CBL_ASSERT_FIELD(CblCollisionSnapshot, KernelSnapshot, ContactCount);
CBL_ASSERT_FIELD(CblCollisionSnapshot, KernelSnapshot, Reserved);
CBL_ASSERT_FIELD(CblCollisionSnapshot, KernelSnapshot, ActorIndex);
CBL_ASSERT_FIELD(CblCollisionSnapshot, KernelSnapshot, HotPool);
CBL_ASSERT_FIELD(CblCollisionSnapshot, KernelSnapshot, ColdPool);

CBL_ASSERT_MIRROR(CblTractionBasis, KernelTractionBasis);
CBL_ASSERT_FIELD(CblTractionBasis, KernelTractionBasis, SumWeightRaw);
CBL_ASSERT_FIELD(CblTractionBasis, KernelTractionBasis, SumFrictionWeightRaw);
CBL_ASSERT_FIELD(CblTractionBasis, KernelTractionBasis, ContactCount);
CBL_ASSERT_FIELD(CblTractionBasis, KernelTractionBasis, ParticipantCount);

CBL_ASSERT_MIRROR(CblSupportFrame, KernelSupportFrame);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, NormalX);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, NormalY);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, NormalZ);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, MaxSlopeCosRaw);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, SumWeightRaw);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, ContactCount);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, SupportContactCount);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, Flags);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, TangentUX);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, TangentUY);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, TangentUZ);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, Reserved0);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, TangentVX);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, TangentVY);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, TangentVZ);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, Reserved1);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, OriginX);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, OriginY);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, OriginZ);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, Traction);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, PolygonU);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, PolygonV);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, PolygonAreaRaw);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, Grounded);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, SupportQuality);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, PolygonVertexCount);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, Reaction);
CBL_ASSERT_FIELD(CblSupportFrame, KernelSupportFrame, Reserved3);

CBL_ASSERT_MIRROR(CblSupportPolicy, KernelSupportPolicy);
CBL_ASSERT_FIELD(CblSupportPolicy, KernelSupportPolicy, Reaction);
CBL_ASSERT_FIELD(CblSupportPolicy, KernelSupportPolicy, NormalFromKinematics);
CBL_ASSERT_FIELD(CblSupportPolicy, KernelSupportPolicy, MaxSlopeCosRaw);
CBL_ASSERT_FIELD(CblSupportPolicy, KernelSupportPolicy, MaxStepHeight);
CBL_ASSERT_FIELD(CblSupportPolicy, KernelSupportPolicy, SkinWidth);
CBL_ASSERT_FIELD(CblSupportPolicy, KernelSupportPolicy, HysteresisSteps);
CBL_ASSERT_FIELD(CblSupportPolicy, KernelSupportPolicy, HysteresisDepth);
CBL_ASSERT_FIELD(CblSupportPolicy, KernelSupportPolicy, MaxRecoverySpeed);

CBL_ASSERT_MIRROR(CblSupportContext, KernelSupportContext);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, UpX);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, UpY);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, UpZ);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, Reserved);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, ActorVelocityX);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, ActorVelocityY);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, ActorVelocityZ);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, MaterialFrictionCount);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, MaterialFrictionRaw);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, HasActorVelocity);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, Reserved2);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, Reserved3);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, Reserved4);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, MaterialFrictionSecondaryCount);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, MaterialGrainAxisCount);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, MaterialFrictionSecondaryRaw);
CBL_ASSERT_FIELD(CblSupportContext, KernelSupportContext, MaterialGrainAxisRaw);

CBL_ASSERT_MIRROR(CblLocomotionTimeline, KernelLocomotionTimeline);
CBL_ASSERT_FIELD(CblLocomotionTimeline, KernelLocomotionTimeline, WindupRaw);
CBL_ASSERT_FIELD(CblLocomotionTimeline, KernelLocomotionTimeline, ImpulseRaw);
CBL_ASSERT_FIELD(CblLocomotionTimeline, KernelLocomotionTimeline, SustainRaw);
CBL_ASSERT_FIELD(CblLocomotionTimeline, KernelLocomotionTimeline, RecoveryRaw);

CBL_ASSERT_MIRROR(CblAuthorityGrant, KernelAuthorityGrant);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, ActId);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, Priority);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, BudgetPRaw);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, VMaxRaw);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, Timeline);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, GateMask);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, Flags);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, LinearOwner);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, AngularOwner);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, Gate);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, Accumulate);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, BudgetScope);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, PhaseMask);
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, Reserved);

CBL_ASSERT_MIRROR(CblBudgetPoint, KernelBudgetPoint);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, Key);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, PointX);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, PointY);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, PointZ);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, NormalX);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, NormalY);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, NormalZ);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, FrictionRaw);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, FrictionSecondaryRaw);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, GrainAxisX);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, GrainAxisY);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, GrainAxisZ);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, GateOpen);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, Retained);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, Reserved0);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, NormalForceRaw);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, FrictionForceRaw);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, GeometryValid);

CBL_ASSERT_MIRROR(CblTractionAccount, KernelTractionAccount);
CBL_ASSERT_FIELD(CblTractionAccount, KernelTractionAccount, AvailableRaw);
CBL_ASSERT_FIELD(CblTractionAccount, KernelTractionAccount, ConsumedAccelerationRaw);
CBL_ASSERT_FIELD(CblTractionAccount, KernelTractionAccount, ConsumedSlopeRaw);
CBL_ASSERT_FIELD(CblTractionAccount, KernelTractionAccount, ConsumedLateralRaw);
CBL_ASSERT_FIELD(CblTractionAccount, KernelTractionAccount, ConsumedMediumRaw);
CBL_ASSERT_FIELD(CblTractionAccount, KernelTractionAccount, ConsumedTotalRaw);
CBL_ASSERT_FIELD(CblTractionAccount, KernelTractionAccount, RemainingRaw);
CBL_ASSERT_FIELD(CblTractionAccount, KernelTractionAccount, Flags);

CBL_ASSERT_MIRROR(CblContactBudget, KernelContactBudget);
CBL_ASSERT_FIELD(CblContactBudget, KernelContactBudget, PointCount);
CBL_ASSERT_FIELD(CblContactBudget, KernelContactBudget, ParticipantCount);
CBL_ASSERT_FIELD(CblContactBudget, KernelContactBudget, TotalForceRaw);
CBL_ASSERT_FIELD(CblContactBudget, KernelContactBudget, TractionForceRaw);
CBL_ASSERT_FIELD(CblContactBudget, KernelContactBudget, Model);
CBL_ASSERT_FIELD(CblContactBudget, KernelContactBudget, HasPrevious);
CBL_ASSERT_FIELD(CblContactBudget, KernelContactBudget, Reserved0);
CBL_ASSERT_FIELD(CblContactBudget, KernelContactBudget, Flags);
CBL_ASSERT_FIELD(CblContactBudget, KernelContactBudget, Traction);
CBL_ASSERT_FIELD(CblContactBudget, KernelContactBudget, Points);

CBL_ASSERT_MIRROR(CblContactBudgetConfig, KernelContactBudgetConfig);
CBL_ASSERT_FIELD(CblContactBudgetConfig, KernelContactBudgetConfig, Model);
CBL_ASSERT_FIELD(CblContactBudgetConfig, KernelContactBudgetConfig, Reserved0);
CBL_ASSERT_FIELD(CblContactBudgetConfig, KernelContactBudgetConfig, Reserved1);
CBL_ASSERT_FIELD(CblContactBudgetConfig, KernelContactBudgetConfig, Reserved2);
CBL_ASSERT_FIELD(CblContactBudgetConfig, KernelContactBudgetConfig, MassKilograms);
CBL_ASSERT_FIELD(CblContactBudgetConfig, KernelContactBudgetConfig, Gravity);
CBL_ASSERT_FIELD(CblContactBudgetConfig, KernelContactBudgetConfig, RequestedAcceleration);
CBL_ASSERT_FIELD(CblContactBudgetConfig, KernelContactBudgetConfig, SlopeSinTheta);
CBL_ASSERT_FIELD(CblContactBudgetConfig, KernelContactBudgetConfig, LateralAcceleration);
CBL_ASSERT_FIELD(CblContactBudgetConfig, KernelContactBudgetConfig, MediumDragNewtons);

CBL_ASSERT_MIRROR(CblThrustLimit, KernelThrustLimit);
CBL_ASSERT_FIELD(CblThrustLimit, KernelThrustLimit, ProbeIndex);
CBL_ASSERT_FIELD(CblThrustLimit, KernelThrustLimit, Reserved0);
CBL_ASSERT_FIELD(CblThrustLimit, KernelThrustLimit, MaxForceNewtons);

CBL_ASSERT_MIRROR(CblContactSolveConfig, KernelContactSolveConfig);
CBL_ASSERT_FIELD(CblContactSolveConfig, KernelContactSolveConfig, Budget);
CBL_ASSERT_FIELD(CblContactSolveConfig, KernelContactSolveConfig, DeltaSeconds);
CBL_ASSERT_FIELD(CblContactSolveConfig, KernelContactSolveConfig, PowerBudgetWatts);
CBL_ASSERT_FIELD(CblContactSolveConfig, KernelContactSolveConfig, ComX);
CBL_ASSERT_FIELD(CblContactSolveConfig, KernelContactSolveConfig, ComY);
CBL_ASSERT_FIELD(CblContactSolveConfig, KernelContactSolveConfig, ComZ);
CBL_ASSERT_FIELD(CblContactSolveConfig, KernelContactSolveConfig, DefaultMaxForceNewtons);
CBL_ASSERT_FIELD(CblContactSolveConfig, KernelContactSolveConfig, Kind);
CBL_ASSERT_FIELD(CblContactSolveConfig, KernelContactSolveConfig, Phase);
CBL_ASSERT_FIELD(CblContactSolveConfig, KernelContactSolveConfig, Reserved0);
CBL_ASSERT_FIELD(CblContactSolveConfig, KernelContactSolveConfig, Reserved1);

CBL_ASSERT_MIRROR(CblContactWrench, KernelContactWrench);
CBL_ASSERT_FIELD(CblContactWrench, KernelContactWrench, J);
CBL_ASSERT_FIELD(CblContactWrench, KernelContactWrench, T);
CBL_ASSERT_FIELD(CblContactWrench, KernelContactWrench, JActive);
CBL_ASSERT_FIELD(CblContactWrench, KernelContactWrench, TActive);
CBL_ASSERT_FIELD(CblContactWrench, KernelContactWrench, JPassive);
CBL_ASSERT_FIELD(CblContactWrench, KernelContactWrench, TPassive);

CBL_ASSERT_MIRROR(CblContactLedger, KernelContactLedger);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, TotalImpulse);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, ActiveImpulse);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, PassiveImpulse);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, TotalTorque);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, ProjectedScale);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, EnergyDeltaJoules);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, PassiveEnergyDeltaJoules);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, ContactCount);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, AppliedCount);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, FrictionSaturatedCount);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, ActuatorSaturatedCount);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, Flags);
CBL_ASSERT_FIELD(CblContactLedger, KernelContactLedger, Reserved0);

CBL_ASSERT_ENVELOPE(CblStepInput, KernelStepInput);
CBL_ASSERT_ENVELOPE_FIELD(CblStepInput, KernelStepInput, State);
CBL_ASSERT_ENVELOPE_FIELD(CblStepInput, KernelStepInput, Working);
CBL_ASSERT_ENVELOPE_FIELD(CblStepInput, KernelStepInput, Delta);
CBL_ASSERT_ENVELOPE_FIELD(CblStepInput, KernelStepInput, Impulse);
CBL_ASSERT_ENVELOPE_FIELD(CblStepInput, KernelStepInput, SustainedImpulse);
CBL_ASSERT_ENVELOPE_FIELD(CblStepInput, KernelStepInput, Medium);
CBL_ASSERT_ENVELOPE_FIELD(CblStepInput, KernelStepInput, PowerBudgetWatts);
CBL_ASSERT_ENVELOPE_FIELD(CblStepInput, KernelStepInput, StepIndex);

CBL_ASSERT_ENVELOPE(CblStepResult, KernelStepResult);
CBL_ASSERT_ENVELOPE_FIELD(CblStepResult, KernelStepResult, State);
CBL_ASSERT_ENVELOPE_FIELD(CblStepResult, KernelStepResult, Working);
CBL_ASSERT_ENVELOPE_FIELD(CblStepResult, KernelStepResult, EffectiveVelocity);

CBL_ASSERT_ENVELOPE(CblContactSolveInput, KernelContactSolveInput);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, Snapshot);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, PreviousSnapshot);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, ActorIndex);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, PreviousActorIndex);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, Grants);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, GrantCount);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, Reserved0);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, Limits);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, LimitCount);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, Reserved1);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, Reserved2);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, Reserved3);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, Frame);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, Support);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, Context);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, Velocity);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, BaseImpulse);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveInput, KernelContactSolveInput, Config);

CBL_ASSERT_ENVELOPE(CblContactSolveResult, KernelContactSolveResult);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveResult, KernelContactSolveResult, Budget);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveResult, KernelContactSolveResult, Wrench);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveResult, KernelContactSolveResult, Ledger);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveResult, KernelContactSolveResult, JActive);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveResult, KernelContactSolveResult, JPassive);
CBL_ASSERT_ENVELOPE_FIELD(CblContactSolveResult, KernelContactSolveResult, JInt);

CBL_ASSERT_ENVELOPE(CblArbitrationReport, KernelArbitrationReport);
CBL_ASSERT_ENVELOPE_FIELD(CblArbitrationReport, KernelArbitrationReport, CandidateCount);
CBL_ASSERT_ENVELOPE_FIELD(CblArbitrationReport, KernelArbitrationReport, AcceptedCount);
CBL_ASSERT_ENVELOPE_FIELD(CblArbitrationReport, KernelArbitrationReport, RejectedCount);
CBL_ASSERT_ENVELOPE_FIELD(CblArbitrationReport, KernelArbitrationReport, InputTouches);
CBL_ASSERT_ENVELOPE_FIELD(CblArbitrationReport, KernelArbitrationReport, ConflictFlags);
CBL_ASSERT_ENVELOPE_FIELD(CblArbitrationReport, KernelArbitrationReport, DiagnosticFlags);
CBL_ASSERT_ENVELOPE_FIELD(CblArbitrationReport, KernelArbitrationReport, FirstError);

#undef CBL_ASSERT_MIRROR
#undef CBL_ASSERT_FIELD
#undef CBL_ASSERT_ENVELOPE
#undef CBL_ASSERT_ENVELOPE_FIELD

/* ===== ABI 常量与枚举锁 =====
   布局断言只覆盖结构体；常量、量子与枚举取值若漂移，C 侧不会编译失败，只会在运行期静默错位。
   下面两节把两侧绑在一起。 */
#define CBL_ASSERT_CONSTANT(CConstant, KernelValue)                                                                    \
    static_assert((CConstant) == (KernelValue), #CConstant " 必须与内核常量一致")

CBL_ASSERT_CONSTANT(CBL_DEFAULT_MAX_ACTORS, Cbl::Kernel::Contacts::DefaultMaxActors);
CBL_ASSERT_CONSTANT(CBL_DEFAULT_MAX_CONTACTS, Cbl::Kernel::Contacts::DefaultMaxContacts);
CBL_ASSERT_CONSTANT(CBL_MAX_CONTACTS_PER_ACTOR, Cbl::Kernel::Contacts::MaxContactsPerActor);
CBL_ASSERT_CONSTANT(CBL_MAX_SUPPORT_CONTACTS, Cbl::Kernel::Contacts::MaxSupportContacts);
CBL_ASSERT_CONSTANT(CBL_MAX_SUPPORT_POLYGON_VERTICES, Cbl::Kernel::Contacts::MaxSupportPolygonVertices);
CBL_ASSERT_CONSTANT(CBL_MAX_ARBITRATION_CANDIDATES, Cbl::Kernel::Locomotion::MaxArbitrationCandidates);
CBL_ASSERT_CONSTANT(CBL_SNAPSHOT_SCHEMA_VERSION, Cbl::Kernel::Contacts::CollisionSnapshotSchemaVersion);
CBL_ASSERT_CONSTANT(CBL_POSITION_SCALE, Cbl::Kernel::Math::PositionScale);
CBL_ASSERT_CONSTANT(CBL_SPEED_SCALE, Cbl::Kernel::Math::SpeedScale);
CBL_ASSERT_CONSTANT(CBL_DIRECTION_SCALE, Cbl::Kernel::Math::DirectionScale);
CBL_ASSERT_CONSTANT(CBL_MASS_SCALE, Cbl::Kernel::Math::MassScale);
CBL_ASSERT_CONSTANT(CBL_IMPULSE_SCALE, Cbl::Kernel::Math::ImpulseScale);
CBL_ASSERT_CONSTANT(CBL_POWER_SCALE, Cbl::Kernel::Math::PowerScale);
CBL_ASSERT_CONSTANT(CBL_FORCE_SCALE, Cbl::Kernel::Contacts::ForceScale);
CBL_ASSERT_CONSTANT(CBL_TAU_SCALE, Cbl::Kernel::Contacts::TauScale);
CBL_ASSERT_CONSTANT(CBL_TIMELINE_SCALE, Cbl::Kernel::Locomotion::TimelineScale);

#undef CBL_ASSERT_CONSTANT

#define CBL_ASSERT_ENUM(CMirror, KernelEnum, Enumerator)                                                               \
    static_assert(static_cast<long long>(CMirror) == static_cast<long long>(KernelEnum::Enumerator),                   \
                  #CMirror " 必须与内核枚举 " #Enumerator " 一致")

CBL_ASSERT_ENUM(CblContactKind_FootToe, Cbl::Kernel::Contacts::ContactKind, FootToe);
CBL_ASSERT_ENUM(CblContactKind_FootHeel, Cbl::Kernel::Contacts::ContactKind, FootHeel);
CBL_ASSERT_ENUM(CblContactKind_Hand, Cbl::Kernel::Contacts::ContactKind, Hand);
CBL_ASSERT_ENUM(CblContactKind_Knee, Cbl::Kernel::Contacts::ContactKind, Knee);
CBL_ASSERT_ENUM(CblContactKind_Hip, Cbl::Kernel::Contacts::ContactKind, Hip);
CBL_ASSERT_ENUM(CblContactKind_Tail, Cbl::Kernel::Contacts::ContactKind, Tail);
CBL_ASSERT_ENUM(CblContactKind_Anchor, Cbl::Kernel::Contacts::ContactKind, Anchor);
CBL_ASSERT_ENUM(CblContactKind_Water, Cbl::Kernel::Contacts::ContactKind, Water);
CBL_ASSERT_ENUM(CblContactKind_Wall, Cbl::Kernel::Contacts::ContactKind, Wall);
CBL_ASSERT_ENUM(CblContactKind_OneWay, Cbl::Kernel::Contacts::ContactKind, OneWay);

CBL_ASSERT_ENUM(CblSurfaceFlag_None, Cbl::Kernel::Contacts::SurfaceFlag, None);
CBL_ASSERT_ENUM(CblSurfaceFlag_OneWay, Cbl::Kernel::Contacts::SurfaceFlag, OneWay);
CBL_ASSERT_ENUM(CblSurfaceFlag_Dynamic, Cbl::Kernel::Contacts::SurfaceFlag, Dynamic);
CBL_ASSERT_ENUM(CblSurfaceFlag_Slippery, Cbl::Kernel::Contacts::SurfaceFlag, Slippery);
CBL_ASSERT_ENUM(CblSurfaceFlag_SupportCapable, Cbl::Kernel::Contacts::SurfaceFlag, SupportCapable);

CBL_ASSERT_ENUM(CblSupportReaction_None, Cbl::Kernel::Contacts::SupportReaction, None);
CBL_ASSERT_ENUM(CblSupportReaction_Impulse, Cbl::Kernel::Contacts::SupportReaction, Impulse);
CBL_ASSERT_ENUM(CblSupportReaction_Attract, Cbl::Kernel::Contacts::SupportReaction, Attract);

CBL_ASSERT_ENUM(CblSupportQuality_Unsupported, Cbl::Kernel::Contacts::SupportQuality, Unsupported);
CBL_ASSERT_ENUM(CblSupportQuality_Dynamic, Cbl::Kernel::Contacts::SupportQuality, Dynamic);
CBL_ASSERT_ENUM(CblSupportQuality_Stable, Cbl::Kernel::Contacts::SupportQuality, Stable);
CBL_ASSERT_ENUM(CblSupportQuality_Marginal, Cbl::Kernel::Contacts::SupportQuality, Marginal);

CBL_ASSERT_ENUM(CblSupportFlag_None, Cbl::Kernel::Contacts::SupportFlag, None);
CBL_ASSERT_ENUM(CblSupportFlag_ConeClamped, Cbl::Kernel::Contacts::SupportFlag, ConeClamped);
CBL_ASSERT_ENUM(CblSupportFlag_Retained, Cbl::Kernel::Contacts::SupportFlag, Retained);
CBL_ASSERT_ENUM(CblSupportFlag_OneWayGated, Cbl::Kernel::Contacts::SupportFlag, OneWayGated);
CBL_ASSERT_ENUM(CblSupportFlag_SlopeRejected, Cbl::Kernel::Contacts::SupportFlag, SlopeRejected);
CBL_ASSERT_ENUM(CblSupportFlag_DynamicSurface, Cbl::Kernel::Contacts::SupportFlag, DynamicSurface);
CBL_ASSERT_ENUM(CblSupportFlag_Slippery, Cbl::Kernel::Contacts::SupportFlag, Slippery);
CBL_ASSERT_ENUM(CblSupportFlag_NotSupportCapable, Cbl::Kernel::Contacts::SupportFlag, NotSupportCapable);
CBL_ASSERT_ENUM(CblSupportFlag_PolygonDegenerate, Cbl::Kernel::Contacts::SupportFlag, PolygonDegenerate);
CBL_ASSERT_ENUM(CblSupportFlag_HysteresisStepsClamped, Cbl::Kernel::Contacts::SupportFlag, HysteresisStepsClamped);
CBL_ASSERT_ENUM(CblSupportFlag_IdentityFriction, Cbl::Kernel::Contacts::SupportFlag, IdentityFriction);
CBL_ASSERT_ENUM(CblSupportFlag_MissingActorVelocity, Cbl::Kernel::Contacts::SupportFlag, MissingActorVelocity);

CBL_ASSERT_ENUM(CblBudgetModel_StaticallyDeterminate, Cbl::Kernel::Contacts::BudgetModel, StaticallyDeterminate);
CBL_ASSERT_ENUM(CblBudgetModel_LoadShare, Cbl::Kernel::Contacts::BudgetModel, LoadShare);
CBL_ASSERT_ENUM(CblBudgetModel_Equilibrium, Cbl::Kernel::Contacts::BudgetModel, Equilibrium);

CBL_ASSERT_ENUM(CblBudgetFlag_None, Cbl::Kernel::Contacts::BudgetFlag, None);
CBL_ASSERT_ENUM(CblBudgetFlag_IdentityFriction, Cbl::Kernel::Contacts::BudgetFlag, IdentityFriction);
CBL_ASSERT_ENUM(CblBudgetFlag_MissingActorVelocity, Cbl::Kernel::Contacts::BudgetFlag, MissingActorVelocity);
CBL_ASSERT_ENUM(CblBudgetFlag_OneWayGated, Cbl::Kernel::Contacts::BudgetFlag, OneWayGated);
CBL_ASSERT_ENUM(CblBudgetFlag_HysteresisDeferred, Cbl::Kernel::Contacts::BudgetFlag, HysteresisDeferred);
CBL_ASSERT_ENUM(CblBudgetFlag_TractionOverBudget, Cbl::Kernel::Contacts::BudgetFlag, TractionOverBudget);
CBL_ASSERT_ENUM(CblBudgetFlag_InvalidModel, Cbl::Kernel::Contacts::BudgetFlag, InvalidModel);
CBL_ASSERT_ENUM(CblBudgetFlag_NoParticipants, Cbl::Kernel::Contacts::BudgetFlag, NoParticipants);
CBL_ASSERT_ENUM(CblBudgetFlag_NotSupportCapable, Cbl::Kernel::Contacts::BudgetFlag, NotSupportCapable);
CBL_ASSERT_ENUM(CblBudgetFlag_NormalRejected, Cbl::Kernel::Contacts::BudgetFlag, NormalRejected);
CBL_ASSERT_ENUM(CblBudgetFlag_TractionUpperBound, Cbl::Kernel::Contacts::BudgetFlag, TractionUpperBound);
CBL_ASSERT_ENUM(CblBudgetFlag_MaterialTableMissing, Cbl::Kernel::Contacts::BudgetFlag, MaterialTableMissing);
CBL_ASSERT_ENUM(CblBudgetFlag_MaterialIndexOutOfRange, Cbl::Kernel::Contacts::BudgetFlag, MaterialIndexOutOfRange);

CBL_ASSERT_ENUM(CblContactSolveFlag_None, Cbl::Kernel::Contacts::ContactSolveFlag, None);
CBL_ASSERT_ENUM(CblContactSolveFlag_NoContacts, Cbl::Kernel::Contacts::ContactSolveFlag, NoContacts);
CBL_ASSERT_ENUM(CblContactSolveFlag_NoParticipants, Cbl::Kernel::Contacts::ContactSolveFlag, NoParticipants);
CBL_ASSERT_ENUM(CblContactSolveFlag_FrictionSaturated, Cbl::Kernel::Contacts::ContactSolveFlag, FrictionSaturated);
CBL_ASSERT_ENUM(CblContactSolveFlag_ActuatorSaturated, Cbl::Kernel::Contacts::ContactSolveFlag, ActuatorSaturated);
CBL_ASSERT_ENUM(CblContactSolveFlag_EnergyProjected, Cbl::Kernel::Contacts::ContactSolveFlag, EnergyProjected);
CBL_ASSERT_ENUM(CblContactSolveFlag_GateClosed, Cbl::Kernel::Contacts::ContactSolveFlag, GateClosed);
CBL_ASSERT_ENUM(CblContactSolveFlag_NoSupportFrame, Cbl::Kernel::Contacts::ContactSolveFlag, NoSupportFrame);
CBL_ASSERT_ENUM(CblContactSolveFlag_NonFiniteRejected, Cbl::Kernel::Contacts::ContactSolveFlag, NonFiniteRejected);
CBL_ASSERT_ENUM(CblContactSolveFlag_EquilibriumActive, Cbl::Kernel::Contacts::ContactSolveFlag, EquilibriumActive);
CBL_ASSERT_ENUM(CblContactSolveFlag_EquilibriumFallback, Cbl::Kernel::Contacts::ContactSolveFlag, EquilibriumFallback);

CBL_ASSERT_ENUM(CblSnapshotFlag_None, Cbl::Kernel::Contacts::SnapshotFlag, None);
CBL_ASSERT_ENUM(CblSnapshotFlag_Truncated, Cbl::Kernel::Contacts::SnapshotFlag, Truncated);
CBL_ASSERT_ENUM(CblSnapshotFlag_HasStableIds, Cbl::Kernel::Contacts::SnapshotFlag, HasStableIds);
CBL_ASSERT_ENUM(CblSnapshotFlag_CorruptIndex, Cbl::Kernel::Contacts::SnapshotFlag, CorruptIndex);

CBL_ASSERT_ENUM(CblOwnerKind_None, Cbl::Kernel::Locomotion::OwnerKind, None);
CBL_ASSERT_ENUM(CblOwnerKind_ActId, Cbl::Kernel::Locomotion::OwnerKind, ActId);
CBL_ASSERT_ENUM(CblOwnerKind_Player, Cbl::Kernel::Locomotion::OwnerKind, Player);
CBL_ASSERT_ENUM(CblOwnerKind_AI, Cbl::Kernel::Locomotion::OwnerKind, AI);
CBL_ASSERT_ENUM(CblOwnerKind_External, Cbl::Kernel::Locomotion::OwnerKind, External);

CBL_ASSERT_ENUM(CblAccumulateMode_Override, Cbl::Kernel::Locomotion::AccumulateMode, Override);
CBL_ASSERT_ENUM(CblAccumulateMode_Additive, Cbl::Kernel::Locomotion::AccumulateMode, Additive);
CBL_ASSERT_ENUM(CblAccumulateMode_Set, Cbl::Kernel::Locomotion::AccumulateMode, Set);
CBL_ASSERT_ENUM(CblAccumulateMode_Ignore, Cbl::Kernel::Locomotion::AccumulateMode, Ignore);

CBL_ASSERT_ENUM(CblOwnerBudget_Own, Cbl::Kernel::Locomotion::OwnerBudget, Own);
CBL_ASSERT_ENUM(CblOwnerBudget_SharedAir, Cbl::Kernel::Locomotion::OwnerBudget, SharedAir);
CBL_ASSERT_ENUM(CblOwnerBudget_VMaxOnly, Cbl::Kernel::Locomotion::OwnerBudget, VMaxOnly);
CBL_ASSERT_ENUM(CblOwnerBudget_None, Cbl::Kernel::Locomotion::OwnerBudget, None);

CBL_ASSERT_ENUM(CblGateKind_Respect, Cbl::Kernel::Locomotion::GateKind, Respect);
CBL_ASSERT_ENUM(CblGateKind_Always, Cbl::Kernel::Locomotion::GateKind, Always);

CBL_ASSERT_ENUM(CblTimelinePhase_Windup, Cbl::Kernel::Locomotion::TimelinePhase, Windup);
CBL_ASSERT_ENUM(CblTimelinePhase_Impulse, Cbl::Kernel::Locomotion::TimelinePhase, Impulse);
CBL_ASSERT_ENUM(CblTimelinePhase_Sustain, Cbl::Kernel::Locomotion::TimelinePhase, Sustain);
CBL_ASSERT_ENUM(CblTimelinePhase_Recovery, Cbl::Kernel::Locomotion::TimelinePhase, Recovery);

CBL_ASSERT_ENUM(CblAuthorityFlag_None, Cbl::Kernel::Locomotion::AuthorityFlag, None);
CBL_ASSERT_ENUM(CblAuthorityFlag_HasTimeline, Cbl::Kernel::Locomotion::AuthorityFlag, HasTimeline);

CBL_ASSERT_ENUM(CblAuthorityConflict_None, Cbl::Kernel::Locomotion::AuthorityConflict, None);
CBL_ASSERT_ENUM(CblAuthorityConflict_DuplicateActId, Cbl::Kernel::Locomotion::AuthorityConflict, DuplicateActId);
CBL_ASSERT_ENUM(CblAuthorityConflict_DuplicateLinearOwner,
                Cbl::Kernel::Locomotion::AuthorityConflict,
                DuplicateLinearOwner);
CBL_ASSERT_ENUM(CblAuthorityConflict_RejectedInvalid, Cbl::Kernel::Locomotion::AuthorityConflict, RejectedInvalid);
CBL_ASSERT_ENUM(CblAuthorityConflict_ThrustCancelled, Cbl::Kernel::Locomotion::AuthorityConflict, ThrustCancelled);

CBL_ASSERT_ENUM(CblAuthorityDiagnostic_None, Cbl::Kernel::Locomotion::AuthorityDiagnostic, None);
CBL_ASSERT_ENUM(CblAuthorityDiagnostic_PriorityOutOfBand,
                Cbl::Kernel::Locomotion::AuthorityDiagnostic,
                PriorityOutOfBand);

CBL_ASSERT_ENUM(CblPushResult_Added, Cbl::Kernel::Contacts::ContactPushResult, Added);
CBL_ASSERT_ENUM(CblPushResult_Replaced, Cbl::Kernel::Contacts::ContactPushResult, Replaced);
CBL_ASSERT_ENUM(CblPushResult_Rejected, Cbl::Kernel::Contacts::ContactPushResult, Rejected);
CBL_ASSERT_ENUM(CblPushResult_PoolFull, Cbl::Kernel::Contacts::ContactPushResult, PoolFull);
CBL_ASSERT_ENUM(CblPushResult_InvalidActor, Cbl::Kernel::Contacts::ContactPushResult, InvalidActor);

#undef CBL_ASSERT_ENUM

/* ===== ABI 函数实现 ===== */

extern "C"
{
    uint32_t CBL_CALL cbl_get_abi_version(void)
    {
        return CBL_ABI_VERSION_CURRENT;
    }

    CblStatus CBL_CALL cbl_check_abi_version(uint32_t in_host_abi_version)
    {
        const uint32_t hostMajor{in_host_abi_version >> 16U};
        if (hostMajor != static_cast<uint32_t>(CBL_ABI_VERSION_MAJOR))
        {
            return CblStatus_AbiVersionMismatch;
        }
        return CblStatus_Ok;
    }

    uint32_t CBL_CALL cbl_get_struct_size(uint32_t in_kind)
    {
        switch (static_cast<CblStructKind>(in_kind))
        {
            case CblStructKind_CanonicalState:
                return static_cast<uint32_t>(sizeof(CblCanonicalState));
            case CblStructKind_WorkingState:
                return static_cast<uint32_t>(sizeof(CblWorkingState));
            case CblStructKind_VelocityVector:
                return static_cast<uint32_t>(sizeof(CblVelocityVector));
            case CblStructKind_ImpulseVector:
                return static_cast<uint32_t>(sizeof(CblImpulseVector));
            case CblStructKind_MediumResponse:
                return static_cast<uint32_t>(sizeof(CblMediumResponse));
            case CblStructKind_TickDelta:
                return static_cast<uint32_t>(sizeof(CblTickDelta));
            case CblStructKind_StepInput:
                return static_cast<uint32_t>(sizeof(CblStepInput));
            case CblStructKind_StepResult:
                return static_cast<uint32_t>(sizeof(CblStepResult));
            case CblStructKind_ContactKey:
                return static_cast<uint32_t>(sizeof(CblContactKey));
            case CblStructKind_ContactHot:
                return static_cast<uint32_t>(sizeof(CblContactHot));
            case CblStructKind_ContactCold:
                return static_cast<uint32_t>(sizeof(CblContactCold));
            case CblStructKind_ActorContactIndex:
                return static_cast<uint32_t>(sizeof(CblActorContactIndex));
            case CblStructKind_SnapshotCapacity:
                return static_cast<uint32_t>(sizeof(CblSnapshotCapacity));
            case CblStructKind_CollisionSnapshot:
                return static_cast<uint32_t>(sizeof(CblCollisionSnapshot));
            case CblStructKind_TractionBasis:
                return static_cast<uint32_t>(sizeof(CblTractionBasis));
            case CblStructKind_SupportFrame:
                return static_cast<uint32_t>(sizeof(CblSupportFrame));
            case CblStructKind_SupportPolicy:
                return static_cast<uint32_t>(sizeof(CblSupportPolicy));
            case CblStructKind_SupportContext:
                return static_cast<uint32_t>(sizeof(CblSupportContext));
            case CblStructKind_LocomotionTimeline:
                return static_cast<uint32_t>(sizeof(CblLocomotionTimeline));
            case CblStructKind_AuthorityGrant:
                return static_cast<uint32_t>(sizeof(CblAuthorityGrant));
            case CblStructKind_ArbitrationReport:
                return static_cast<uint32_t>(sizeof(CblArbitrationReport));
            case CblStructKind_BudgetPoint:
                return static_cast<uint32_t>(sizeof(CblBudgetPoint));
            case CblStructKind_TractionAccount:
                return static_cast<uint32_t>(sizeof(CblTractionAccount));
            case CblStructKind_ContactBudget:
                return static_cast<uint32_t>(sizeof(CblContactBudget));
            case CblStructKind_ContactBudgetConfig:
                return static_cast<uint32_t>(sizeof(CblContactBudgetConfig));
            case CblStructKind_ThrustLimit:
                return static_cast<uint32_t>(sizeof(CblThrustLimit));
            case CblStructKind_ContactSolveConfig:
                return static_cast<uint32_t>(sizeof(CblContactSolveConfig));
            case CblStructKind_ContactWrench:
                return static_cast<uint32_t>(sizeof(CblContactWrench));
            case CblStructKind_ContactLedger:
                return static_cast<uint32_t>(sizeof(CblContactLedger));
            case CblStructKind_ContactSolveInput:
                return static_cast<uint32_t>(sizeof(CblContactSolveInput));
            case CblStructKind_ContactSolveResult:
                return static_cast<uint32_t>(sizeof(CblContactSolveResult));
            case CblStructKind_Count:
            default:
                return 0U;
        }
    }

    uint64_t CBL_CALL cbl_snapshot_bytes(uint32_t in_max_actors, uint32_t in_max_contacts)
    {
        // 容量为 0 时快照不可用（内核模板同样静态断言拒绝），返回 0 而非假尺寸。
        if ((in_max_actors == 0U) || (in_max_contacts == 0U))
        {
            return 0U;
        }
        return Cbl::Kernel::Contacts::GetSnapshotBytesFor(in_max_actors, in_max_contacts);
    }

    uint64_t CBL_CALL cbl_default_snapshot_bytes(void)
    {
        return static_cast<uint64_t>(sizeof(CblCollisionSnapshot));
    }

    CblStatus CBL_CALL cbl_step(const CblStepInput* in_input, CblStepResult* out_result)
    {
        if (IsNull(in_input) || IsNull(out_result))
        {
            return CblStatus_NullArgument;
        }
        KernelStepInput input{};
        if (!LoadEnvelope(in_input, input))
        {
            return CblStatus_StructSizeMismatch;
        }
        if (!HasPayload(out_result, sizeof(CblStepResult)))
        {
            return CblStatus_StructSizeMismatch;
        }
        const KernelStepResult result{Cbl::Kernel::Physics::Step(input)};
        StoreEnvelope(result, out_result);
        return CblStatus_Ok;
    }

    CblStatus CBL_CALL cbl_step_authorized(const CblStepInput* in_input, CblStepResult* out_result)
    {
        if (IsNull(in_input) || IsNull(out_result))
        {
            return CblStatus_NullArgument;
        }
        KernelStepInput input{};
        if (!LoadEnvelope(in_input, input))
        {
            return CblStatus_StructSizeMismatch;
        }
        if (!HasPayload(out_result, sizeof(CblStepResult)))
        {
            return CblStatus_StructSizeMismatch;
        }
        const KernelStepResult result{Cbl::Kernel::Physics::StepAuthorized(input)};
        StoreEnvelope(result, out_result);
        return CblStatus_Ok;
    }

    CblStatus CBL_CALL cbl_step_with_contacts(const CblStepInput* in_step,
                                              const CblContactSolveInput* in_solve,
                                              CblStepResult* out_result)
    {
        if (IsNull(in_step) || IsNull(in_solve) || IsNull(out_result))
        {
            return CblStatus_NullArgument;
        }
        KernelStepInput step{};
        if (!LoadEnvelope(in_step, step))
        {
            return CblStatus_StructSizeMismatch;
        }
        KernelContactSolveInput solve{};
        if (!LoadEnvelope(in_solve, solve))
        {
            return CblStatus_StructSizeMismatch;
        }
        if (!HasPayload(out_result, sizeof(CblStepResult)))
        {
            return CblStatus_StructSizeMismatch;
        }
        const KernelStepResult result{Cbl::Kernel::Contacts::StepWithContacts(step, solve)};
        StoreEnvelope(result, out_result);
        return CblStatus_Ok;
    }

    CblStatus CBL_CALL cbl_solve_contacts(const CblContactSolveInput* in_input, CblContactSolveResult* out_result)
    {
        if (IsNull(in_input) || IsNull(out_result))
        {
            return CblStatus_NullArgument;
        }
        KernelContactSolveInput input{};
        if (!LoadEnvelope(in_input, input))
        {
            return CblStatus_StructSizeMismatch;
        }
        if (!HasPayload(out_result, sizeof(CblContactSolveResult)))
        {
            return CblStatus_StructSizeMismatch;
        }
        const KernelContactSolveResult result{Cbl::Kernel::Contacts::SolveContacts(input)};
        StoreEnvelope(result, out_result);
        return CblStatus_Ok;
    }

    CblStatus CBL_CALL cbl_aggregate_support(const CblContactHot* in_current_hot,
                                             const CblContactCold* in_current_cold,
                                             uint32_t in_current_count,
                                             const CblContactHot* in_previous_hot,
                                             const CblContactCold* in_previous_cold,
                                             uint32_t in_previous_count,
                                             const CblSupportPolicy* in_policy,
                                             const CblSupportContext* in_context,
                                             CblSupportFrame* out_frame)
    {
        if (IsNull(in_policy) || IsNull(out_frame))
        {
            return CblStatus_NullArgument;
        }
        if ((in_current_count > CBL_MAX_SUPPORT_CONTACTS) || (in_previous_count > CBL_MAX_SUPPORT_CONTACTS))
        {
            return CblStatus_CountOutOfRange;
        }
        if ((in_current_count > 0U) && (IsNull(in_current_hot) || IsNull(in_current_cold)))
        {
            return CblStatus_NullArgument;
        }
        if ((in_previous_count > 0U) && (IsNull(in_previous_hot) || IsNull(in_previous_cold)))
        {
            return CblStatus_NullArgument;
        }

        // 同 ReadPayload：bit_cast 而非 memcpy，避开 GCC 的 -Wclass-memaccess。
        const KernelSupportPolicy policy{std::bit_cast<KernelSupportPolicy>(*in_policy)};
        const KernelSupportContext context{in_context != nullptr ? std::bit_cast<KernelSupportContext>(*in_context)
                                                                 : KernelSupportContext{}};

        const Cbl::Kernel::Contacts::ActorContacts current{reinterpret_cast<const KernelContactHot*>(in_current_hot),
                                                           reinterpret_cast<const KernelContactCold*>(in_current_cold),
                                                           in_current_count};
        const Cbl::Kernel::Contacts::ActorContacts previous{
            reinterpret_cast<const KernelContactHot*>(in_previous_hot),
            reinterpret_cast<const KernelContactCold*>(in_previous_cold),
            in_previous_count};

        KernelSupportFrame frame{};
        // Grounded 已写入 frame，返回值只是便于分支；这里刻意忽略。
        const bool Grounded{Cbl::Kernel::Contacts::AggregateSupport(current, previous, policy, frame, context)};
        (void)Grounded;
        // bit_cast 而非 memcpy：目标虽是 ABI 镜像（可平凡复制），统一走 bit_cast 消除裸内存写入。
        *out_frame = std::bit_cast<CblSupportFrame>(frame);
        return CblStatus_Ok;
    }

    CblStatus CBL_CALL cbl_arbitrate(const CblAuthorityGrant* in_candidates,
                                     uint32_t in_count,
                                     CblAuthorityGrant* out_sorted,
                                     uint32_t in_capacity,
                                     uint32_t* out_count)
    {
        return ArbitrateCore(in_candidates, in_count, out_sorted, in_capacity, out_count, nullptr);
    }

    CblStatus CBL_CALL cbl_arbitrate_ex(const CblAuthorityGrant* in_candidates,
                                        uint32_t in_count,
                                        CblAuthorityGrant* out_sorted,
                                        uint32_t in_capacity,
                                        uint32_t* out_count,
                                        CblArbitrationReport* out_report)
    {
        if (IsNull(out_report))
        {
            return CblStatus_NullArgument;
        }
        return ArbitrateCore(in_candidates, in_count, out_sorted, in_capacity, out_count, out_report);
    }

    uint64_t CBL_CALL cbl_hash_state(const CblCanonicalState* in_state, uint64_t in_seed)
    {
        if (IsNull(in_state))
        {
            return 0U;
        }
        // 同 ReadPayload：bit_cast 而非 memcpy，避开 GCC 的 -Wclass-memaccess。
        const KernelCanonicalState state{std::bit_cast<KernelCanonicalState>(*in_state)};
        return Cbl::Kernel::Replay::HashState(state, in_seed);
    }

    uint64_t CBL_CALL cbl_hash_snapshot(const CblCollisionSnapshot* in_snapshot, uint64_t in_seed)
    {
        if (IsNull(in_snapshot))
        {
            return 0U;
        }
        return Cbl::Kernel::Contacts::ComputeContentHash(AsKernelSnapshot(*in_snapshot), in_seed);
    }

    CblStatus CBL_CALL cbl_validate_snapshot(const CblCollisionSnapshot* in_snapshot)
    {
        if (IsNull(in_snapshot))
        {
            return CblStatus_NullArgument;
        }
        const Cbl::Kernel::Contacts::SnapshotError error{
            Cbl::Kernel::Contacts::ValidateSnapshot(AsKernelSnapshot(*in_snapshot))};
        return (error == Cbl::Kernel::Contacts::SnapshotError::None) ? CblStatus_Ok : CblStatus_InvalidArgument;
    }

    CblStatus CBL_CALL cbl_reset_snapshot(CblCollisionSnapshot* in_out_snapshot)
    {
        if (IsNull(in_out_snapshot))
        {
            return CblStatus_NullArgument;
        }
        Cbl::Kernel::Contacts::ResetSnapshot(AsKernelSnapshot(*in_out_snapshot));
        return CblStatus_Ok;
    }

    CblStatus CBL_CALL cbl_push_actor_contact(CblCollisionSnapshot* in_out_snapshot,
                                              uint32_t in_actor_index,
                                              const CblContactHot* in_hot,
                                              const CblContactCold* in_cold,
                                              CblPushResult* out_push_result)
    {
        if (IsNull(in_out_snapshot) || IsNull(in_hot) || IsNull(in_cold) || IsNull(out_push_result))
        {
            return CblStatus_NullArgument;
        }
        // 下标按快照的编译期容量判定：CblCollisionSnapshot 的 ActorIndex 数组就是
        // CBL_DEFAULT_MAX_ACTORS 项，两者的相等关系由本文件的静态断言锁住。
        if (in_actor_index >= static_cast<uint32_t>(CBL_DEFAULT_MAX_ACTORS))
        {
            *out_push_result = CblPushResult_InvalidActor;
            return CblStatus_CountOutOfRange;
        }

        // 同 ReadPayload：bit_cast 而非 memcpy，避开 GCC 的 -Wclass-memaccess。
        const KernelContactHot hot{std::bit_cast<KernelContactHot>(*in_hot)};
        const KernelContactCold cold{std::bit_cast<KernelContactCold>(*in_cold)};

        const Cbl::Kernel::Contacts::ContactPushResult result{
            Cbl::Kernel::Contacts::PushActorContact(AsKernelSnapshot(*in_out_snapshot), in_actor_index, hot, cold)};
        *out_push_result = static_cast<CblPushResult>(result);
        return CblStatus_Ok;
    }
}  // extern "C"
