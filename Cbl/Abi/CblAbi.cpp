// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CblAbi.cpp
 * @brief C ABI 门面的纯转发实现（M0-B / B6a）。
 *
 * **三层结构**：
 *   1. 布局冻结：下面的 @c static_assert 逐类型、逐字段校验 @c CblXxx 与内核 @c Xxx 的
 *      @c sizeof / @c alignof / @c offsetof 对应关系。任一侧漂移都在编译期炸，绝不静默错位。
 *   2. 边界信封：@c CblStepInput / @c CblStepResult / @c CblContactSolveInput /
 *      @c CblContactSolveResult / @c CblArbitrationReport 首字段是 @c struct_size；@c LoadEnvelope /
 *      @c StoreEnvelope 先校验 @c struct_size，再用 @c std::bit_cast（读侧）或对字节缓冲的 @c memcpy
 *      （写侧）搬运定长载荷（小结构体，无分配）。信封载荷的字段偏移与内核结构体逐一对齐，因此逐位
 *      搬运得到的就是合法内核对象；@c bit_cast 在编译期强制双方「可平凡复制且尺寸相同」。
 *   3. 逐函数转发：校验指针/计数/容量 → 映射到内核 POD → 调用既有纯函数 → 回填。
 *
 * **快照的零拷贝映射**：默认容量快照 37,928 B，且 @c cbl_push_actor_contact 是**逐接触**调用，
 * 每次 @c memcpy 整块会浪费大量带宽，因此 @c AsKernelSnapshot 用「同一地址、两种视图」重解释。
 * 前提是上面的 @c static_assert 已把两个类型的大小/对齐/全部偏移钉死为逐位一致，且
 * @c CblCollisionSnapshot **必须保持标准布局、无指针、无虚函数**。按标准，通过「另一种类型的左值」
 * 访问对象落在严格别名规则之外（只有 @c char / @c std::byte 例外），在 @c -O2 下理论上可被误优化；
 * 因此内核目标在非 MSVC 上显式以 @c -fno-strict-aliasing 编译（见 @c CMake/CBLHelpers.cmake 的
 * @c cbl_apply_kernel_settings）；MSVC 不做同类别名优化，无需对应开关。回归锁是
 * @c Test/Capi/CblAbiTest.cpp 里的 @c memcmp==0 断言。
 *
 * **无全局状态、无分配、无异常**：本文件不定义任何可变的静态/线程局部对象，不调用任何分配，
 * 不抛异常，也不读写任何超越函数的数学库（沿用内核硬约束）。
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
    using KernelAuthorityError = Cbl::Kernel::Locomotion::EAuthorityError;

    constexpr std::size_t AbiHeaderBytes{sizeof(std::size_t)};

    /** @return @c inStructure 的 @c struct_size 是否不小于期望尺寸（信封自检）。 */
    [[nodiscard]] bool HasPayload(const void* inStructure, std::size_t inExpectedSize) noexcept
    {
        return *static_cast<const std::size_t*>(inStructure) >= inExpectedSize;
    }

    /** @return 信封载荷区首地址（跳过 @c struct_size 头部）。 */
    [[nodiscard]] const unsigned char* PayloadOf(const void* inStructure) noexcept
    {
        return static_cast<const unsigned char*>(inStructure) + AbiHeaderBytes;
    }

    /** @return 信封载荷区首地址（可写）。 */
    [[nodiscard]] unsigned char* PayloadOf(void* inStructure) noexcept
    {
        return static_cast<unsigned char*>(inStructure) + AbiHeaderBytes;
    }

    /**
     * @brief 从信封载荷区按位读出内核对象。
     *
     * 这里**不用** @c memcpy 写内核对象：内核 POD 带默认成员初始化器，默认构造非平凡，GCC 的
     * @c -Wclass-memaccess 会拒绝把裸内存函数用在类类型目标上（MSVC / clang-cl 不报，属 CI 盲区）。
     * @c std::bit_cast 是 C++20 的非裸内存转换，语义等价于逐位复制，但在**编译期**强制
     * 「源与目标都可平凡复制且尺寸相同」——把前提从注释里的声称变成编译器约束。
     */
    template<class TKernel, class TAbi> [[nodiscard]] TKernel ReadPayload(const TAbi* inAbi) noexcept
    {
        static_assert(std::is_trivially_copyable_v<TKernel>, "内核 POD 必须可平凡复制");
        static_assert(std::is_trivially_copyable_v<TAbi>, "ABI 信封必须可平凡复制");
        static_assert(sizeof(TKernel) + sizeof(std::size_t) == sizeof(TAbi), "信封载荷必须与内核结构体等长");
        std::array<unsigned char, sizeof(TKernel)> bytes{};
        // 目标是 unsigned char 数组（不是类类型），裸内存读取不会触发 -Wclass-memaccess。
        std::memcpy(bytes.data(), PayloadOf(inAbi), sizeof(TKernel));
        return std::bit_cast<TKernel>(bytes);
    }

    /** @brief 校验输入信封尺寸并按位读出内核 POD；尺寸不符返回 false。 */
    template<class TKernel, class TAbi> [[nodiscard]] bool LoadEnvelope(const TAbi* inAbi, TKernel& outKernel) noexcept
    {
        if (!HasPayload(inAbi, sizeof(TAbi)))
        {
            return false;
        }
        outKernel = ReadPayload<TKernel>(inAbi);
        return true;
    }

    /** @brief 校验输出信封尺寸并把内核 POD 搬回；调用方已先行校验过输出尺寸。 */
    template<class TKernel, class TAbi> void StoreEnvelope(const TKernel& inKernel, TAbi* outAbi) noexcept
    {
        static_assert(std::is_trivially_copyable_v<TKernel>, "内核 POD 必须可平凡复制");
        static_assert(std::is_trivially_copyable_v<TAbi>, "ABI 信封必须可平凡复制");
        // 目标是 unsigned char 指向的载荷区（不是类类型对象），不会触发 -Wclass-memaccess。
        std::memcpy(PayloadOf(outAbi), &inKernel, sizeof(TKernel));
        outAbi->struct_size = sizeof(TAbi);
    }

    /**
     * @brief 快照的零拷贝内核视图；布局由下面的 @c static_assert 逐字段冻结。
     *
     * @warning 这是「同一地址、两种视图」的重解释：只有 @c CblCollisionSnapshot 与内核快照逐位一致、
     *          且保持标准布局/无指针/无虚函数时才成立，并由非 MSVC 的 @c -fno-strict-aliasing 兜底
     *          （见 @c CMake/CBLHelpers.cmake）。**不要**给 @c CblCollisionSnapshot 加成员函数或指针。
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

    /** @brief 把内核状态码映射为 ABI 状态码。 */
    [[nodiscard]] ECblStatus MapStatus(KernelAuthorityError InError) noexcept
    {
        switch (InError)
        {
            case KernelAuthorityError::None:
                return ECblStatus_Ok;
            case KernelAuthorityError::NullInput:
                return ECblStatus_NullArgument;
            case KernelAuthorityError::CountOverflow:
                return ECblStatus_CountOutOfRange;
            case KernelAuthorityError::BufferTooSmall:
                return ECblStatus_BufferTooSmall;
            default:
                return ECblStatus_InvalidArgument;
        }
    }

    /** @brief 校验必要条件：指针非空。 */
    [[nodiscard]] bool IsNull(const void* InPointer) noexcept
    {
        return InPointer == nullptr;
    }

    /**
     * @brief @ref cbl_arbitrate 与 @ref cbl_arbitrate_ex 的公共实现。
     *
     * @param out_report 可空；非空时额外回填内核报告。
     */
    [[nodiscard]] ECblStatus ArbitrateCore(const CblAuthorityGrant* in_candidates,
                                           uint32_t in_count,
                                           CblAuthorityGrant* out_sorted,
                                           uint32_t in_capacity,
                                           uint32_t* out_count,
                                           CblArbitrationReport* out_report) noexcept
    {
        if (IsNull(out_count))
        {
            return ECblStatus_NullArgument;
        }
        if ((in_count > 0U) && (IsNull(in_candidates) || IsNull(out_sorted)))
        {
            return ECblStatus_NullArgument;
        }
        if (in_count > CBL_MAX_ARBITRATION_CANDIDATES)
        {
            return ECblStatus_CountOutOfRange;
        }
        if (in_count > in_capacity)
        {
            return ECblStatus_BufferTooSmall;
        }
        if ((out_report != nullptr) && (!HasPayload(out_report, sizeof(CblArbitrationReport))))
        {
            return ECblStatus_StructSizeMismatch;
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
CBL_ASSERT_FIELD(CblSupportPolicy, KernelSupportPolicy, Reserved0);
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
CBL_ASSERT_FIELD(CblAuthorityGrant, KernelAuthorityGrant, GateKind);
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
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, GateOpen);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, Retained);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, Reserved0);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, NormalForceRaw);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, FrictionForceRaw);
CBL_ASSERT_FIELD(CblBudgetPoint, KernelBudgetPoint, Reserved1);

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
CBL_ASSERT_FIELD(CblContactSolveConfig, KernelContactSolveConfig, ContactKind);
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
   上面的布局断言冻结了结构体，但常量与枚举字面量此前没有任何约束：内核改了量子、容量或
   枚举取值，C 侧不会编译失败，只会在运行期静默错位。下面两节把两侧绑在一起。 */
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

/* 枚举镜像：结构体漂移会让编译失败，枚举漂移此前只会在运行期错位。 */
#define CBL_ASSERT_ENUM(CMirror, KernelEnum, Enumerator)                                                               \
    static_assert(static_cast<long long>(CMirror) == static_cast<long long>(KernelEnum::Enumerator),                   \
                  #CMirror " 必须与内核枚举 " #Enumerator " 一致")

CBL_ASSERT_ENUM(ECblContactKind_FootToe, Cbl::Kernel::Contacts::EContactKind, FootToe);
CBL_ASSERT_ENUM(ECblContactKind_FootHeel, Cbl::Kernel::Contacts::EContactKind, FootHeel);
CBL_ASSERT_ENUM(ECblContactKind_Hand, Cbl::Kernel::Contacts::EContactKind, Hand);
CBL_ASSERT_ENUM(ECblContactKind_Knee, Cbl::Kernel::Contacts::EContactKind, Knee);
CBL_ASSERT_ENUM(ECblContactKind_Hip, Cbl::Kernel::Contacts::EContactKind, Hip);
CBL_ASSERT_ENUM(ECblContactKind_Tail, Cbl::Kernel::Contacts::EContactKind, Tail);
CBL_ASSERT_ENUM(ECblContactKind_Anchor, Cbl::Kernel::Contacts::EContactKind, Anchor);
CBL_ASSERT_ENUM(ECblContactKind_Water, Cbl::Kernel::Contacts::EContactKind, Water);
CBL_ASSERT_ENUM(ECblContactKind_Wall, Cbl::Kernel::Contacts::EContactKind, Wall);
CBL_ASSERT_ENUM(ECblContactKind_OneWay, Cbl::Kernel::Contacts::EContactKind, OneWay);

CBL_ASSERT_ENUM(ECblSurfaceFlag_None, Cbl::Kernel::Contacts::ESurfaceFlag, None);
CBL_ASSERT_ENUM(ECblSurfaceFlag_OneWay, Cbl::Kernel::Contacts::ESurfaceFlag, OneWay);
CBL_ASSERT_ENUM(ECblSurfaceFlag_Dynamic, Cbl::Kernel::Contacts::ESurfaceFlag, Dynamic);
CBL_ASSERT_ENUM(ECblSurfaceFlag_Slippery, Cbl::Kernel::Contacts::ESurfaceFlag, Slippery);
CBL_ASSERT_ENUM(ECblSurfaceFlag_SupportCapable, Cbl::Kernel::Contacts::ESurfaceFlag, SupportCapable);

CBL_ASSERT_ENUM(ECblSupportReaction_None, Cbl::Kernel::Contacts::ESupportReaction, None);
CBL_ASSERT_ENUM(ECblSupportReaction_Impulse, Cbl::Kernel::Contacts::ESupportReaction, Impulse);

CBL_ASSERT_ENUM(ECblSupportQuality_Unsupported, Cbl::Kernel::Contacts::ESupportQuality, Unsupported);
CBL_ASSERT_ENUM(ECblSupportQuality_Dynamic, Cbl::Kernel::Contacts::ESupportQuality, Dynamic);
CBL_ASSERT_ENUM(ECblSupportQuality_Stable, Cbl::Kernel::Contacts::ESupportQuality, Stable);
CBL_ASSERT_ENUM(ECblSupportQuality_Marginal, Cbl::Kernel::Contacts::ESupportQuality, Marginal);

CBL_ASSERT_ENUM(ECblSupportFlag_None, Cbl::Kernel::Contacts::ESupportFlag, None);
CBL_ASSERT_ENUM(ECblSupportFlag_ConeClamped, Cbl::Kernel::Contacts::ESupportFlag, ConeClamped);
CBL_ASSERT_ENUM(ECblSupportFlag_Retained, Cbl::Kernel::Contacts::ESupportFlag, Retained);
CBL_ASSERT_ENUM(ECblSupportFlag_OneWayGated, Cbl::Kernel::Contacts::ESupportFlag, OneWayGated);
CBL_ASSERT_ENUM(ECblSupportFlag_SlopeRejected, Cbl::Kernel::Contacts::ESupportFlag, SlopeRejected);
CBL_ASSERT_ENUM(ECblSupportFlag_DynamicSurface, Cbl::Kernel::Contacts::ESupportFlag, DynamicSurface);
CBL_ASSERT_ENUM(ECblSupportFlag_Slippery, Cbl::Kernel::Contacts::ESupportFlag, Slippery);
CBL_ASSERT_ENUM(ECblSupportFlag_NotSupportCapable, Cbl::Kernel::Contacts::ESupportFlag, NotSupportCapable);
CBL_ASSERT_ENUM(ECblSupportFlag_PolygonDegenerate, Cbl::Kernel::Contacts::ESupportFlag, PolygonDegenerate);
CBL_ASSERT_ENUM(ECblSupportFlag_HysteresisStepsClamped, Cbl::Kernel::Contacts::ESupportFlag, HysteresisStepsClamped);
CBL_ASSERT_ENUM(ECblSupportFlag_IdentityFriction, Cbl::Kernel::Contacts::ESupportFlag, IdentityFriction);
CBL_ASSERT_ENUM(ECblSupportFlag_MissingActorVelocity, Cbl::Kernel::Contacts::ESupportFlag, MissingActorVelocity);

CBL_ASSERT_ENUM(ECblBudgetModel_StaticallyDeterminate, Cbl::Kernel::Contacts::EBudgetModel, StaticallyDeterminate);
CBL_ASSERT_ENUM(ECblBudgetModel_LoadShare, Cbl::Kernel::Contacts::EBudgetModel, LoadShare);

CBL_ASSERT_ENUM(ECblBudgetFlag_None, Cbl::Kernel::Contacts::EBudgetFlag, None);
CBL_ASSERT_ENUM(ECblBudgetFlag_IdentityFriction, Cbl::Kernel::Contacts::EBudgetFlag, IdentityFriction);
CBL_ASSERT_ENUM(ECblBudgetFlag_MissingActorVelocity, Cbl::Kernel::Contacts::EBudgetFlag, MissingActorVelocity);
CBL_ASSERT_ENUM(ECblBudgetFlag_OneWayGated, Cbl::Kernel::Contacts::EBudgetFlag, OneWayGated);
CBL_ASSERT_ENUM(ECblBudgetFlag_HysteresisDeferred, Cbl::Kernel::Contacts::EBudgetFlag, HysteresisDeferred);
CBL_ASSERT_ENUM(ECblBudgetFlag_TractionOverBudget, Cbl::Kernel::Contacts::EBudgetFlag, TractionOverBudget);
CBL_ASSERT_ENUM(ECblBudgetFlag_InvalidModel, Cbl::Kernel::Contacts::EBudgetFlag, InvalidModel);
CBL_ASSERT_ENUM(ECblBudgetFlag_NoParticipants, Cbl::Kernel::Contacts::EBudgetFlag, NoParticipants);
CBL_ASSERT_ENUM(ECblBudgetFlag_NotSupportCapable, Cbl::Kernel::Contacts::EBudgetFlag, NotSupportCapable);
CBL_ASSERT_ENUM(ECblBudgetFlag_NormalRejected, Cbl::Kernel::Contacts::EBudgetFlag, NormalRejected);

CBL_ASSERT_ENUM(ECblContactSolveFlag_None, Cbl::Kernel::Contacts::EContactSolveFlag, None);
CBL_ASSERT_ENUM(ECblContactSolveFlag_NoContacts, Cbl::Kernel::Contacts::EContactSolveFlag, NoContacts);
CBL_ASSERT_ENUM(ECblContactSolveFlag_NoParticipants, Cbl::Kernel::Contacts::EContactSolveFlag, NoParticipants);
CBL_ASSERT_ENUM(ECblContactSolveFlag_FrictionSaturated, Cbl::Kernel::Contacts::EContactSolveFlag, FrictionSaturated);
CBL_ASSERT_ENUM(ECblContactSolveFlag_ActuatorSaturated, Cbl::Kernel::Contacts::EContactSolveFlag, ActuatorSaturated);
CBL_ASSERT_ENUM(ECblContactSolveFlag_EnergyProjected, Cbl::Kernel::Contacts::EContactSolveFlag, EnergyProjected);
CBL_ASSERT_ENUM(ECblContactSolveFlag_GateClosed, Cbl::Kernel::Contacts::EContactSolveFlag, GateClosed);
CBL_ASSERT_ENUM(ECblContactSolveFlag_NoSupportFrame, Cbl::Kernel::Contacts::EContactSolveFlag, NoSupportFrame);
CBL_ASSERT_ENUM(ECblContactSolveFlag_NonFiniteRejected, Cbl::Kernel::Contacts::EContactSolveFlag, NonFiniteRejected);

CBL_ASSERT_ENUM(ECblSnapshotFlag_None, Cbl::Kernel::Contacts::ESnapshotFlag, None);
CBL_ASSERT_ENUM(ECblSnapshotFlag_Truncated, Cbl::Kernel::Contacts::ESnapshotFlag, Truncated);
CBL_ASSERT_ENUM(ECblSnapshotFlag_HasStableIds, Cbl::Kernel::Contacts::ESnapshotFlag, HasStableIds);

CBL_ASSERT_ENUM(ECblOwnerKind_None, Cbl::Kernel::Locomotion::EOwnerKind, None);
CBL_ASSERT_ENUM(ECblOwnerKind_ActId, Cbl::Kernel::Locomotion::EOwnerKind, ActId);
CBL_ASSERT_ENUM(ECblOwnerKind_Player, Cbl::Kernel::Locomotion::EOwnerKind, Player);
CBL_ASSERT_ENUM(ECblOwnerKind_AI, Cbl::Kernel::Locomotion::EOwnerKind, AI);
CBL_ASSERT_ENUM(ECblOwnerKind_External, Cbl::Kernel::Locomotion::EOwnerKind, External);

CBL_ASSERT_ENUM(ECblAccumulateMode_Override, Cbl::Kernel::Locomotion::EAccumulateMode, Override);
CBL_ASSERT_ENUM(ECblAccumulateMode_Additive, Cbl::Kernel::Locomotion::EAccumulateMode, Additive);
CBL_ASSERT_ENUM(ECblAccumulateMode_Set, Cbl::Kernel::Locomotion::EAccumulateMode, Set);
CBL_ASSERT_ENUM(ECblAccumulateMode_Ignore, Cbl::Kernel::Locomotion::EAccumulateMode, Ignore);

CBL_ASSERT_ENUM(ECblOwnerBudget_Own, Cbl::Kernel::Locomotion::EOwnerBudget, Own);
CBL_ASSERT_ENUM(ECblOwnerBudget_SharedAir, Cbl::Kernel::Locomotion::EOwnerBudget, SharedAir);
CBL_ASSERT_ENUM(ECblOwnerBudget_VMaxOnly, Cbl::Kernel::Locomotion::EOwnerBudget, VMaxOnly);
CBL_ASSERT_ENUM(ECblOwnerBudget_None, Cbl::Kernel::Locomotion::EOwnerBudget, None);

CBL_ASSERT_ENUM(ECblGateKind_Respect, Cbl::Kernel::Locomotion::EGateKind, Respect);
CBL_ASSERT_ENUM(ECblGateKind_Always, Cbl::Kernel::Locomotion::EGateKind, Always);

CBL_ASSERT_ENUM(ECblTimelinePhase_Windup, Cbl::Kernel::Locomotion::ETimelinePhase, Windup);
CBL_ASSERT_ENUM(ECblTimelinePhase_Impulse, Cbl::Kernel::Locomotion::ETimelinePhase, Impulse);
CBL_ASSERT_ENUM(ECblTimelinePhase_Sustain, Cbl::Kernel::Locomotion::ETimelinePhase, Sustain);
CBL_ASSERT_ENUM(ECblTimelinePhase_Recovery, Cbl::Kernel::Locomotion::ETimelinePhase, Recovery);

CBL_ASSERT_ENUM(ECblAuthorityFlag_None, Cbl::Kernel::Locomotion::EAuthorityFlag, None);
CBL_ASSERT_ENUM(ECblAuthorityFlag_HasTimeline, Cbl::Kernel::Locomotion::EAuthorityFlag, HasTimeline);

CBL_ASSERT_ENUM(ECblAuthorityConflict_None, Cbl::Kernel::Locomotion::EAuthorityConflict, None);
CBL_ASSERT_ENUM(ECblAuthorityConflict_DuplicateActId, Cbl::Kernel::Locomotion::EAuthorityConflict, DuplicateActId);
CBL_ASSERT_ENUM(ECblAuthorityConflict_DuplicateLinearOwner,
                Cbl::Kernel::Locomotion::EAuthorityConflict,
                DuplicateLinearOwner);
CBL_ASSERT_ENUM(ECblAuthorityConflict_RejectedInvalid, Cbl::Kernel::Locomotion::EAuthorityConflict, RejectedInvalid);
CBL_ASSERT_ENUM(ECblAuthorityConflict_ThrustCancelled, Cbl::Kernel::Locomotion::EAuthorityConflict, ThrustCancelled);

CBL_ASSERT_ENUM(ECblAuthorityDiagnostic_None, Cbl::Kernel::Locomotion::EAuthorityDiagnostic, None);
CBL_ASSERT_ENUM(ECblAuthorityDiagnostic_PriorityOutOfBand,
                Cbl::Kernel::Locomotion::EAuthorityDiagnostic,
                PriorityOutOfBand);

CBL_ASSERT_ENUM(ECblPushResult_Added, Cbl::Kernel::Contacts::EContactPushResult, Added);
CBL_ASSERT_ENUM(ECblPushResult_Replaced, Cbl::Kernel::Contacts::EContactPushResult, Replaced);
CBL_ASSERT_ENUM(ECblPushResult_Rejected, Cbl::Kernel::Contacts::EContactPushResult, Rejected);
CBL_ASSERT_ENUM(ECblPushResult_PoolFull, Cbl::Kernel::Contacts::EContactPushResult, PoolFull);
CBL_ASSERT_ENUM(ECblPushResult_InvalidActor, Cbl::Kernel::Contacts::EContactPushResult, InvalidActor);

#undef CBL_ASSERT_ENUM

/* ===== ABI 函数实现 ===== */

extern "C"
{
    uint32_t CBL_CALL cbl_get_abi_version(void)
    {
        return CBL_ABI_VERSION_CURRENT;
    }

    ECblStatus CBL_CALL cbl_check_abi_version(uint32_t in_host_abi_version)
    {
        const uint32_t hostMajor{in_host_abi_version >> 16U};
        if (hostMajor != static_cast<uint32_t>(CBL_ABI_VERSION_MAJOR))
        {
            return ECblStatus_AbiVersionMismatch;
        }
        return ECblStatus_Ok;
    }

    uint32_t CBL_CALL cbl_get_struct_size(uint32_t in_kind)
    {
        switch (static_cast<ECblStructKind>(in_kind))
        {
            case ECblStructKind_CanonicalState:
                return static_cast<uint32_t>(sizeof(CblCanonicalState));
            case ECblStructKind_WorkingState:
                return static_cast<uint32_t>(sizeof(CblWorkingState));
            case ECblStructKind_VelocityVector:
                return static_cast<uint32_t>(sizeof(CblVelocityVector));
            case ECblStructKind_ImpulseVector:
                return static_cast<uint32_t>(sizeof(CblImpulseVector));
            case ECblStructKind_MediumResponse:
                return static_cast<uint32_t>(sizeof(CblMediumResponse));
            case ECblStructKind_TickDelta:
                return static_cast<uint32_t>(sizeof(CblTickDelta));
            case ECblStructKind_StepInput:
                return static_cast<uint32_t>(sizeof(CblStepInput));
            case ECblStructKind_StepResult:
                return static_cast<uint32_t>(sizeof(CblStepResult));
            case ECblStructKind_ContactKey:
                return static_cast<uint32_t>(sizeof(CblContactKey));
            case ECblStructKind_ContactHot:
                return static_cast<uint32_t>(sizeof(CblContactHot));
            case ECblStructKind_ContactCold:
                return static_cast<uint32_t>(sizeof(CblContactCold));
            case ECblStructKind_ActorContactIndex:
                return static_cast<uint32_t>(sizeof(CblActorContactIndex));
            case ECblStructKind_SnapshotCapacity:
                return static_cast<uint32_t>(sizeof(CblSnapshotCapacity));
            case ECblStructKind_CollisionSnapshot:
                return static_cast<uint32_t>(sizeof(CblCollisionSnapshot));
            case ECblStructKind_TractionBasis:
                return static_cast<uint32_t>(sizeof(CblTractionBasis));
            case ECblStructKind_SupportFrame:
                return static_cast<uint32_t>(sizeof(CblSupportFrame));
            case ECblStructKind_SupportPolicy:
                return static_cast<uint32_t>(sizeof(CblSupportPolicy));
            case ECblStructKind_SupportContext:
                return static_cast<uint32_t>(sizeof(CblSupportContext));
            case ECblStructKind_LocomotionTimeline:
                return static_cast<uint32_t>(sizeof(CblLocomotionTimeline));
            case ECblStructKind_AuthorityGrant:
                return static_cast<uint32_t>(sizeof(CblAuthorityGrant));
            case ECblStructKind_ArbitrationReport:
                return static_cast<uint32_t>(sizeof(CblArbitrationReport));
            case ECblStructKind_BudgetPoint:
                return static_cast<uint32_t>(sizeof(CblBudgetPoint));
            case ECblStructKind_TractionAccount:
                return static_cast<uint32_t>(sizeof(CblTractionAccount));
            case ECblStructKind_ContactBudget:
                return static_cast<uint32_t>(sizeof(CblContactBudget));
            case ECblStructKind_ContactBudgetConfig:
                return static_cast<uint32_t>(sizeof(CblContactBudgetConfig));
            case ECblStructKind_ThrustLimit:
                return static_cast<uint32_t>(sizeof(CblThrustLimit));
            case ECblStructKind_ContactSolveConfig:
                return static_cast<uint32_t>(sizeof(CblContactSolveConfig));
            case ECblStructKind_ContactWrench:
                return static_cast<uint32_t>(sizeof(CblContactWrench));
            case ECblStructKind_ContactLedger:
                return static_cast<uint32_t>(sizeof(CblContactLedger));
            case ECblStructKind_ContactSolveInput:
                return static_cast<uint32_t>(sizeof(CblContactSolveInput));
            case ECblStructKind_ContactSolveResult:
                return static_cast<uint32_t>(sizeof(CblContactSolveResult));
            case ECblStructKind_Count:
            default:
                return 0U;
        }
    }

    uint64_t CBL_CALL cbl_snapshot_bytes(uint32_t in_max_actors, uint32_t in_max_contacts)
    {
        // 纯查询：按容量算出 CollisionSnapshotT<A, C> 的字节数，不涉及任何指针重解释。
        // 容量为 0 时快照不可用（内核模板也有同样的静态断言），返回 0 而不是一个假尺寸。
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

    ECblStatus CBL_CALL cbl_step(const CblStepInput* in_input, CblStepResult* out_result)
    {
        if (IsNull(in_input) || IsNull(out_result))
        {
            return ECblStatus_NullArgument;
        }
        KernelStepInput input{};
        if (!LoadEnvelope(in_input, input))
        {
            return ECblStatus_StructSizeMismatch;
        }
        if (!HasPayload(out_result, sizeof(CblStepResult)))
        {
            return ECblStatus_StructSizeMismatch;
        }
        const KernelStepResult result{Cbl::Kernel::Physics::Step(input)};
        StoreEnvelope(result, out_result);
        return ECblStatus_Ok;
    }

    ECblStatus CBL_CALL cbl_step_authorized(const CblStepInput* in_input, CblStepResult* out_result)
    {
        if (IsNull(in_input) || IsNull(out_result))
        {
            return ECblStatus_NullArgument;
        }
        KernelStepInput input{};
        if (!LoadEnvelope(in_input, input))
        {
            return ECblStatus_StructSizeMismatch;
        }
        if (!HasPayload(out_result, sizeof(CblStepResult)))
        {
            return ECblStatus_StructSizeMismatch;
        }
        const KernelStepResult result{Cbl::Kernel::Physics::StepAuthorized(input)};
        StoreEnvelope(result, out_result);
        return ECblStatus_Ok;
    }

    ECblStatus CBL_CALL cbl_step_with_contacts(const CblStepInput* in_step,
                                               const CblContactSolveInput* in_solve,
                                               CblStepResult* out_result)
    {
        if (IsNull(in_step) || IsNull(in_solve) || IsNull(out_result))
        {
            return ECblStatus_NullArgument;
        }
        KernelStepInput step{};
        if (!LoadEnvelope(in_step, step))
        {
            return ECblStatus_StructSizeMismatch;
        }
        KernelContactSolveInput solve{};
        if (!LoadEnvelope(in_solve, solve))
        {
            return ECblStatus_StructSizeMismatch;
        }
        if (!HasPayload(out_result, sizeof(CblStepResult)))
        {
            return ECblStatus_StructSizeMismatch;
        }
        const KernelStepResult result{Cbl::Kernel::Contacts::StepWithContacts(step, solve)};
        StoreEnvelope(result, out_result);
        return ECblStatus_Ok;
    }

    ECblStatus CBL_CALL cbl_solve_contacts(const CblContactSolveInput* in_input, CblContactSolveResult* out_result)
    {
        if (IsNull(in_input) || IsNull(out_result))
        {
            return ECblStatus_NullArgument;
        }
        KernelContactSolveInput input{};
        if (!LoadEnvelope(in_input, input))
        {
            return ECblStatus_StructSizeMismatch;
        }
        if (!HasPayload(out_result, sizeof(CblContactSolveResult)))
        {
            return ECblStatus_StructSizeMismatch;
        }
        const KernelContactSolveResult result{Cbl::Kernel::Contacts::SolveContacts(input)};
        StoreEnvelope(result, out_result);
        return ECblStatus_Ok;
    }

    ECblStatus CBL_CALL cbl_aggregate_support(const CblContactHot* in_current_hot,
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
            return ECblStatus_NullArgument;
        }
        if ((in_current_count > CBL_MAX_SUPPORT_CONTACTS) || (in_previous_count > CBL_MAX_SUPPORT_CONTACTS))
        {
            return ECblStatus_CountOutOfRange;
        }
        if ((in_current_count > 0U) && (IsNull(in_current_hot) || IsNull(in_current_cold)))
        {
            return ECblStatus_NullArgument;
        }
        if ((in_previous_count > 0U) && (IsNull(in_previous_hot) || IsNull(in_previous_cold)))
        {
            return ECblStatus_NullArgument;
        }

        // bit_cast 而非 memcpy：内核 POD 默认构造非平凡，GCC -Wclass-memaccess 会拒绝类类型目标。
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
        const bool grounded{Cbl::Kernel::Contacts::AggregateSupport(current, previous, policy, frame, context)};
        (void)grounded;
        // bit_cast 而非 memcpy：目标虽是 ABI 镜像（可平凡复制），统一走 bit_cast 消除裸内存写入。
        *out_frame = std::bit_cast<CblSupportFrame>(frame);
        return ECblStatus_Ok;
    }

    ECblStatus CBL_CALL cbl_arbitrate(const CblAuthorityGrant* in_candidates,
                                      uint32_t in_count,
                                      CblAuthorityGrant* out_sorted,
                                      uint32_t in_capacity,
                                      uint32_t* out_count)
    {
        return ArbitrateCore(in_candidates, in_count, out_sorted, in_capacity, out_count, nullptr);
    }

    ECblStatus CBL_CALL cbl_arbitrate_ex(const CblAuthorityGrant* in_candidates,
                                         uint32_t in_count,
                                         CblAuthorityGrant* out_sorted,
                                         uint32_t in_capacity,
                                         uint32_t* out_count,
                                         CblArbitrationReport* out_report)
    {
        if (IsNull(out_report))
        {
            return ECblStatus_NullArgument;
        }
        return ArbitrateCore(in_candidates, in_count, out_sorted, in_capacity, out_count, out_report);
    }

    uint64_t CBL_CALL cbl_hash_state(const CblCanonicalState* in_state, uint64_t in_seed)
    {
        if (IsNull(in_state))
        {
            return 0U;
        }
        // bit_cast 而非 memcpy：内核 POD 默认构造非平凡，GCC -Wclass-memaccess 会拒绝类类型目标。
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

    ECblStatus CBL_CALL cbl_reset_snapshot(CblCollisionSnapshot* in_out_snapshot)
    {
        if (IsNull(in_out_snapshot))
        {
            return ECblStatus_NullArgument;
        }
        Cbl::Kernel::Contacts::ResetSnapshot(AsKernelSnapshot(*in_out_snapshot));
        return ECblStatus_Ok;
    }

    ECblStatus CBL_CALL cbl_push_actor_contact(CblCollisionSnapshot* in_out_snapshot,
                                               uint32_t in_actor_index,
                                               const CblContactHot* in_hot,
                                               const CblContactCold* in_cold,
                                               ECblPushResult* out_push_result)
    {
        if (IsNull(in_out_snapshot) || IsNull(in_hot) || IsNull(in_cold) || IsNull(out_push_result))
        {
            return ECblStatus_NullArgument;
        }
        // 下标按快照的编译期容量判定：CblCollisionSnapshot 的 ActorIndex 数组就是
        // CBL_DEFAULT_MAX_ACTORS 项，两者的相等关系由本文件的静态断言锁住。
        if (in_actor_index >= static_cast<uint32_t>(CBL_DEFAULT_MAX_ACTORS))
        {
            *out_push_result = ECblPushResult_InvalidActor;
            return ECblStatus_CountOutOfRange;
        }

        // bit_cast 而非 memcpy：内核 POD 默认构造非平凡，GCC -Wclass-memaccess 会拒绝类类型目标。
        const KernelContactHot hot{std::bit_cast<KernelContactHot>(*in_hot)};
        const KernelContactCold cold{std::bit_cast<KernelContactCold>(*in_cold)};

        const Cbl::Kernel::Contacts::EContactPushResult result{
            Cbl::Kernel::Contacts::PushActorContact(AsKernelSnapshot(*in_out_snapshot), in_actor_index, hot, cold)};
        *out_push_result = static_cast<ECblPushResult>(result);
        return ECblStatus_Ok;
    }
}  // extern "C"
