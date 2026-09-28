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
 * 因此内核目标在非 MSVC 上显式以 @c -fno-strict-aliasing 编译（见 @c cmake/CBLHelpers.cmake 的
 * @c cbl_apply_kernel_settings）；MSVC 不做同类别名优化，无需对应开关。回归锁是
 * @c test/capi/CblAbiTest.cpp 里的 @c memcmp==0 断言。
 *
 * **无全局状态、无分配、无异常**：本文件不定义任何可变的静态/线程局部对象，不调用任何分配，
 * 不抛异常，也不读写任何超越函数的数学库（沿用内核硬约束）。
 */

#include <cbl/capi/CblAbi.h>

#include <cbl/authority/AuthorityGrant.h>
#include <cbl/consistency/StateHash.h>
#include <cbl/contact/CollisionSnapshot.h>
#include <cbl/contact/ImpulseSolve.h>
#include <cbl/contact/SupportFrame.h>
#include <cbl/impulse/Integrator.h>

#include <array>
#include <bit>
#include <cstddef>
#include <cstring>
#include <type_traits>

namespace
{
    using KernelCanonicalState = Cbl::Kernel::State::CanonicalState;
    using KernelVelocityVector = Cbl::Kernel::State::VelocityVector;
    using KernelWorkingState = Cbl::Kernel::Numeric::WorkingState;
    using KernelImpulseVector = Cbl::Kernel::Impulse::ImpulseVector;
    using KernelMediumResponse = Cbl::Kernel::Impulse::MediumResponse;
    using KernelStepInput = Cbl::Kernel::Impulse::StepInput;
    using KernelStepResult = Cbl::Kernel::Impulse::StepResult;
    using KernelTickDelta = Cbl::Kernel::Time::TickDelta;
    using KernelContactKey = Cbl::Kernel::Contact::ContactKey;
    using KernelContactHot = Cbl::Kernel::Contact::ContactHot;
    using KernelContactCold = Cbl::Kernel::Contact::ContactCold;
    using KernelActorContactIndex = Cbl::Kernel::Contact::ActorContactIndex;
    using KernelSnapshotCapacity = Cbl::Kernel::Contact::SnapshotCapacity;
    using KernelSnapshot = Cbl::Kernel::Contact::CollisionSnapshot;
    using KernelTractionBasis = Cbl::Kernel::Contact::TractionBasis;
    using KernelSupportFrame = Cbl::Kernel::Contact::SupportFrame;
    using KernelSupportPolicy = Cbl::Kernel::Contact::SupportPolicy;
    using KernelSupportContext = Cbl::Kernel::Contact::SupportContext;
    using KernelBudgetPoint = Cbl::Kernel::Contact::BudgetPoint;
    using KernelTractionAccount = Cbl::Kernel::Contact::TractionAccount;
    using KernelContactBudget = Cbl::Kernel::Contact::ContactBudget;
    using KernelContactBudgetConfig = Cbl::Kernel::Contact::ContactBudgetConfig;
    using KernelThrustLimit = Cbl::Kernel::Contact::ThrustLimit;
    using KernelContactSolveConfig = Cbl::Kernel::Contact::ContactSolveConfig;
    using KernelContactWrench = Cbl::Kernel::Contact::ContactWrench;
    using KernelContactLedger = Cbl::Kernel::Contact::ContactLedger;
    using KernelContactSolveInput = Cbl::Kernel::Contact::ContactSolveInput;
    using KernelContactSolveResult = Cbl::Kernel::Contact::ContactSolveResult;
    using KernelLocomotionTimeline = Cbl::Kernel::Authority::LocomotionTimeline;
    using KernelAuthorityGrant = Cbl::Kernel::Authority::AuthorityGrant;
    using KernelArbitrationReport = Cbl::Kernel::Authority::ArbitrationReport;
    using KernelAuthorityError = Cbl::Kernel::Authority::EAuthorityError;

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
     *          （见 @c cmake/CBLHelpers.cmake）。**不要**给 @c CblCollisionSnapshot 加成员函数或指针。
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
            Cbl::Kernel::Authority::Arbitrate(reinterpret_cast<const KernelAuthorityGrant*>(in_candidates),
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
        if ((in_max_actors == 0U) || (in_max_contacts == 0U))
        {
            return 0U;
        }
        return Cbl::Kernel::Contact::GetSnapshotBytesFor(in_max_actors, in_max_contacts);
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
        const KernelStepResult result{Cbl::Kernel::Impulse::Step(input)};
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
        const KernelStepResult result{Cbl::Kernel::Impulse::StepAuthorized(input)};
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
        const KernelStepResult result{Cbl::Kernel::Contact::StepWithContacts(step, solve)};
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
        const KernelContactSolveResult result{Cbl::Kernel::Contact::SolveContacts(input)};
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

        const Cbl::Kernel::Contact::ActorContacts current{reinterpret_cast<const KernelContactHot*>(in_current_hot),
                                                          reinterpret_cast<const KernelContactCold*>(in_current_cold),
                                                          in_current_count};
        const Cbl::Kernel::Contact::ActorContacts previous{reinterpret_cast<const KernelContactHot*>(in_previous_hot),
                                                           reinterpret_cast<const KernelContactCold*>(in_previous_cold),
                                                           in_previous_count};

        KernelSupportFrame frame{};
        // Grounded 已写入 frame，返回值只是便于分支；这里刻意忽略。
        const bool grounded{Cbl::Kernel::Contact::AggregateSupport(current, previous, policy, frame, context)};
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
        return Cbl::Kernel::Consistency::HashState(state, in_seed);
    }

    uint64_t CBL_CALL cbl_hash_snapshot(const CblCollisionSnapshot* in_snapshot, uint64_t in_seed)
    {
        if (IsNull(in_snapshot))
        {
            return 0U;
        }
        return Cbl::Kernel::Contact::ComputeContentHash(AsKernelSnapshot(*in_snapshot), in_seed);
    }

    ECblStatus CBL_CALL cbl_reset_snapshot(CblCollisionSnapshot* in_out_snapshot)
    {
        if (IsNull(in_out_snapshot))
        {
            return ECblStatus_NullArgument;
        }
        Cbl::Kernel::Contact::ResetSnapshot(AsKernelSnapshot(*in_out_snapshot));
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
        if (in_actor_index >= static_cast<uint32_t>(CBL_DEFAULT_MAX_ACTORS))
        {
            *out_push_result = ECblPushResult_InvalidActor;
            return ECblStatus_CountOutOfRange;
        }

        // bit_cast 而非 memcpy：内核 POD 默认构造非平凡，GCC -Wclass-memaccess 会拒绝类类型目标。
        const KernelContactHot hot{std::bit_cast<KernelContactHot>(*in_hot)};
        const KernelContactCold cold{std::bit_cast<KernelContactCold>(*in_cold)};

        const Cbl::Kernel::Contact::EContactPushResult result{
            Cbl::Kernel::Contact::PushActorContact(AsKernelSnapshot(*in_out_snapshot), in_actor_index, hot, cold)};
        *out_push_result = static_cast<ECblPushResult>(result);
        return ECblStatus_Ok;
    }
}  // extern "C"
