// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ProbeRequest.h
 * @brief 宿主查询请求的 SoA 批次；宿主做自家 broadphase，结果写回 @ref CollisionSnapshot。
 *
 * 内核不做几何查询：宿主在自己的物理世界里执行 Overlap / Sweep，再把结果写回快照。
 * 位置与半径都是 1/2^24 m 的定标整数，送入前必须经 @ref HostConvention 换算成内核系。
 * 批次不拥有任何资源：内核只按调用方给出的数组与 @c Count 读取，不分配、不持有。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Contacts
{
    inline constexpr std::uint32_t MaxProbesPerBatch{DefaultMaxActors * MaxProbesPerActor};

    enum class ShapeKind : std::uint8_t
    {
        /** 用 @c Radius。 */
        Sphere = 0,

        /** 用 @c Radius 与 @c CapsuleHalfHeight。 */
        Capsule = 1,

        /** 用 @c Radius 作为半边长；本契约不细分三轴。 */
        Box = 2,
    };

    enum class QueryKind : std::uint8_t
    {
        /** 重叠查询：只在本步末端位置做一次。 */
        Overlap = 0,

        /** 扫掠查询：从 @c PreviousPosition 扫到 @c Position，返回 τ 与接触点。 */
        Sweep = 1,
    };

    /** @c Count 之前的元素有效。 */
    struct ProbeRequestBatch
    {
        /** 有效请求数，取值 [0, MaxProbesPerBatch]。 */
        std::uint32_t Count{0U};

        /** 角色编号，由宿主定义（内核只做透传与回填索引）。 */
        std::uint32_t ActorId[MaxProbesPerBatch]{};

        /** 角色内探针序号，回填 @ref ContactKey::ProbeIndex。 */
        std::uint32_t ProbeIndex[MaxProbesPerBatch]{};

        ProbeRole Role[MaxProbesPerBatch]{};

        ShapeKind ShapeKinds[MaxProbesPerBatch]{};

        /** 球/胶囊半径，1/2^24 m。 */
        std::int32_t Radius[MaxProbesPerBatch]{};

        /** 胶囊半高，1/2^24 m（球忽略）。 */
        std::int32_t CapsuleHalfHeight[MaxProbesPerBatch]{};

        /** 本步末端位置 X，1/2^24 m。 */
        std::int64_t PositionX[MaxProbesPerBatch]{};

        /** 本步末端位置 Y，1/2^24 m。 */
        std::int64_t PositionY[MaxProbesPerBatch]{};

        /** 本步末端位置 Z，1/2^24 m。 */
        std::int64_t PositionZ[MaxProbesPerBatch]{};

        /** 本步起点位置 X，1/2^24 m。 */
        std::int64_t PreviousPositionX[MaxProbesPerBatch]{};

        /** 本步起点位置 Y，1/2^24 m。 */
        std::int64_t PreviousPositionY[MaxProbesPerBatch]{};

        /** 本步起点位置 Z，1/2^24 m。 */
        std::int64_t PreviousPositionZ[MaxProbesPerBatch]{};

        QueryKind QueryKinds[MaxProbesPerBatch]{};
    };

    static_assert(Math::HasSizeAndAlign<ProbeRequestBatch, 34312U, 8U>(),
                  "探针批次必须是 34312 字节（见字段序注释），按 8 字节对齐（含 int64 位置）");
    static_assert(offsetof(ProbeRequestBatch, Count) == 0U, "字段偏移被冻结");
    static_assert(offsetof(ProbeRequestBatch, ActorId) == 4U, "字段偏移被冻结");
    static_assert(offsetof(ProbeRequestBatch, PositionX) == 9224U, "字段偏移被冻结");
    static_assert(offsetof(ProbeRequestBatch, PreviousPositionX) == 21512U, "字段偏移被冻结");
    static_assert(offsetof(ProbeRequestBatch, QueryKinds) == 33800U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ProbeRequestBatch>(), "探针批次必须可平凡复制且标准布局");

    [[nodiscard]] inline bool IsProbeBatchValid(const ProbeRequestBatch& InBatch) noexcept
    {
        return InBatch.Count <= MaxProbesPerBatch;
    }

    [[nodiscard]] inline bool IsProbeBatchEmpty(const ProbeRequestBatch& InBatch) noexcept
    {
        return InBatch.Count == 0U;
    }
}  // namespace Cbl::Kernel::Contacts
