// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ProbeRequest.h
 * @brief 宿主查询请求的 SoA 批次：宿主做自家 broadphase，结果写回 CollisionSnapshot。
 *
 * 内核**不做几何查询**（零几何依赖）：它既不知道引擎的碰撞世界，也不拥有任何形状或
 * 加速结构。宿主把本 tick 需要的探针查询整理成 @ref ProbeRequestBatch（每分量一条连续
 * 数组，结构体数组会导致跨存储的命中率下降），在自己的物理世界里执行 Overlap / Sweep，
 * 再把结果按 @ref CollisionSnapshot 的定容布局写回；内核只读快照（规范 §5.1 A5）。
 *
 * 位置与半径都是 1/2^24 m 的定标整数，与接触契约同刻度；扫掠查询同时给出本步起点与
 * 终点（@c Position 与 @c PreviousPosition），宿主据此选择 Sweep 或对端点做 Overlap。
 * 宿主坐标送入前必须经 @ref HostConvention 换算成内核系。
 *
 * @note 批次不拥有任何资源：调用方给出数组与 @c Count，内核不分配、不持有。
 */

#pragma once

#include <cbl/contact/CollisionSnapshot.h>

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace Cbl::Kernel::Contact
{
    /** 单批最大探针数：@ref DefaultMaxActors × @ref MaxProbesPerActor。 */
    inline constexpr std::uint32_t MaxProbesPerBatch{DefaultMaxActors * MaxProbesPerActor};

    /** 探针形状。 */
    enum class EShapeKind : std::uint8_t
    {
        /** 球：用 @c Radius。 */
        Sphere = 0,

        /** 胶囊：用 @c Radius 与 @c CapsuleHalfHeight。 */
        Capsule = 1,

        /** 盒：用 @c Radius 作为半边长（细则由宿主定义，本契约不细分三轴）。 */
        Box = 2,
    };

    /** 查询类型。 */
    enum class EQueryKind : std::uint8_t
    {
        /** 重叠查询：只在本步末端位置做一次。 */
        Overlap = 0,

        /** 扫掠查询：从 @c PreviousPosition 扫到 @c Position，返回 τ 与接触点。 */
        Sweep = 1,
    };

    /** 探针查询批次：每分量一条连续数组，@c Count 之前的元素有效。 */
    struct ProbeRequestBatch
    {
        /** 有效请求数，取值 [0, MaxProbesPerBatch]。 */
        std::uint32_t Count{0U};

        /** 角色编号，由宿主定义（内核只做透传与回填索引）。 */
        std::uint32_t ActorId[MaxProbesPerBatch]{};

        /** 角色内探针序号，回填 @ref ContactKey::ProbeIndex。 */
        std::uint32_t ProbeIndex[MaxProbesPerBatch]{};

        /** 探针角色。 */
        EProbeRole Role[MaxProbesPerBatch]{};

        /** 探针形状。 */
        EShapeKind ShapeKind[MaxProbesPerBatch]{};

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

        /** 本步起点位置 X，1/2^24 m（供扫掠）。 */
        std::int64_t PreviousPositionX[MaxProbesPerBatch]{};

        /** 本步起点位置 Y，1/2^24 m（供扫掠）。 */
        std::int64_t PreviousPositionY[MaxProbesPerBatch]{};

        /** 本步起点位置 Z，1/2^24 m（供扫掠）。 */
        std::int64_t PreviousPositionZ[MaxProbesPerBatch]{};

        /** 查询类型。 */
        EQueryKind QueryKind[MaxProbesPerBatch]{};
    };

    /** @note 实测 34312 字节、8 字节对齐；各数组顺序即字段序。 */
    static_assert(sizeof(ProbeRequestBatch) == 34312U, "探针批次必须是 34312 字节（见字段序注释）");
    static_assert(alignof(ProbeRequestBatch) == 8U, "探针批次按 8 字节对齐（含 int64 位置）");
    static_assert(offsetof(ProbeRequestBatch, Count) == 0U, "字段序被冻结：Count 位于第 0 字节");
    static_assert(offsetof(ProbeRequestBatch, ActorId) == 4U, "字段序被冻结：ActorId 位于第 4 字节");
    static_assert(offsetof(ProbeRequestBatch, PositionX) == 9224U, "字段序被冻结：PositionX 位于第 9224 字节");
    static_assert(offsetof(ProbeRequestBatch, PreviousPositionX) == 21512U,
                  "字段序被冻结：PreviousPositionX 位于第 21512 字节");
    static_assert(offsetof(ProbeRequestBatch, QueryKind) == 33800U, "字段序被冻结：QueryKind 位于第 33800 字节");
    static_assert(std::is_trivially_copyable_v<ProbeRequestBatch>, "探针批次必须可平凡复制");
    static_assert(std::is_standard_layout_v<ProbeRequestBatch>, "探针批次必须是标准布局");

    /** @return 批次计数是否在容量内。 */
    [[nodiscard]] inline bool IsProbeBatchValid(const ProbeRequestBatch& InBatch) noexcept
    {
        return InBatch.Count <= MaxProbesPerBatch;
    }

    /** @return 批次是否为空；O(1)。 */
    [[nodiscard]] inline bool IsProbeBatchEmpty(const ProbeRequestBatch& InBatch) noexcept
    {
        return InBatch.Count == 0U;
    }
}  // namespace Cbl::Kernel::Contact
