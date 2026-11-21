// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file RawQuantities.h
 * @brief 参考几何的原始量助手：把「米」写成 1/2^24 m 的定标整数。
 */

#pragma once

#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <cstdint>

namespace Cbl::Tests
{
    namespace HostGeometry = Cbl::Host::Geometry;

    /**
     * @brief 参考角色的名义探针半径，单位 1/2^24 m。
     *
     * @ref HostGeometry::RawLength 对非 2 的幂分母向零截断，本值实为 5033164
     * （0.29999995231628418 m，比 0.3 m 小约 0.8 个量子）；场景必须直接引用本常量，
     * 重新推导会得到另一个值，与角色配置对不上。
     */
    inline constexpr std::int64_t ProbeRadiusRaw{HostGeometry::RawLength(3, 10)};

    /** @return 内核系三分量，单位 1/2^24 m。 */
    [[nodiscard]] inline HostGeometry::KernelRaw3 Raw3(std::int64_t InX, std::int64_t InY, std::int64_t InZ) noexcept
    {
        return HostGeometry::KernelRaw3{InX, InY, InZ};
    }

    /** @return 整米的 1/2^24 m 定标值。 */
    [[nodiscard]] inline std::int64_t RawMeters(std::int64_t InMeters) noexcept
    {
        return HostGeometry::RawMeters(InMeters);
    }

    /**
     * @return 四分之一米的整数倍（@p InQuarters / 4 m）的 1/2^24 m 定标值。
     *
     * 分母 4 是 2 的幂，结果精确；参考场景坐标取 1/4 m 整数倍正是为了与 Unreal 的
     * 1 uu = 1/100 m（25 uu = 0.25 m）逐位往返。
     */
    [[nodiscard]] inline std::int64_t RawQuarter(std::int64_t InQuarters) noexcept
    {
        return HostGeometry::RawLength(InQuarters, 4);
    }

    /**
     * @return 「分子 / 分母米」的 1/2^24 m 定标值。
     *
     * @p InDenominator 为 0 时返回 0 而不是除零；分母取 2 的幂时结果精确，其余（如 10、100）
     * 向零截断，调用点必须按截断后的值写断言。
     */
    [[nodiscard]] inline std::int64_t RawFraction(std::int64_t InNumerator, std::int64_t InDenominator) noexcept
    {
        return HostGeometry::RawLength(InNumerator, InDenominator);
    }
}  // namespace Cbl::Tests
