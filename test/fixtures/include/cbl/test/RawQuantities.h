// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file RawQuantities.h
 * @brief 宿主参考几何的原始量助手：把「米」写成 1/2^24 m 的定标整数。
 *
 * 只服务测试。场景坐标一律经这里构造，好处有两个：测试文件里不再出现手写的定标乘法，
 * 同一个常数（尤其是探针半径）也不会在两个文件里各写一遍、各写成一个不同的值。
 *
 * 这些助手同时是「宿主一致性套件」与「验收套件」之间的共享词汇：前者用 1/4 m 的整数倍
 * 构造坐标，后者用整米构造场地，两者必须落在同一套定标上。
 */

#pragma once

#include <cbl/host/geometry/ReferenceGeometry.h>

#include <cstdint>

namespace Cbl::Tests
{
    /** 参考几何适配器的短别名；测试侧统一用这个名字。 */
    namespace HostGeometry = Cbl::Host::Geometry;

    /**
     * @brief 参考角色的名义探针半径，单位 1/2^24 m。
     *
     * **前置条件**：使用它的场景必须直接引用本常量，不要重新推导 0.3 m——@ref
     * HostGeometry::RawLength 对非 2 的幂分母是**向零截断**，本值实为 5033164，
     * 即 0.29999995231628418 m，比 0.3 m 小约 0.8 个量子（就近取整本应是 5033165）。
     * 重新推导会得到另一个值，探针半径就与角色配置对不上。
     *
     * 不变式：本常量与 @c MakeReferenceCharacterConfig 收到的半径出自同一个表达式，
     * 因此「世界里的探针」与「批量查询里的探针」半径逐位相同。
     */
    inline constexpr std::int64_t ProbeRadiusRaw{HostGeometry::RawLength(3, 10)};

    /** @return 内核系三分量，单位 1/2^24 m。 */
    [[nodiscard]] inline HostGeometry::KernelRaw3 Raw3(std::int64_t InX, std::int64_t InY, std::int64_t InZ) noexcept
    {
        return HostGeometry::KernelRaw3{InX, InY, InZ};
    }

    /**
     * @return 整米的 1/2^24 m 定标值。
     *
     * 前置条件：分母为 1，因此结果精确，不存在截断。
     */
    [[nodiscard]] inline std::int64_t RawMeters(std::int64_t InMeters) noexcept
    {
        return HostGeometry::RawMeters(InMeters);
    }

    /**
     * @return 四分之一米的整数倍（@p InQuarters / 4 m）的 1/2^24 m 定标值。
     *
     * 前置条件：分母 4 是 2 的幂，因此结果精确——0.25 m 恰好是 2^22 个量子。
     * 这正是参考场景坐标取 1/4 m 整数倍的原因：它与 Unreal 的 1 uu = 1/100 m
     * （25 uu = 0.25 m）可以逐位往返。
     */
    [[nodiscard]] inline std::int64_t RawQuarter(std::int64_t InQuarters) noexcept
    {
        return HostGeometry::RawLength(InQuarters, 4);
    }

    /**
     * @return 「分子 / 分母米」的 1/2^24 m 定标值。
     *
     * 前置条件：@p InDenominator 非零（传 0 时返回 0，不是除零）；分母取 2 的幂时结果精确，
     * 其余（如 10、100）向零截断，调用点必须按截断后的值写断言。
     */
    [[nodiscard]] inline std::int64_t RawFraction(std::int64_t InNumerator, std::int64_t InDenominator) noexcept
    {
        return HostGeometry::RawLength(InNumerator, InDenominator);
    }
}  // namespace Cbl::Tests
