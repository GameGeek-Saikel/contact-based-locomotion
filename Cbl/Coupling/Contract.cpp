// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Contract.cpp
 * @brief 协同层契约的朝向归一化与坐标旋转实现。
 *
 * 只用整数乘加：朝向是 Q0.15 单位向量，旋转是两次乘加，不引入三角函数与浮点。
 */

#include <Cbl/Coupling/Contract.h>

#include <Cbl/Math/FixedMath.h>
#include <Cbl/Math/Quanta.h>

#include <algorithm>
#include <cstdint>

namespace Cbl::Kernel::Coupling
{
    namespace Math = Cbl::Kernel::Math;

    namespace
    {
        /** @return 两个 Q0.15 分量的原始值模长。 */
        [[nodiscard]] std::uint64_t FacingLengthRaw(std::int16_t InX, std::int16_t InY) noexcept
        {
            const std::uint64_t x{Math::Magnitude(static_cast<std::int64_t>(InX))};
            const std::uint64_t y{Math::Magnitude(static_cast<std::int64_t>(InY))};
            return Math::IntegerSqrt((x * x) + (y * y));
        }

        /** @return 夹到 Q0.15 的可表示区间：+1.0 只能写成 32767。 */
        [[nodiscard]] std::int16_t SaturateDirection(std::int64_t InRaw) noexcept
        {
            constexpr std::int64_t minimum{-32768};
            constexpr std::int64_t maximum{32767};
            return static_cast<std::int16_t>(std::clamp(InRaw, minimum, maximum));
        }
    }  // namespace

    void NormalizeFacing(std::int16_t InX, std::int16_t InY, std::int16_t& OutX, std::int16_t& OutY) noexcept
    {
        const std::uint64_t length{FacingLengthRaw(InX, InY)};
        if (length == 0U)
        {
            OutX = static_cast<std::int16_t>(UnitFraction);
            OutY = 0;
            return;
        }
        const std::int64_t divisor{static_cast<std::int64_t>(length)};
        OutX = SaturateDirection(Math::MulDivRound(static_cast<std::int64_t>(InX), Math::DirectionUnitRaw, divisor));
        OutY = SaturateDirection(Math::MulDivRound(static_cast<std::int64_t>(InY), Math::DirectionUnitRaw, divisor));
    }

    void RotateLocalToWorld(std::int64_t InLocalX,
                            std::int64_t InLocalY,
                            std::int16_t InFacingX,
                            std::int16_t InFacingY,
                            std::int64_t& OutWorldX,
                            std::int64_t& OutWorldY) noexcept
    {
        // 局部 (x, y) = (右, 前)；L 帧里 right = (-fy, fx)，
        // 世界 = x * (-fy, fx) + y * (fx, fy)。
        OutWorldX = Math::MulDivRound(InLocalY, static_cast<std::int64_t>(InFacingX), Math::DirectionUnitRaw) -
                    Math::MulDivRound(InLocalX, static_cast<std::int64_t>(InFacingY), Math::DirectionUnitRaw);
        OutWorldY = Math::MulDivRound(InLocalX, static_cast<std::int64_t>(InFacingX), Math::DirectionUnitRaw) +
                    Math::MulDivRound(InLocalY, static_cast<std::int64_t>(InFacingY), Math::DirectionUnitRaw);
    }

    void RotateWorldToLocal(std::int64_t InWorldX,
                            std::int64_t InWorldY,
                            std::int16_t InFacingX,
                            std::int16_t InFacingY,
                            std::int64_t& OutLocalX,
                            std::int64_t& OutLocalY) noexcept
    {
        // 逆旋转等于转置：M = [-fy, fx; fx, fy]，M^-1 = M。
        OutLocalX = Math::MulDivRound(InWorldY, static_cast<std::int64_t>(InFacingX), Math::DirectionUnitRaw) -
                    Math::MulDivRound(InWorldX, static_cast<std::int64_t>(InFacingY), Math::DirectionUnitRaw);
        OutLocalY = Math::MulDivRound(InWorldX, static_cast<std::int64_t>(InFacingX), Math::DirectionUnitRaw) +
                    Math::MulDivRound(InWorldY, static_cast<std::int64_t>(InFacingY), Math::DirectionUnitRaw);
    }
}  // namespace Cbl::Kernel::Coupling
