// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Vec3.h
// @brief Demo 侧使用的单精度三维向量。

#pragma once

#include <cmath>

namespace Cbl::Demo::Math
{
/// 单精度三维向量，与 OpenGL 顶点缓冲的存储格式一致。
struct Vec3
{
    float X{0.0F};
    float Y{0.0F};
    float Z{0.0F};
};

static_assert(sizeof(Vec3) == (3 * sizeof(float)), "Vec3 必须紧凑布局");

[[nodiscard]] inline Vec3 operator+(const Vec3& InLeft, const Vec3& InRight) noexcept
{
    return Vec3{InLeft.X + InRight.X, InLeft.Y + InRight.Y, InLeft.Z + InRight.Z};
}

[[nodiscard]] inline Vec3 operator-(const Vec3& InLeft, const Vec3& InRight) noexcept
{
    return Vec3{InLeft.X - InRight.X, InLeft.Y - InRight.Y, InLeft.Z - InRight.Z};
}

[[nodiscard]] inline Vec3 operator*(const Vec3& InValue, float InScale) noexcept
{
    return Vec3{InValue.X * InScale, InValue.Y * InScale, InValue.Z * InScale};
}

[[nodiscard]] inline float Dot(const Vec3& InLeft, const Vec3& InRight) noexcept
{
    return (InLeft.X * InRight.X) + (InLeft.Y * InRight.Y) + (InLeft.Z * InRight.Z);
}

[[nodiscard]] inline Vec3 Cross(const Vec3& InLeft, const Vec3& InRight) noexcept
{
    return Vec3{
        (InLeft.Y * InRight.Z) - (InLeft.Z * InRight.Y),
        (InLeft.Z * InRight.X) - (InLeft.X * InRight.Z),
        (InLeft.X * InRight.Y) - (InLeft.Y * InRight.X)};
}

[[nodiscard]] inline float Length(const Vec3& InValue) noexcept
{
    return std::sqrt(Dot(InValue, InValue));
}

[[nodiscard]] inline Vec3 Normalize(const Vec3& InValue) noexcept
{
    const float Magnitude{Length(InValue)};
    if (Magnitude <= 0.0F)
    {
        return Vec3{0.0F, 1.0F, 0.0F};
    }
    return InValue * (1.0F / Magnitude);
}
}  // namespace Cbl::Demo::Math
