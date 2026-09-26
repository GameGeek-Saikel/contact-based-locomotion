// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Quat.h
// @brief 用于骨骼动画姿态的四元数。

#pragma once

#include <Math/Vec3.h>

#include <cmath>

namespace Cbl::Demo::Math
{
/// 单位四元数，分量次序与 glTF 一致：(X, Y, Z, W)。
struct Quat
{
    float X{0.0F};
    float Y{0.0F};
    float Z{0.0F};
    float W{1.0F};
};

static_assert(sizeof(Quat) == (4 * sizeof(float)), "Quat 必须紧凑布局");

/// 归一化；模长退化时返回单位四元数。
[[nodiscard]] inline Quat Normalize(const Quat& InValue) noexcept
{
    const float Magnitude{
        std::sqrt((InValue.X * InValue.X) + (InValue.Y * InValue.Y) + (InValue.Z * InValue.Z) + (InValue.W * InValue.W))};
    if (Magnitude <= 0.0F)
    {
        return Quat{};
    }

    const float Inverse{1.0F / Magnitude};
    return Quat{InValue.X * Inverse, InValue.Y * Inverse, InValue.Z * Inverse, InValue.W * Inverse};
}

/// 球面线性插值；两端先归一化，点积为负时取反以保证走短弧。
[[nodiscard]] inline Quat Slerp(const Quat& InFrom, const Quat& InTo, float InAlpha) noexcept
{
    const Quat Start{Normalize(InFrom)};
    Quat End{Normalize(InTo)};

    float Cosine{(Start.X * End.X) + (Start.Y * End.Y) + (Start.Z * End.Z) + (Start.W * End.W)};
    if (Cosine < 0.0F)
    {
        End = Quat{-End.X, -End.Y, -End.Z, -End.W};
        Cosine = -Cosine;
    }

    // 夹角极小时退化为线性插值，避免除零。
    if (Cosine > 0.9995F)
    {
        const Quat Blended{
            Start.X + ((End.X - Start.X) * InAlpha),
            Start.Y + ((End.Y - Start.Y) * InAlpha),
            Start.Z + ((End.Z - Start.Z) * InAlpha),
            Start.W + ((End.W - Start.W) * InAlpha)};
        return Normalize(Blended);
    }

    const float Theta{std::acos(Cosine)};
    const float Sine{std::sin(Theta)};
    const float StartWeight{std::sin((1.0F - InAlpha) * Theta) / Sine};
    const float EndWeight{std::sin(InAlpha * Theta) / Sine};

    return Quat{
        (Start.X * StartWeight) + (End.X * EndWeight),
        (Start.Y * StartWeight) + (End.Y * EndWeight),
        (Start.Z * StartWeight) + (End.Z * EndWeight),
        (Start.W * StartWeight) + (End.W * EndWeight)};
}
}  // namespace Cbl::Demo::Math
