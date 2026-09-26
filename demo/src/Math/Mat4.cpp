// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Mat4.cpp
// @brief 列主序 4x4 变换矩阵的实现。

#include <Math/Mat4.h>

#include <cmath>

namespace Cbl::Demo::Math
{
Mat4 Identity() noexcept
{
    Mat4 Result{};
    Result.Data[0] = 1.0F;
    Result.Data[5] = 1.0F;
    Result.Data[10] = 1.0F;
    Result.Data[15] = 1.0F;
    return Result;
}

Mat4 Perspective(float InVerticalFovRadians, float InAspectRatio, float InNearPlane, float InFarPlane) noexcept
{
    Mat4 Result{};
    const float FocalLength{1.0F / std::tan(InVerticalFovRadians * 0.5F)};

    Result.Data[0] = FocalLength / InAspectRatio;
    Result.Data[5] = FocalLength;
    Result.Data[10] = (InFarPlane + InNearPlane) / (InNearPlane - InFarPlane);
    Result.Data[11] = -1.0F;
    Result.Data[14] = (2.0F * InFarPlane * InNearPlane) / (InNearPlane - InFarPlane);
    return Result;
}

Mat4 LookAt(const Vec3& InEye, const Vec3& InTarget, const Vec3& InUp) noexcept
{
    const Vec3 Forward{Normalize(InTarget - InEye)};
    const Vec3 Side{Normalize(Cross(Forward, InUp))};
    const Vec3 Up{Cross(Side, Forward)};

    Mat4 Result{Identity()};
    Result.Data[0] = Side.X;
    Result.Data[4] = Side.Y;
    Result.Data[8] = Side.Z;
    Result.Data[1] = Up.X;
    Result.Data[5] = Up.Y;
    Result.Data[9] = Up.Z;
    Result.Data[2] = -Forward.X;
    Result.Data[6] = -Forward.Y;
    Result.Data[10] = -Forward.Z;
    Result.Data[12] = -Dot(Side, InEye);
    Result.Data[13] = -Dot(Up, InEye);
    Result.Data[14] = Dot(Forward, InEye);
    return Result;
}

Mat4 Multiply(const Mat4& InLeft, const Mat4& InRight) noexcept
{
    Mat4 Result{};
    for (int32_t Column{0}; Column < 4; ++Column)
    {
        for (int32_t Row{0}; Row < 4; ++Row)
        {
            float Accumulator{0.0F};
            for (int32_t Inner{0}; Inner < 4; ++Inner)
            {
                Accumulator += InLeft.Data[(Inner * 4) + Row] * InRight.Data[(Column * 4) + Inner];
            }
            Result.Data[(Column * 4) + Row] = Accumulator;
        }
    }
    return Result;
}
}  // namespace Cbl::Demo::Math
