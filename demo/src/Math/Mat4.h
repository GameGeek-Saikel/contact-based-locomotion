// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Mat4.h
// @brief 列主序 4x4 变换矩阵。

#pragma once

#include <Math/Quat.h>
#include <Math/Vec3.h>

namespace Cbl::Demo::Math
{
/// 列主序 4x4 矩阵，可直接以 transpose = GL_FALSE 上传到 GL。
struct Mat4
{
    /// 元素按列优先排列：Data[列 * 4 + 行]。
    float Data[16]{};
};

static_assert(sizeof(Mat4) == 64U, "Mat4 必须为 64 字节");

/// @return 单位矩阵。
[[nodiscard]] Mat4 Identity() noexcept;

/// 构造透视投影矩阵。
[[nodiscard]] Mat4 Perspective(float InVerticalFovRadians, float InAspectRatio, float InNearPlane, float InFarPlane) noexcept;

/// 构造视图矩阵。
[[nodiscard]] Mat4 LookAt(const Vec3& InEye, const Vec3& InTarget, const Vec3& InUp) noexcept;

/// 矩阵相乘，语义为 Out = InLeft * InRight（先施加 InRight）。
[[nodiscard]] Mat4 Multiply(const Mat4& InLeft, const Mat4& InRight) noexcept;

/// 由平移、旋转四元数与缩放构造变换矩阵。
[[nodiscard]] Mat4 FromTrs(const Vec3& InTranslation, const Quat& InRotation, const Vec3& InScale) noexcept;

/// 一般 4x4 矩阵求逆；奇异时返回单位矩阵。
[[nodiscard]] Mat4 Inverse(const Mat4& InValue) noexcept;

/// 把仿射变换矩阵分解为平移、旋转与缩放。
///
/// @param InMatrix      待分解的矩阵。
/// @param OutTranslation 平移分量。
/// @param OutRotation   旋转分量，已归一化。
/// @param OutScale      缩放分量；含镜像时 X 分量为负。
void DecomposeTrs(const Mat4& InMatrix, Vec3& OutTranslation, Quat& OutRotation, Vec3& OutScale) noexcept;
}  // namespace Cbl::Demo::Math
