// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Mat4.h
// @brief 列主序 4x4 变换矩阵。

#pragma once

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
///
/// @param InVerticalFovRadians 垂直视场角，单位弧度。
/// @param InAspectRatio        宽高比。
/// @param InNearPlane          近裁剪面距离，必须为正。
/// @param InFarPlane           远裁剪面距离，必须大于近裁剪面。
[[nodiscard]] Mat4 Perspective(float InVerticalFovRadians, float InAspectRatio, float InNearPlane, float InFarPlane) noexcept;

/// 构造视图矩阵。
///
/// @param InEye    相机位置。
/// @param InTarget 注视点。
/// @param InUp     参考上方向。
[[nodiscard]] Mat4 LookAt(const Vec3& InEye, const Vec3& InTarget, const Vec3& InUp) noexcept;

/// 矩阵相乘，语义为 Out = InLeft * InRight（先施加 InRight）。
[[nodiscard]] Mat4 Multiply(const Mat4& InLeft, const Mat4& InRight) noexcept;
}  // namespace Cbl::Demo::Math
