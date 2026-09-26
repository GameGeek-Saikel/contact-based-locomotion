// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Camera.h
// @brief 供测试场景观察使用的轨道相机。

#pragma once

#include <Math/Mat4.h>
#include <Math/Vec3.h>

namespace Cbl::Demo::Scene
{
/// 绕注视点旋转、可推拉的轨道相机。
///
/// @note 本类不是线程安全的；只在主线程使用。
class OrbitCamera
{
public:
    /// 绕注视点旋转。
    void Orbit(float InDeltaYawRadians, float InDeltaPitchRadians) noexcept;

    /// 沿视线推拉；InDistanceScale 必须为正。
    void Zoom(float InDistanceScale) noexcept;

    /// 平移注视点。
    void MoveTarget(const Math::Vec3& InDelta) noexcept;

    /// 直接设置观察距离，内部会钳制到合法范围。
    void SetDistance(float InDistance) noexcept;

    /// @return 相机在世界空间中的位置。
    [[nodiscard]] Math::Vec3 GetEyePosition() const noexcept;

    /// @return 视图矩阵。
    [[nodiscard]] Math::Mat4 GetViewMatrix() const noexcept;

    /// @param InAspectRatio 宽高比，必须为正。
    /// @return 投影矩阵。
    [[nodiscard]] Math::Mat4 GetProjectionMatrix(float InAspectRatio) const noexcept;

private:
    Math::Vec3 Target{0.0F, 0.95F, 0.0F};
    float Distance{9.0F};
    float YawRadians{0.85F};
    float PitchRadians{0.32F};
    float VerticalFovDegrees{50.0F};
    float NearPlane{0.1F};
    float FarPlane{400.0F};
};
}  // namespace Cbl::Demo::Scene
