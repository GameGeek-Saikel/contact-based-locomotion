// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Camera.h
// @brief 供测试场景观察使用的轨道相机。

#pragma once

#include <Math/Mat4.h>
#include <Math/Vec3.h>

#include <cstdint>

namespace Cbl::Demo::Scene
{
/// 绕注视点旋转、可推拉与平移的轨道相机。
///
/// @note 本类不是线程安全的；只在主线程使用。
class OrbitCamera
{
public:
    /// 绕注视点旋转。
    ///
    /// @param InDeltaYawRadians   偏航增量，单位弧度。
    /// @param InDeltaPitchRadians 俯仰增量，内部会钳制到 (-89°, 89°)。
    void Orbit(float InDeltaYawRadians, float InDeltaPitchRadians) noexcept;

    /// 在相机自身的屏幕平面内平移注视点。
    ///
    /// 像素位移按当前距离与垂直视场角换算成世界位移，因此推拉后手感一致。
    ///
    /// @param InDeltaXPixels    水平像素位移，向右为正。
    /// @param InDeltaYPixels    垂直像素位移，向下为正（屏幕坐标系）。
    /// @param InViewportHeight  绘制区域高度，单位像素。
    /// @param InSensitivity     额外倍率。
    void PanPixels(float InDeltaXPixels, float InDeltaYPixels, int32_t InViewportHeight, float InSensitivity) noexcept;

    /// 沿视线推拉；InDistanceScale 必须为正。
    void Zoom(float InDistanceScale) noexcept;

    /// 直接设置观察距离，内部会钳制到合法范围。
    void SetDistance(float InDistance) noexcept;

    /// 平移注视点。
    void MoveTarget(const Math::Vec3& InDelta) noexcept;

    /// @return 相机在世界空间中的位置。
    [[nodiscard]] Math::Vec3 GetEyePosition() const noexcept;

    /// @return 视图矩阵。
    [[nodiscard]] Math::Mat4 GetViewMatrix() const noexcept;

    /// @param InAspectRatio 宽高比，必须为正。
    /// @return 投影矩阵。
    [[nodiscard]] Math::Mat4 GetProjectionMatrix(float InAspectRatio) const noexcept;

    /// @return 当前观察距离。
    [[nodiscard]] float GetDistance() const noexcept;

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
