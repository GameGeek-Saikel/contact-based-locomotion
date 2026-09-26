// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Camera.cpp
// @brief 轨道相机的实现。

#include <Scene/Camera.h>

#include <algorithm>
#include <cmath>

namespace Cbl::Demo::Scene
{
namespace
{
constexpr float MinDistance{1.5F};
constexpr float MaxDistance{180.0F};
constexpr float MinPitch{-1.5533F};
constexpr float MaxPitch{1.5533F};
constexpr float DegreesToRadians{0.017453292F};
}  // namespace

void OrbitCamera::Orbit(float InDeltaYawRadians, float InDeltaPitchRadians) noexcept
{
    YawRadians += InDeltaYawRadians;
    PitchRadians = std::clamp(PitchRadians + InDeltaPitchRadians, MinPitch, MaxPitch);
}

void OrbitCamera::PanPixels(
    float InDeltaXPixels, float InDeltaYPixels, int32_t InViewportHeight, float InSensitivity) noexcept
{
    if (InViewportHeight <= 0)
    {
        return;
    }

    // 目标距离处，一个像素对应的世界长度。
    const float WorldPerPixel{
        (2.0F * Distance * std::tan(VerticalFovDegrees * DegreesToRadians * 0.5F)) /
        static_cast<float>(InViewportHeight)};

    const float WorldDeltaX{InDeltaXPixels * WorldPerPixel * InSensitivity};
    const float WorldDeltaY{InDeltaYPixels * WorldPerPixel * InSensitivity};

    const Math::Vec3 Forward{Math::Normalize(Target - GetEyePosition())};
    const Math::Vec3 Right{Math::Normalize(Math::Cross(Forward, Math::Vec3{0.0F, 1.0F, 0.0F}))};
    const Math::Vec3 Up{Math::Cross(Right, Forward)};

    // 场景跟随光标移动，因此注视点朝光标位移的反方向走。
    Target = Target + (Right * -WorldDeltaX) + (Up * WorldDeltaY);
}

void OrbitCamera::Zoom(float InDistanceScale) noexcept
{
    if (!(InDistanceScale > 0.0F))
    {
        return;
    }

    Distance = std::clamp(Distance * InDistanceScale, MinDistance, MaxDistance);
}

void OrbitCamera::SetDistance(float InDistance) noexcept
{
    if (!(InDistance > 0.0F))
    {
        return;
    }

    Distance = std::clamp(InDistance, MinDistance, MaxDistance);
}

void OrbitCamera::MoveTarget(const Math::Vec3& InDelta) noexcept
{
    Target = Target + InDelta;
}

Math::Vec3 OrbitCamera::GetEyePosition() const noexcept
{
    const float CosPitch{std::cos(PitchRadians)};
    const Math::Vec3 Offset{
        Distance * CosPitch * std::cos(YawRadians),
        Distance * std::sin(PitchRadians),
        Distance * CosPitch * std::sin(YawRadians)};

    return Target + Offset;
}

Math::Mat4 OrbitCamera::GetViewMatrix() const noexcept
{
    return Math::LookAt(GetEyePosition(), Target, {0.0F, 1.0F, 0.0F});
}

Math::Mat4 OrbitCamera::GetProjectionMatrix(float InAspectRatio) const noexcept
{
    const float SafeAspect{InAspectRatio > 0.0F ? InAspectRatio : 1.0F};
    return Math::Perspective(VerticalFovDegrees * DegreesToRadians, SafeAspect, NearPlane, FarPlane);
}

float OrbitCamera::GetDistance() const noexcept
{
    return Distance;
}
}  // namespace Cbl::Demo::Scene
