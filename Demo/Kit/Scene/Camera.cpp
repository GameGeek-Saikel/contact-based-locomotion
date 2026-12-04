// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Camera.cpp
 * @brief 场景相机的实现。
 */

#include <Demo/Kit/Scene/Camera.h>

#include <algorithm>
#include <cmath>

namespace
{
    namespace Math = Cbl::Demo::Math;

    constexpr float MinDistance{1.5F};
    constexpr float MaxDistance{180.0F};
    constexpr float MinPitch{-1.5533F};
    constexpr float MaxPitch{1.5533F};
    constexpr float DegreesToRadians{0.017453292F};
    constexpr float Pi{3.14159265F};
    constexpr float MinMoveSpeed{0.5F};
    constexpr float MaxMoveSpeed{200.0F};

    /** 由偏航角与俯仰角构造单位方向向量。 */
    [[nodiscard]] Math::Vec3 DirectionFromAngles(float InYawRadians,
                                                 float InPitchRadians,
                                                 Cbl::Demo::Scene::CameraFrame InFrame) noexcept
    {
        const float CosPitch{std::cos(InPitchRadians)};
        if (InFrame == Cbl::Demo::Scene::CameraFrame::ZUp)
        {
            return Math::Vec3{
                CosPitch * std::cos(InYawRadians), CosPitch * std::sin(InYawRadians), std::sin(InPitchRadians)};
        }
        return Math::Vec3{
            CosPitch * std::cos(InYawRadians), std::sin(InPitchRadians), CosPitch * std::sin(InYawRadians)};
    }
}  // namespace

namespace Cbl::Demo::Scene
{

    void Camera::SetMode(CameraMode InMode) noexcept
    {
        Mode = InMode;
    }

    void Camera::SetFrame(CameraFrame InFrame) noexcept
    {
        Frame = InFrame;
    }

    CameraFrame Camera::GetFrame() const noexcept
    {
        return Frame;
    }

    void Camera::SetTarget(const Math::Vec3& InTarget) noexcept
    {
        Target = InTarget;
    }

    Math::Vec3 Camera::GetTarget() const noexcept
    {
        return Target;
    }

    CameraMode Camera::GetMode() const noexcept
    {
        return Mode;
    }

    const char* Camera::GetModeName() const noexcept
    {
        return (Mode == CameraMode::Orbit) ? "轨道" : "自由";
    }

    CameraMode Camera::ToggleMode() noexcept
    {
        if (Mode == CameraMode::Orbit)
        {
            // 自由相机继承当前眼位与视线方向，避免切换瞬间画面跳变。
            // 轨道俯仰角描述的是眼睛相对目标的高度角，与视线俯仰符号相反；
            // 视线方向与眼睛方位相反，因此偏航要转半圈。
            FlyPosition = GetEyePosition();
            FlyYawRadians = YawRadians + Pi;
            FlyPitchRadians = -PitchRadians;
            Mode = CameraMode::Fly;
        }
        else
        {
            Mode = CameraMode::Orbit;
        }

        return Mode;
    }

    void Camera::Orbit(float InDeltaYawRadians, float InDeltaPitchRadians) noexcept
    {
        YawRadians += InDeltaYawRadians;
        PitchRadians = std::clamp(PitchRadians + InDeltaPitchRadians, MinPitch, MaxPitch);
    }

    void Camera::SetOrbitAngles(float InYawRadians, float InPitchRadians) noexcept
    {
        YawRadians = InYawRadians;
        PitchRadians = std::clamp(InPitchRadians, MinPitch, MaxPitch);
    }

    void Camera::Look(float InDeltaYawRadians, float InDeltaPitchRadians) noexcept
    {
        FlyYawRadians += InDeltaYawRadians;
        FlyPitchRadians = std::clamp(FlyPitchRadians + InDeltaPitchRadians, MinPitch, MaxPitch);
    }

    void Camera::PanPixels(float InDeltaXPixels,
                           float InDeltaYPixels,
                           int32_t InViewportHeight,
                           float InSensitivity) noexcept
    {
        if (InViewportHeight <= 0)
        {
            return;
        }

        // 目标距离处，一个像素对应的世界长度。
        const float WorldPerPixel{(2.0F * Distance * std::tan(VerticalFovDegrees * DegreesToRadians * 0.5F)) /
                                  static_cast<float>(InViewportHeight)};

        const float WorldDeltaX{InDeltaXPixels * WorldPerPixel * InSensitivity};
        const float WorldDeltaY{InDeltaYPixels * WorldPerPixel * InSensitivity};

        const Math::Vec3 Forward{GetForwardDirection()};
        const bool ZUp{Frame == CameraFrame::ZUp};
        const Math::Vec3 UpAxis{ZUp ? Math::Vec3{0.0F, 0.0F, 1.0F} : Math::Vec3{0.0F, 1.0F, 0.0F}};
        const Math::Vec3 Right{Math::SafeNormalize(ZUp ? glm::cross(UpAxis, Forward) : glm::cross(Forward, UpAxis),
                                                   Math::Vec3{1.0F, 0.0F, 0.0F})};
        const Math::Vec3 Up{Math::SafeNormalize(ZUp ? glm::cross(Forward, Right) : glm::cross(Right, Forward), UpAxis)};

        // 场景跟随光标移动，因此注视点朝光标位移的反方向走。
        Target = Target + (Right * -WorldDeltaX) + (Up * WorldDeltaY);
    }

    void Camera::Fly(float InForward, float InRight, float InUp, float InDeltaSeconds) noexcept
    {
        if (!(InDeltaSeconds > 0.0F))
        {
            return;
        }

        const Math::Vec3 Forward{GetForwardDirection()};
        const bool ZUp{Frame == CameraFrame::ZUp};
        const Math::Vec3 UpAxis{ZUp ? Math::Vec3{0.0F, 0.0F, 1.0F} : Math::Vec3{0.0F, 1.0F, 0.0F}};
        const Math::Vec3 Right{Math::SafeNormalize(ZUp ? glm::cross(UpAxis, Forward) : glm::cross(Forward, UpAxis),
                                                   Math::Vec3{1.0F, 0.0F, 0.0F})};
        const Math::Vec3 Up{Math::SafeNormalize(ZUp ? glm::cross(Forward, Right) : glm::cross(Right, Forward), UpAxis)};

        const float Step{MoveSpeed * InDeltaSeconds};
        FlyPosition = FlyPosition + (Forward * (InForward * Step)) + (Right * (InRight * Step)) + (Up * (InUp * Step));
    }

    void Camera::Zoom(float InScale) noexcept
    {
        if (!(InScale > 0.0F))
        {
            return;
        }

        if (Mode == CameraMode::Orbit)
        {
            Distance = std::clamp(Distance * InScale, MinDistance, MaxDistance);
            return;
        }

        // 自由模式下滚轮调节飞行速度：向上滚变快。
        MoveSpeed = std::clamp(MoveSpeed / InScale, MinMoveSpeed, MaxMoveSpeed);
    }

    void Camera::SetDistance(float InDistance) noexcept
    {
        if (!(InDistance > 0.0F))
        {
            return;
        }

        Distance = std::clamp(InDistance, MinDistance, MaxDistance);
    }

    Math::Vec3 Camera::GetEyePosition() const noexcept
    {
        if (Mode == CameraMode::Fly)
        {
            return FlyPosition;
        }

        const float CosPitch{std::cos(PitchRadians)};
        const Math::Vec3 Offset{Frame == CameraFrame::ZUp ? Math::Vec3{Distance * CosPitch * std::cos(YawRadians),
                                                                       Distance * CosPitch * std::sin(YawRadians),
                                                                       Distance * std::sin(PitchRadians)}
                                                          : Math::Vec3{Distance * CosPitch * std::cos(YawRadians),
                                                                       Distance * std::sin(PitchRadians),
                                                                       Distance * CosPitch * std::sin(YawRadians)}};

        return Target + Offset;
    }

    Math::Vec3 Camera::GetForwardDirection() const noexcept
    {
        if (Mode == CameraMode::Fly)
        {
            return DirectionFromAngles(FlyYawRadians, FlyPitchRadians, Frame);
        }

        return Math::SafeNormalize(Target - GetEyePosition());
    }

    Math::Mat4 Camera::GetViewMatrix() const noexcept
    {
        const Math::Vec3 Eye{GetEyePosition()};
        const Math::Vec3 Forward{GetForwardDirection()};
        if (Frame == CameraFrame::YUp)
        {
            return glm::lookAt(Eye, Eye + Forward, {0.0F, 1.0F, 0.0F});
        }
        // L 帧：right = up x forward，视图矩阵因此 det = -1；与镜像导入组合后画面不翻。
        const Math::Vec3 UpAxis{0.0F, 0.0F, 1.0F};
        const Math::Vec3 Right{Math::SafeNormalize(glm::cross(UpAxis, Forward), Math::Vec3{1.0F, 0.0F, 0.0F})};
        const Math::Vec3 Up{Math::SafeNormalize(glm::cross(Forward, Right), UpAxis)};
        Math::Mat4 view{1.0F};
        view[0][0] = Right.x;
        view[1][0] = Right.y;
        view[2][0] = Right.z;
        view[0][1] = Up.x;
        view[1][1] = Up.y;
        view[2][1] = Up.z;
        view[0][2] = -Forward.x;
        view[1][2] = -Forward.y;
        view[2][2] = -Forward.z;
        view[3][0] = -glm::dot(Right, Eye);
        view[3][1] = -glm::dot(Up, Eye);
        view[3][2] = glm::dot(Forward, Eye);
        return view;
    }

    Math::Mat4 Camera::GetProjectionMatrix(float InAspectRatio) const noexcept
    {
        const float SafeAspect{InAspectRatio > 0.0F ? InAspectRatio : 1.0F};
        return glm::perspective(VerticalFovDegrees * DegreesToRadians, SafeAspect, NearPlane, FarPlane);
    }

    float Camera::GetDistance() const noexcept
    {
        return Distance;
    }

    float Camera::GetOrbitYaw() const noexcept
    {
        return (Mode == CameraMode::Fly) ? FlyYawRadians : YawRadians;
    }

    float Camera::GetOrbitPitch() const noexcept
    {
        return (Mode == CameraMode::Fly) ? FlyPitchRadians : PitchRadians;
    }

    float Camera::GetMoveSpeed() const noexcept
    {
        return MoveSpeed;
    }
}  // namespace Cbl::Demo::Scene
