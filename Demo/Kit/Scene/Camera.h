// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Camera.h
 * @brief 测试场景相机：轨道模式与自由飞行模式。
 */

#pragma once

#include <Demo/Kit/Math/Types.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace Cbl::Demo::Scene
{
    /** 相机工作模式。 */
    enum class CameraMode : uint8_t
    {
        // 轨道模式：相机围绕注视点旋转，始终对准目标。
        Orbit = 0,

        // 自由模式：相机位置与朝向独立，可用按键飞行。
        Fly = 1,
    };

    /**
     * @brief 相机所在的世界帧。
     *
     * YUp 是旧的 glTF/OpenGL 帧；ZUp 是项目 L 帧（+X 前、+Y 右、+Z 上）。L 帧的视图矩阵
     * 带一次镜像（right = up x forward），与镜像导入的几何组合后 winding 不变。
     */
    enum class CameraFrame : uint8_t
    {
        YUp = 0,

        ZUp = 1,
    };

    /** 相机跟随的竖直平滑状态。 */
    struct CameraFollowState
    {
        bool Initialized{false};
        float VerticalTarget{0.0F};
    };

    /**
     * @brief 平滑相机跟随目标：水平即时跟随，竖直低通 + 速率上限。
     *
     * 上台阶、跨台阶和坡面阶跃会让角色根高度瞬间变化；直接把根部位置写入注视点，
     * 画面就会跟着单帧上下跳。这里只平滑 Y：XZ 仍即时跟随，避免转向/位移出现延迟。
     *
     * @param InDeltaSeconds 本帧时间步；会钳到 0.1 s，避免长帧后一次性追平。
     * @param InHalfLife 竖直跟随的半衰期，默认 0.10 s。
     * @param InMaxVerticalSpeed 竖直跟随的最大速度，默认 4 m/s。
     * @return 平滑后的注视点；首次调用直接返回目标，避免加载时从默认高度滑入。
     */
    [[nodiscard]] inline Math::Vec3 SmoothFollowTarget(CameraFollowState& InOutState,
                                                       const Math::Vec3& InTarget,
                                                       float InDeltaSeconds,
                                                       float InHalfLife = 0.10F,
                                                       float InMaxVerticalSpeed = 4.0F) noexcept
    {
        if (!InOutState.Initialized)
        {
            InOutState.VerticalTarget = InTarget.y;
            InOutState.Initialized = true;
            return InTarget;
        }

        const float delta{std::clamp(InDeltaSeconds, 0.0F, 0.10F)};
        if (!(delta > 0.0F))
        {
            return Math::Vec3{InTarget.x, InOutState.VerticalTarget, InTarget.z};
        }

        const float alpha{1.0F - std::exp(-0.6931472F * delta / std::max(InHalfLife, 1.0e-3F))};
        const float relaxed{InOutState.VerticalTarget + ((InTarget.y - InOutState.VerticalTarget) * alpha)};
        const float maxStep{InMaxVerticalSpeed * delta};
        InOutState.VerticalTarget =
            std::clamp(relaxed, InOutState.VerticalTarget - maxStep, InOutState.VerticalTarget + maxStep);
        return Math::Vec3{InTarget.x, InOutState.VerticalTarget, InTarget.z};
    }

    /**
     * 场景相机。
     *
     * 两种模式各有一套独立状态：进入自由模式时以当前轨道视角为起点，保证画面连续；
     * 切回轨道模式时恢复原来的构图。因此按 F 来回切换不会丢失视角。
     *
     * @note 本类不是线程安全的；只在主线程使用。
     */
    class Camera
    {
    public:
        /** 直接设置模式，不做视角过渡。 */
        void SetMode(CameraMode InMode) noexcept;

        /** 设置世界帧；只影响眼位、飞行方向与视图基。 */
        void SetFrame(CameraFrame InFrame) noexcept;

        [[nodiscard]] CameraFrame GetFrame() const noexcept;

        [[nodiscard]] CameraMode GetMode() const noexcept;

        [[nodiscard]] const char* GetModeName() const noexcept;

        /**
         * 切换模式。
         *
         * 轨道 → 自由：自由相机继承当前眼位与视线方向，画面不跳变。
         * 自由 → 轨道：恢复此前的轨道构图。
         *
         * @return 切换后的模式。
         */
        [[nodiscard]] CameraMode ToggleMode() noexcept;

        /** 绕注视点旋转（轨道模式）。 */
        void Orbit(float InDeltaYawRadians, float InDeltaPitchRadians) noexcept;

        /**
         * 直接设置轨道视角（偏航 / 俯仰，弧度）。
         *
         * 用途：命令行或调试视图从固定机位截图，例如俯仰角 0 得到水平地平线，便于判断碰撞代理与
         * 模型是否贴合。俯仰角按 @ref Orbit 的同一量程钳制。
         */
        void SetOrbitAngles(float InYawRadians, float InPitchRadians) noexcept;

        /**
         * 在屏幕平面内平移注视点（轨道模式）。
         *
         * 像素位移按当前距离与垂直视场角换算成世界位移，因此推拉后手感一致。
         */
        void PanPixels(float InDeltaXPixels,
                       float InDeltaYPixels,
                       int32_t InViewportHeight,
                       float InSensitivity) noexcept;

        /** 原地转头（自由模式）。 */
        void Look(float InDeltaYawRadians, float InDeltaPitchRadians) noexcept;

        /**
         * 沿相机自身基向量飞行（自由模式）。
         *
         * @param InForward     前后分量，正为前进。
         * @param InRight       左右分量，正为向右。
         * @param InUp          升降分量，正为上升。
         * @param InDeltaSeconds 步长，单位秒。
         */
        void Fly(float InForward, float InRight, float InUp, float InDeltaSeconds) noexcept;

        /** 轨道模式调整观察距离；自由模式调整飞行速度。 */
        void Zoom(float InScale) noexcept;

        /** 设置轨道观察距离，内部钳制到合法范围。 */
        void SetDistance(float InDistance) noexcept;

        /** @return 相机在世界空间中的位置。 */
        [[nodiscard]] Math::Vec3 GetEyePosition() const noexcept;

        /** @return 视线方向，单位向量。 */
        [[nodiscard]] Math::Vec3 GetForwardDirection() const noexcept;

        [[nodiscard]] Math::Mat4 GetViewMatrix() const noexcept;

        /** @param InAspectRatio 宽高比；非正时按 1 处理。 */
        [[nodiscard]] Math::Mat4 GetProjectionMatrix(float InAspectRatio) const noexcept;

        /** @return 当前轨道观察距离，单位 m。 */
        [[nodiscard]] float GetDistance() const noexcept;

        /** @return 当前轨道偏航角（眼睛方位，弧度）；自由模式返回飞行偏航。 */
        [[nodiscard]] float GetOrbitYaw() const noexcept;

        /** @return 当前轨道俯仰角（眼睛高度角，弧度）；自由模式返回飞行俯仰。 */
        [[nodiscard]] float GetOrbitPitch() const noexcept;

        /** 设置轨道注视点；跟随模式下每帧由角色位置写入。 */
        void SetTarget(const Math::Vec3& InTarget) noexcept;

        /** @return 当前轨道注视点。 */
        [[nodiscard]] Math::Vec3 GetTarget() const noexcept;

        /** @return 当前飞行速度，单位 m/s。 */
        [[nodiscard]] float GetMoveSpeed() const noexcept;

    private:
        CameraMode Mode{CameraMode::Orbit};

        CameraFrame Frame{CameraFrame::YUp};

        Math::Vec3 Target{0.0F, 0.95F, 0.0F};
        float Distance{9.0F};
        float YawRadians{0.85F};
        float PitchRadians{0.32F};

        Math::Vec3 FlyPosition{0.0F, 1.5F, 8.0F};
        float FlyYawRadians{0.85F};
        float FlyPitchRadians{0.0F};
        float MoveSpeed{6.0F};

        float VerticalFovDegrees{50.0F};
        float NearPlane{0.1F};
        float FarPlane{400.0F};
    };
}  // namespace Cbl::Demo::Scene
