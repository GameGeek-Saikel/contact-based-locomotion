// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabFootGrounding.cpp
 * @brief Demo 侧接地适配：场景查询 -> 动画层支撑探针；配置换算与调用转发。
 */

#include <AnimationLab/Lab/LabFootGrounding.h>

#include <AnimationLab/Lab/LabState.h>

#include <Demo/Kit/Scene/SceneCollision.h>

#include <algorithm>

namespace
{
    [[nodiscard]] Cbl::Anim::GroundProbeSample ProbeSceneGround(const Cbl::Anim::Vec3& InOrigin,
                                                                float InDistance,
                                                                const void* InUserData) noexcept
    {
        Cbl::Anim::GroundProbeSample sample{};
        const auto* collision{static_cast<const Cbl::Demo::Scene::SceneCollision*>(InUserData)};
        if (collision == nullptr)
        {
            return sample;
        }
        const Cbl::Demo::Scene::SurfaceHit hit{
            collision->RaycastDown(Cbl::Demo::Math::Vec3{InOrigin.X, InOrigin.Y, InOrigin.Z}, InDistance)};
        if (!hit.HasHit)
        {
            return sample;
        }
        sample.HasHit = true;
        sample.Point = Cbl::Anim::Vec3{hit.Point.x, hit.Point.y, hit.Point.z};
        sample.Normal = Cbl::Anim::Vec3{hit.Normal.x, hit.Normal.y, hit.Normal.z};
        return sample;
    }
}  // namespace

namespace Cbl::Demo::AnimationLab
{
    FootGroundingConfig MakeFootGroundingConfig(const LabMoveConfig& InMove, bool InRootFollowFeet) noexcept
    {
        FootGroundingConfig config{};
        config.Enabled = InMove.EnableFootGrounding;
        config.RootFollowFeet = InRootFollowFeet;
        // 探针窗口覆盖一级台阶（见 GroundingConfig::ProbeUp），不能取满移动壳的
        // 台阶高：球部本身比脚底低 4.5 cm，取 0.30 m 会看到上两级的踏面。
        config.ProbeUp = std::min(config.ProbeUp, std::max(0.05F, InMove.StepHeightMeters));
        config.MaxRootLower = std::max(config.MaxRootLower, InMove.StepHeightMeters);
        // 摆动脚跨台阶的净空上限跟着移动壳的台阶高走：0.30 m 的台阶要抬得比 @c MaxFootLift 高，
        // 否则摆动脚还没抬过立面就已经插进去了（"程序化抬脚没跟上台阶"）。
        config.SwingMaxLift = std::max(config.SwingMaxLift, InMove.StepHeightMeters + 0.06F);
        return config;
    }

    void UpdateFootGrounding(FootGroundingState& InOutState,
                             const FootGroundingConfig& InConfig,
                             const FootGroundingInput& InInput,
                             const Anim::Skeleton& InSkeleton,
                             Anim::Pose& InOutPose,
                             FootGroundingDebug& OutDebug) noexcept
    {
        Anim::GroundingInput input{};
        input.Probe = ProbeSceneGround;
        input.ProbeUserData = InInput.Collision;
        input.Report = InInput.Report;
        input.Position = InInput.Position;
        input.Yaw = InInput.Yaw;
        input.Velocity = InInput.Velocity;
        input.HasMoveInput = InInput.HasMoveInput;
        input.DeltaSeconds = InInput.DeltaSeconds;
        Anim::UpdateGrounding(InOutState, InConfig, input, InSkeleton, InOutPose, OutDebug);
    }
}  // namespace Cbl::Demo::AnimationLab
