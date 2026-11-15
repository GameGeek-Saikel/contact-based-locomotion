// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabFootGrounding.h
 * @brief 动画 Lab 的接地适配：把 `SceneCollision` 的竖直查询接进动画层接地。
 *
 * 接地算法本身在 [Animation/FootGrounding.h](../Animation/FootGrounding.h)：
 * 一处实现、宿主只提供支撑探针。本文件只保留 Demo 类型别名、探针装接与配置换算，
 * 不再复制一份显示层接地。
 */

#pragma once

#include <Animation/FootGrounding.h>

#include <array>
#include <cstdint>

namespace Cbl::Demo
{
    namespace Scene
    {
        class SceneCollision;
    }
}  // namespace Cbl::Demo

namespace Cbl::Demo::AnimationLab
{
    namespace Anim = Cbl::Anim;
    namespace Scene = Cbl::Demo::Scene;

    struct LabMoveConfig;

    using FootGroundingPhase = Anim::GroundingPhase;
    using FootGroundingFlag = Anim::GroundingFlag;
    using FootGroundingConfig = Anim::GroundingConfig;
    using FootGroundingFootState = Anim::GroundingFootState;
    using FootGroundingState = Anim::GroundingState;
    using FootGroundingDebug = Anim::GroundingDebug;

    /** 本文件只做 Demo 侧装接：场景碰撞指针、脚相位报告与移动状态。 */
    struct FootGroundingInput
    {
        const Scene::SceneCollision* Collision{nullptr};

        const Anim::MotionReport* Report{nullptr};

        Anim::Vec3 Position{};

        float Yaw{0.0F};

        Anim::Vec3 Velocity{};

        bool HasMoveInput{false};

        float DeltaSeconds{0.0F};
    };

    /**
     * @brief 由移动配置换算出的动画层接地配置（探针窗口覆盖一级台阶）。
     *
     * @param InRootFollowFeet 行走时显示根是否追最低的那只脚：身体高度由内核地面跟随**连续**
     *        给出时（融合档）传 false；身体高度来自中心射线时（动画子集）传 true。
     */
    [[nodiscard]] FootGroundingConfig MakeFootGroundingConfig(const LabMoveConfig& InMove,
                                                              bool InRootFollowFeet = true) noexcept;

    /**
     * @brief 对显示姿态做支撑面探测、显示根重基与逐脚竖直 IK。
     *
     * 只写显示姿态的根局部平移、踝旋转与腿局部旋转；不移动角色位置、不改水平脚位。
     */
    void UpdateFootGrounding(FootGroundingState& InOutState,
                             const FootGroundingConfig& InConfig,
                             const FootGroundingInput& InInput,
                             const Anim::Skeleton& InSkeleton,
                             Anim::Pose& InOutPose,
                             FootGroundingDebug& OutDebug) noexcept;
}  // namespace Cbl::Demo::AnimationLab
