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

        /** 身体脚下支撑面的法线（世界空间）；融合档由内核地面跟随给出。 */
        Anim::Vec3 SupportNormal{0.0F, 1.0F, 0.0F};

        bool HasSupportNormal{false};
    };

    /**
     * @brief 由移动配置换算出的动画层接地配置（探针窗口覆盖一级台阶）。
     *
     * @param InBodyOwnsHeight 身体竖向是否由位移层**逐 tick 精确**给出（融合档 = true、动画子集
     *        = false）。两种模式都让显示根追最低的那只脚，但融合档只在**倾斜**支撑面上追：
     *        坡面上前后脚的支撑面相差 跨距 × tanθ（32°、跨距 0.2 m 时 12 cm），直立的姿态里
     *        后面的腿会够不到地，需要根微蹲几厘米把腿放回可达范围；平地与踏面（法线竖直）
     *        追脚只会把连续曲线拽回锯齿。
     */
    [[nodiscard]] FootGroundingConfig MakeFootGroundingConfig(const LabMoveConfig& InMove,
                                                              bool InBodyOwnsHeight = false,
                                                              bool InRun = false) noexcept;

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
