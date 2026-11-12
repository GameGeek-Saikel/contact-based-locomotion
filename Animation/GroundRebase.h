// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GroundRebase.h
 * @brief 先埋后抬的地面重基：根竖直偏移 + 逐脚抬升 + 二次穿透修正。
 *
 * 输入支撑面已在模型空间；根偏移只写姿势，不写 CanonicalState。
 *
 * @note 这是**支撑面输入**版（运行时内部，默认关闭）。需要逐点探针、台阶/坡面脚掌
 *       与摆动净空的完整显示层接地见 @c Animation/FootGrounding.h——那条路径是宿主
 *       与 Demo 共用的唯一实现。两条路径不叠加使用。
 */

#pragma once

#include <Animation/Database.h>
#include <Animation/Pose.h>
#include <Animation/Types.h>

#include <array>
#include <cstdint>

namespace Cbl::Anim
{
    struct GroundRebaseResult
    {
        float RootOffset{0.0F};
        std::array<float, MaxFeet> FootLift{};
        std::uint32_t FootCount{0U};
        std::uint32_t Flags{0U};
    };

    class GroundRebaseSolver
    {
    public:
        void Reset() noexcept;

        /** @param InAirborne 为 true 时完全关闭重基；落地首帧由调用方传 true。 */
        void Apply(Pose& InOutPose,
                   const Skeleton& InSkeleton,
                   const MotionFrame& InFrame,
                   const MotionQuery& InQuery,
                   bool InAirborne,
                   const GroundRebaseConfig& InConfig,
                   GroundRebaseResult& OutResult,
                   const FootLockConfig& InFootConfig = FootLockConfig{}) noexcept;

    private:
        GroundRebaseResult LastResult{};
    };
}  // namespace Cbl::Anim
