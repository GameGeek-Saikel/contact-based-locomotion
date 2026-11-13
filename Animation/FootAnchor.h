// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootAnchor.h
 * @brief 单脚世界锚定原语：软权重、换脚交叉淡化、两骨 IK；只改显示姿态。
 *
 * 站立 pivot 与双支撑副脚锚定共用这一份实现：宿主每 tick 给出“希望锚定的脚 + 该脚当前
 * 世界参考点”，原语负责锚点建立/保持/重锚、渐入渐出与 IK。锚点在模型空间水平锁定，
 * 竖直保留动画踝高（地面重基另行处理）。
 */

#pragma once

#include <Animation/Math.h>
#include <Animation/Pose.h>
#include <Animation/Skeleton.h>

#include <cstdint>

namespace Cbl::Anim
{
    struct FootAnchorConfig
    {
        /** 渐入时间：权重从 0 到上限所需秒数。 */
        float FadeInSeconds{0.05F};

        /** 渐出时间：换脚/释放时旧锚点衰减到 0 所需秒数。 */
        float FadeOutSeconds{0.20F};

        /** 权重上限；双支撑副脚用 <1 的软权重。 */
        float MaxWeight{1.0F};

        /** 两骨 IK 的可达范围比例。 */
        float MaxReachScale{0.985F};

        /** >0：锚定持续超过它就按当前脚位重锚（站立 pivot 用 0.40 s，避免整段转身拧腿）。 */
        float RefreshSeconds{0.0F};

        /**
         * @brief 锚点与动画脚的距离超过它就释放，单位 m；<=0 表示不释放。
         *
         * 锚点是世界固定的：身体减速、转向或在踏面上滑动时，脚与锚点的距离会一直
         * 变大，两骨 IK 只能把腿拉直，最后释放时整条腿弹回。这个阈值让锚点在腿被
         * 拉直之前就渐出，脚按动画轨迹落地。
         */
        float BreakDistance{0.16F};
    };

    /** 锚定原语的逐 tick 读数：探针用它抓“脚粘住、腿被拉长”。 */
    struct FootAnchorDebug
    {
        bool Active{false};
        std::int32_t Foot{-1};
        /** 当前锚定权重 [0, 1]。 */
        float Weight{0.0F};
        /** 锚点与动画脚在模型空间的水平距离，单位 m。 */
        float StretchMeters{0.0F};
        /** 连续锚定时间，单位 s。 */
        float PlantedSeconds{0.0F};
        /** 本 tick 是否因为超过 BreakDistance 释放。 */
        bool Broke{false};
    };

    class FootAnchorLock
    {
    public:
        void Reset() noexcept;

        /**
         * @brief 推进一 tick：选锚点、渐变权重并写 IK。
         *
         * @param InOutPose 待修改的显示姿态。
         * @param InSkeleton 骨架。
         * @param InFoot 希望锚定的脚；<0 表示释放（旧锚点按渐出继续衰减）。
         * @param InFootWorld 该脚当前的世界参考点；建立锚点或重锚时使用。
         * @param InBodyPosition 角色世界位置（模型原点）。
         * @param InBodyYaw 角色朝向，用于锚点世界/模型空间换算。
         * @param InDeltaSeconds 步长。
         * @param InConfig 渐入/渐出/权重/重锚配置。
         * @param OutDebug 可选的逐 tick 读数；传 nullptr 时不写。
         */
        void Tick(Pose& InOutPose,
                  const Skeleton& InSkeleton,
                  std::int32_t InFoot,
                  const Vec3& InFootWorld,
                  const Vec3& InBodyPosition,
                  float InBodyYaw,
                  float InDeltaSeconds,
                  const FootAnchorConfig& InConfig,
                  FootAnchorDebug* OutDebug = nullptr) noexcept;

        /** @return 当前或正在释放的锚点是否存在。 */
        [[nodiscard]] bool IsActive() const noexcept;

        /** @return 当前锚定的脚；没有锚定时为 -1。 */
        [[nodiscard]] std::int32_t Foot() const noexcept;

        /** @return 当前锚定权重；没有锚定时为 0。 */
        [[nodiscard]] float Weight() const noexcept;

    private:
        struct Slot
        {
            bool Active{false};
            std::int32_t Foot{-1};
            Vec3 AnchorWorld{};
            float Weight{0.0F};
            float PlantedSeconds{0.0F};
        };

        void MoveActiveToPrevious() noexcept;

        [[nodiscard]] bool ApplySlot(Pose& InOutPose,
                                     const Skeleton& InSkeleton,
                                     const Slot& InSlot,
                                     const Vec3& InBodyPosition,
                                     float InBodyYaw,
                                     float InMaxReachScale) const noexcept;

        Slot Active{};
        Slot Previous{};
    };
}  // namespace Cbl::Anim
