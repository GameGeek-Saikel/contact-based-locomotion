// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file RootMotion.h
 * @brief 根运动账本与 distance matching 播放率。
 *
 * 账本只输出有界姿势偏移/请求，不写 CanonicalState。实际根运动、合成 distance track 与
 * 代码位移在这里对账；合成距离不会进入物理根运动。
 */

#pragma once

#include <Animation/Math.h>
#include <Animation/Pose.h>
#include <Animation/Serialization.h>
#include <Animation/Types.h>

#include <cstdint>

namespace Cbl::Anim
{
    struct DistanceMatchingConfig
    {
        float MinScale{0.2F};
        float MaxScale{1.5F};
        float MinBodySpeed{0.05F};
    };

    class RootMotionLedger
    {
    public:
        void Reset() noexcept;

        /** 请求模式；带迟滞，切换 tick 单写。 */
        void SetRequestedMode(AuthorityMode InMode, const MotionLedgerConfig& InConfig) noexcept;

        /**
         * @brief 对账一步。
         *
         * @param InBodyDeltaWorld 代码位移（世界）。
         * @param InAnimationDeltaWorld 实际动画根位移（世界）；合成 distance track 应传零。
         * @param InBodyYawDelta 代码朝向变化。
         * @param InAnimationYawDelta 实际动画根朝向变化。
         * @param InYaw 当前角色朝向，用于把世界残差转成模型空间。
         */
        void Tick(const Vec3& InBodyDeltaWorld,
                  const Vec3& InAnimationDeltaWorld,
                  float InBodyYawDelta,
                  float InAnimationYawDelta,
                  float InYaw,
                  float InDeltaSeconds,
                  const MotionLedgerConfig& InConfig) noexcept;

        /** 把当前姿势偏移写进根；偏移在模型空间。 */
        void ApplyToPose(Pose& InOutPose, const Skeleton& InSkeleton) noexcept;

        [[nodiscard]] const MotionLedgerState& GetState() const noexcept;

        [[nodiscard]] bool WasClamped() const noexcept;

        void ClearClamped() noexcept;

        void WriteState(ByteWriter& InOutWriter) const;

        [[nodiscard]] bool ReadState(ByteReader& InOutReader);

        /** @return 代码速度/片段标定速度，钳在 [MinScale, MaxScale]。 */
        [[nodiscard]] static float ComputePlaybackScale(float InBodySpeedMps,
                                                        float InAuthoredSpeedMps,
                                                        const DistanceMatchingConfig& InConfig) noexcept;

    private:
        MotionLedgerState State{};
        AuthorityMode RequestedMode{AuthorityMode::Blended};
        std::uint32_t RequestedModeTicks{0U};
        bool Clamped{false};
    };
}  // namespace Cbl::Anim
