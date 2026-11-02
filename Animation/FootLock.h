// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootLock.h
 * @brief 支撑相脚锚定、两骨解析 IK 与释放状态机。
 *
 * 脚锁在模型空间工作：查询支撑面由宿主适配器转换到模型空间，报告锚点再在桥接层转回世界。
 */

#pragma once

#include <Animation/Database.h>
#include <Animation/Pose.h>
#include <Animation/Serialization.h>
#include <Animation/Types.h>

#include <array>
#include <cstdint>

namespace Cbl::Anim
{
    struct FootLockState
    {
        FootLockPhase Phase{FootLockPhase::Swing};
        ReleaseReason Release{ReleaseReason::None};
        /** 模型空间锚点，供报告/桥接使用。 */
        Vec3 Anchor{};
        /** 世界空间锚点；真正保持不动的接触点。 */
        Vec3 AnchorWorld{};
        Vec3 GroundNormal{0.0F, 1.0F, 0.0F};
        Vec3 GroundNormalWorld{0.0F, 1.0F, 0.0F};
        Vec3 PlatformVelocity{};
        float GroundOffset{0.0F};
        float Blend{0.0F};
        float PlantedSeconds{0.0F};
        float ReleaseSeconds{0.0F};
        bool HasAnchor{false};
    };

    class FootLockSolver
    {
    public:
        void Initialize(std::uint32_t InFootCount);

        void Reset() noexcept;

        /** 处理所有脚；必要时批量改写局部旋转并重算一次全局。 */
        void Tick(Pose& InOutPose,
                  const Skeleton& InSkeleton,
                  const MotionFrame& InFrame,
                  const MotionQuery& InQuery,
                  float InDeltaSeconds,
                  bool InClipChanged,
                  bool InTeleport,
                  const FootLockConfig& InConfig,
                  std::array<FootReport, MaxFeet>& OutReports,
                  std::uint32_t& OutFootCount,
                  bool InAllowPlant = true) noexcept;

        [[nodiscard]] const FootLockState& GetState(std::uint32_t InFoot) const noexcept;

        void WriteState(ByteWriter& InOutWriter) const;

        [[nodiscard]] bool ReadState(ByteReader& InOutReader);

    private:
        std::array<FootLockState, MaxFeet> States{};
        std::uint32_t FootCount{0U};
    };

    /** 两骨解析 IK；target 为脚参考点（趾/跟平均），内部换算到踝目标。 */
    [[nodiscard]] bool SolveTwoBoneIk(Pose& InOutPose,
                                      const Skeleton& InSkeleton,
                                      const FootDefinition& InFoot,
                                      const Vec3& InTargetModel,
                                      const FootLockConfig& InConfig,
                                      bool* OutClamped = nullptr,
                                      const Vec3* InPole = nullptr) noexcept;
}  // namespace Cbl::Anim
