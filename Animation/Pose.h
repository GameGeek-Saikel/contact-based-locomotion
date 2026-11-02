// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Pose.h
 * @brief 姿态容器、PoseHistory 与 inertialization 过渡。
 *
 * 姿态只保存局部 TRS；全局变换按骨架父子序一次求值。PoseHistory 保存最终局部姿态，
 * 供查询特征、根速度与回放使用。
 */

#pragma once

#include <Animation/Math.h>
#include <Animation/Serialization.h>
#include <Animation/Skeleton.h>
#include <Animation/Types.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace Cbl::Anim
{
    class Pose
    {
    public:
        std::vector<Transform> Local;
        std::vector<Transform> Global;

        void Resize(std::size_t InJointCount);

        void Reset(const Skeleton& InSkeleton);

        /** 按骨架父子序求值；父序缺失时退回逐关节链式组合。 */
        void ComputeGlobals(const Skeleton& InSkeleton) noexcept;

        [[nodiscard]] bool IsValid(std::size_t InJointCount) const noexcept;

        [[nodiscard]] Vec3 JointPosition(std::int32_t InJoint) const noexcept;

        [[nodiscard]] Quat JointRotation(std::int32_t InJoint) const noexcept;
    };

    /** 在两个同拓扑局部姿态之间插值；目标帧缺失时退回 alpha=0。 */
    void SamplePose(const std::vector<Transform>& InFrom,
                    const std::vector<Transform>* InTo,
                    float InAlpha,
                    Pose& OutPose) noexcept;

    class PoseHistory
    {
    public:
        void Initialize(std::size_t InCapacity, std::size_t InJointCount);

        void Push(const Pose& InPose);

        void Clear() noexcept;

        [[nodiscard]] std::uint32_t Count() const noexcept;

        void WriteState(ByteWriter& InOutWriter) const;

        [[nodiscard]] bool ReadState(ByteReader& InOutReader, const Skeleton& InSkeleton);

        /** @return age=0 最新，age=1 上一帧；越界返回 nullptr。 */
        [[nodiscard]] const Pose* AtAge(std::uint32_t InAge) const noexcept;

        [[nodiscard]] const Pose* Latest() const noexcept;

        [[nodiscard]] std::size_t Capacity() const noexcept;

    private:
        std::vector<Pose> Frames;
        std::size_t Head{0U};
        std::uint32_t Size{0U};
    };

    class Inertialization
    {
    public:
        void Initialize(std::size_t InJointCount);

        void Reset() noexcept;

        /** 以 old/oldPrev 与 new/newNext 的差分建立偏移与速度；保持当前输出连续。 */
        void Begin(const Pose& InOldPose,
                   const Pose* InOldPrevious,
                   const Pose& InNewPose,
                   const Pose* InNewNext,
                   float InDeltaSeconds,
                   const InertializationConfig& InConfig) noexcept;

        /** 将当前偏移写进局部姿态。 */
        void Apply(Pose& InOutPose) const noexcept;

        /** 衰减并积分一步；到达时长或偏移可忽略时自动结束。 */
        void Advance(float InDeltaSeconds, const InertializationConfig& InConfig) noexcept;

        /** 直接写入 source→target 的姿态差（weight=0 为 source，1 为 target），供双片段 crossfade 使用。 */
        void SetBlend(const Pose& InSource, const Pose& InTarget, float InWeight) noexcept;

        [[nodiscard]] bool IsActive() const noexcept;

        [[nodiscard]] float Elapsed() const noexcept;

        [[nodiscard]] bool WasTruncated() const noexcept;

        void ClearTruncated() noexcept;

        /** 当前输出姿态（基姿态 + 偏移），用于连续切换时重定基准。 */
        [[nodiscard]] bool BuildCurrentPose(const Pose& InBasePose, Pose& OutPose) const noexcept;

        void WriteState(ByteWriter& InOutWriter) const;

        [[nodiscard]] bool ReadState(ByteReader& InOutReader);

    private:
        std::vector<Vec3> TranslationOffset;
        std::vector<Quat> RotationOffset;
        std::vector<Vec3> TranslationVelocity;
        std::vector<Vec3> AngularVelocity;
        float ElapsedSeconds{0.0F};
        bool Active{false};
        bool Truncated{false};
    };
}  // namespace Cbl::Anim
