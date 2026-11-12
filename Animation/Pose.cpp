// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-Locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Pose.cpp
 * @brief 姿态求值、历史缓冲与 inertialization。
 */

#include <Animation/Pose.h>

#include <algorithm>
#include <cmath>

namespace
{
    using Cbl::Anim::InertializationConfig;
    using Cbl::Anim::Pose;
    using Cbl::Anim::Quat;
    using Cbl::Anim::Transform;
    using Cbl::Anim::Vec3;

    [[nodiscard]] Vec3 AngularVelocityOf(const Quat& InDelta, float InDeltaSeconds) noexcept
    {
        Quat delta{Cbl::Anim::Normalize(InDelta)};
        if (delta.W < 0.0F)
        {
            delta = -delta;
        }
        const float clamped{Cbl::Anim::Clamp(delta.W, -1.0F, 1.0F)};
        const float angle{2.0F * std::acos(clamped)};
        const Vec3 axis{delta.X, delta.Y, delta.Z};
        const float sine{std::sqrt((axis.X * axis.X) + (axis.Y * axis.Y) + (axis.Z * axis.Z))};
        const Vec3 direction{(sine > 1.0e-6F) ? (axis * (1.0F / sine)) : Vec3{1.0F, 0.0F, 0.0F}};
        if (!(InDeltaSeconds > 0.0F))
        {
            return Vec3{};
        }
        return direction * (angle / InDeltaSeconds);
    }

    [[nodiscard]] bool IsSmall(const Vec3& InValue) noexcept
    {
        return Cbl::Anim::LengthSquared(InValue) < 1.0e-10F;
    }

    [[nodiscard]] float RotationAngle(const Quat& InValue) noexcept
    {
        const Quat value{Cbl::Anim::Normalize(InValue)};
        return 2.0F * std::acos(Cbl::Anim::Clamp(std::fabs(value.W), -1.0F, 1.0F));
    }
}  // namespace

namespace Cbl::Anim
{
    void Pose::Resize(std::size_t InJointCount)
    {
        Local.resize(InJointCount);
        Global.resize(InJointCount);
    }

    void Pose::Reset(const Skeleton& InSkeleton)
    {
        Local.resize(InSkeleton.Joints.size());
        Global.resize(InSkeleton.Joints.size());
        for (std::size_t index{0U}; index < InSkeleton.Joints.size(); ++index)
        {
            Local[index] = InSkeleton.Joints[index].BindLocal;
            Global[index] = Local[index];
        }
        ComputeGlobals(InSkeleton);
    }

    void Pose::ComputeGlobals(const Skeleton& InSkeleton) noexcept
    {
        if (Local.empty() || (Local.size() != InSkeleton.Joints.size()))
        {
            return;
        }
        Global.resize(Local.size());

        const std::vector<std::int32_t>& order{InSkeleton.GetParentOrder()};
        if (order.size() == Local.size())
        {
            for (const std::int32_t joint : order)
            {
                const std::size_t index{static_cast<std::size_t>(joint)};
                const std::int32_t parent{InSkeleton.Joints[index].Parent};
                Global[index] =
                    (parent >= 0) ? Compose(Global[static_cast<std::size_t>(parent)], Local[index]) : Local[index];
            }
            return;
        }

        for (std::size_t index{0U}; index < Local.size(); ++index)
        {
            Transform result{Local[index]};
            std::int32_t parent{InSkeleton.Joints[index].Parent};
            std::uint32_t guard{0U};
            while ((parent >= 0) && (parent < static_cast<std::int32_t>(Local.size())) && (guard < Local.size()))
            {
                result = Compose(Local[static_cast<std::size_t>(parent)], result);
                parent = InSkeleton.Joints[static_cast<std::size_t>(parent)].Parent;
                ++guard;
            }
            Global[index] = result;
        }
    }

    bool Pose::IsValid(std::size_t InJointCount) const noexcept
    {
        return (Local.size() == InJointCount) && (Global.size() == InJointCount);
    }

    Vec3 Pose::JointPosition(std::int32_t InJoint) const noexcept
    {
        if ((InJoint < 0) || (InJoint >= static_cast<std::int32_t>(Global.size())))
        {
            return Vec3{};
        }
        return Global[static_cast<std::size_t>(InJoint)].Translation;
    }

    Quat Pose::JointRotation(std::int32_t InJoint) const noexcept
    {
        if ((InJoint < 0) || (InJoint >= static_cast<std::int32_t>(Global.size())))
        {
            return Quat{};
        }
        return Normalize(Global[static_cast<std::size_t>(InJoint)].Rotation);
    }

    float RootBoneYawOffset(const Pose& InPose, const Skeleton& InSkeleton) noexcept
    {
        const std::int32_t rootJoint{InSkeleton.RootJoint};
        if ((rootJoint < 0) || (static_cast<std::size_t>(rootJoint) >= InPose.Global.size()))
        {
            return 0.0F;
        }
        const Vec3 forward{
            Rotate(Normalize(InPose.Global[static_cast<std::size_t>(rootJoint)].Rotation), Vec3{0.0F, 0.0F, 1.0F})};
        const Vec3 bindForward{Rotate(Normalize(InSkeleton.GetBindGlobal(rootJoint).Rotation), Vec3{0.0F, 0.0F, 1.0F})};
        const float currentYaw{static_cast<float>(std::atan2(forward.X, forward.Z))};
        const float bindYaw{static_cast<float>(std::atan2(bindForward.X, bindForward.Z))};
        const float delta{currentYaw - bindYaw};
        return static_cast<float>(std::atan2(std::sin(delta), std::cos(delta)));
    }
    void SamplePose(const std::vector<Transform>& InFrom,
                    const std::vector<Transform>* InTo,
                    float InAlpha,
                    Pose& OutPose) noexcept
    {
        OutPose.Local.resize(InFrom.size());
        if ((InTo == nullptr) || (InTo->size() != InFrom.size()))
        {
            OutPose.Local = InFrom;
            return;
        }

        const float alpha{Clamp(InAlpha, 0.0F, 1.0F)};
        for (std::size_t index{0U}; index < InFrom.size(); ++index)
        {
            const Transform& from{InFrom[index]};
            const Transform& to{(*InTo)[index]};
            OutPose.Local[index].Translation = Lerp(from.Translation, to.Translation, alpha);
            OutPose.Local[index].Rotation = Slerp(from.Rotation, to.Rotation, alpha);
            OutPose.Local[index].Scale = Lerp(from.Scale, to.Scale, alpha);
        }
    }

    void PoseHistory::Initialize(std::size_t InCapacity, std::size_t InJointCount)
    {
        Frames.assign(InCapacity, Pose{});
        for (Pose& frame : Frames)
        {
            frame.Resize(InJointCount);
        }
        Head = 0U;
        Size = 0U;
    }

    void PoseHistory::Push(const Pose& InPose)
    {
        if (Frames.empty() || !InPose.IsValid(Frames.front().Local.size()))
        {
            return;
        }
        Frames[Head] = InPose;
        Head = (Head + 1U) % Frames.size();
        Size = std::min(Size + 1U, static_cast<std::uint32_t>(Frames.size()));
    }

    void PoseHistory::Clear() noexcept
    {
        Head = 0U;
        Size = 0U;
    }

    std::uint32_t PoseHistory::Count() const noexcept
    {
        return Size;
    }

    const Pose* PoseHistory::AtAge(std::uint32_t InAge) const noexcept
    {
        if ((InAge >= Size) || Frames.empty())
        {
            return nullptr;
        }
        const std::size_t index{(Head + Frames.size() - 1U - InAge) % Frames.size()};
        return &Frames[index];
    }

    const Pose* PoseHistory::Latest() const noexcept
    {
        return AtAge(0U);
    }

    std::size_t PoseHistory::Capacity() const noexcept
    {
        return Frames.size();
    }

    void Inertialization::Initialize(std::size_t InJointCount)
    {
        TranslationOffset.assign(InJointCount, Vec3{});
        RotationOffset.assign(InJointCount, Quat{});
        TranslationVelocity.assign(InJointCount, Vec3{});
        AngularVelocity.assign(InJointCount, Vec3{});
        ElapsedSeconds = 0.0F;
        Active = false;
        Truncated = false;
    }

    void Inertialization::Reset() noexcept
    {
        std::fill(TranslationOffset.begin(), TranslationOffset.end(), Vec3{});
        std::fill(RotationOffset.begin(), RotationOffset.end(), Quat{});
        std::fill(TranslationVelocity.begin(), TranslationVelocity.end(), Vec3{});
        std::fill(AngularVelocity.begin(), AngularVelocity.end(), Vec3{});
        ElapsedSeconds = 0.0F;
        Active = false;
        Truncated = false;
    }

    void Inertialization::Begin(const Pose& InOldPose,
                                const Pose* InOldPrevious,
                                const Pose& InNewPose,
                                const Pose* InNewNext,
                                float InDeltaSeconds,
                                const InertializationConfig& InConfig) noexcept
    {
        if (!InOldPose.IsValid(InNewPose.Local.size()) || TranslationOffset.empty() ||
            (TranslationOffset.size() != InNewPose.Local.size()))
        {
            return;
        }

        const float delta{std::max(InDeltaSeconds, 1.0e-5F)};
        bool anyOffset{false};
        for (std::size_t index{0U}; index < InNewPose.Local.size(); ++index)
        {
            const Transform& oldTransform{InOldPose.Local[index]};
            const Transform& newTransform{InNewPose.Local[index]};

            TranslationOffset[index] = oldTransform.Translation - newTransform.Translation;
            RotationOffset[index] = Normalize(oldTransform.Rotation * Inverse(newTransform.Rotation));

            Vec3 oldLinear{};
            Vec3 newLinear{};
            if ((InOldPrevious != nullptr) && InOldPrevious->IsValid(InNewPose.Local.size()))
            {
                oldLinear = (oldTransform.Translation - InOldPrevious->Local[index].Translation) * (1.0F / delta);
            }
            if ((InNewNext != nullptr) && InNewNext->IsValid(InNewPose.Local.size()))
            {
                newLinear = (InNewNext->Local[index].Translation - newTransform.Translation) * (1.0F / delta);
            }
            TranslationVelocity[index] = InConfig.UseVelocity ? (oldLinear - newLinear) : Vec3{};

            Vec3 oldAngular{};
            Vec3 newAngular{};
            if ((InOldPrevious != nullptr) && InOldPrevious->IsValid(InNewPose.Local.size()))
            {
                const Quat deltaRotation{oldTransform.Rotation * Inverse(InOldPrevious->Local[index].Rotation)};
                oldAngular = AngularVelocityOf(deltaRotation, delta);
            }
            if ((InNewNext != nullptr) && InNewNext->IsValid(InNewPose.Local.size()))
            {
                const Quat deltaRotation{InNewNext->Local[index].Rotation * Inverse(newTransform.Rotation)};
                newAngular = AngularVelocityOf(deltaRotation, delta);
            }
            AngularVelocity[index] = InConfig.UseVelocity ? (oldAngular - newAngular) : Vec3{};

            anyOffset =
                anyOffset || !IsSmall(TranslationOffset[index]) || (RotationAngle(RotationOffset[index]) > 1.0e-4F);
        }

        ElapsedSeconds = 0.0F;
        Active = anyOffset;
        Truncated = false;
        (void)InConfig;
    }

    void Inertialization::SetBlend(const Pose& InSource, const Pose& InTarget, float InWeight) noexcept
    {
        const std::size_t jointCount{
            std::min({InSource.Local.size(), InTarget.Local.size(), TranslationOffset.size()})};
        Active = jointCount > 0U;
        if (!Active)
        {
            return;
        }
        const float sourceWeight{1.0F - Clamp(InWeight, 0.0F, 1.0F)};
        for (std::size_t index{0U}; index < jointCount; ++index)
        {
            TranslationOffset[index] =
                (InSource.Local[index].Translation - InTarget.Local[index].Translation) * sourceWeight;
            const Quat delta{Normalize(InSource.Local[index].Rotation * Inverse(InTarget.Local[index].Rotation))};
            RotationOffset[index] = Slerp(Quat{}, delta, sourceWeight);
            TranslationVelocity[index] = Vec3{};
            AngularVelocity[index] = Vec3{};
        }
        ElapsedSeconds = 0.0F;
    }

    void Inertialization::Apply(Pose& InOutPose) const noexcept
    {
        if (!Active || (TranslationOffset.size() != InOutPose.Local.size()))
        {
            return;
        }
        for (std::size_t index{0U}; index < InOutPose.Local.size(); ++index)
        {
            InOutPose.Local[index].Translation += TranslationOffset[index];
            InOutPose.Local[index].Rotation = Normalize(RotationOffset[index] * InOutPose.Local[index].Rotation);
        }
    }

    void Inertialization::Advance(float InDeltaSeconds, const InertializationConfig& InConfig) noexcept
    {
        if (!Active || !(InDeltaSeconds > 0.0F))
        {
            return;
        }

        if (InConfig.UseFixedDuration)
        {
            const float duration{std::max(InConfig.BlendDurationSeconds, 0.02F)};
            const float previous{ElapsedSeconds};
            ElapsedSeconds += InDeltaSeconds;
            const auto smooth = [](float InT) noexcept { return InT * InT * (3.0F - (2.0F * InT)); };
            const float oldFactor{1.0F - smooth(Clamp(previous / duration, 0.0F, 1.0F))};
            const float newFactor{1.0F - smooth(Clamp(ElapsedSeconds / duration, 0.0F, 1.0F))};
            const float scale{(oldFactor > 1.0e-6F) ? (newFactor / oldFactor) : 0.0F};
            for (std::size_t index{0U}; index < TranslationOffset.size(); ++index)
            {
                TranslationOffset[index] *= scale;
                RotationOffset[index] = Slerp(Quat{}, RotationOffset[index], scale);
                TranslationVelocity[index] = Vec3{};
                AngularVelocity[index] = Vec3{};
            }
            if ((ElapsedSeconds >= duration) || (newFactor <= 1.0e-6F))
            {
                Reset();
            }
            return;
        }

        const float halfLife{std::max(InConfig.HalfLifeSeconds, 1.0e-4F)};
        const float decay{std::exp2(-InDeltaSeconds / halfLife)};
        bool anyOffset{false};
        for (std::size_t index{0U}; index < TranslationOffset.size(); ++index)
        {
            TranslationOffset[index] += TranslationVelocity[index] * InDeltaSeconds;
            const float angularSpeed{Length(AngularVelocity[index])};
            if (angularSpeed > 1.0e-8F)
            {
                // AngularVelocity 是 rad/s，不是“每帧角度”。旧代码把 dt 直接当角度，
                // 零角速度也会绕 fallback 轴转 dt，导致偏移永不收敛（10 s 后仍有 12°）。
                RotationOffset[index] = Normalize(
                    FromAxisAngle(AngularVelocity[index] * (1.0F / angularSpeed), angularSpeed * InDeltaSeconds) *
                    RotationOffset[index]);
            }

            TranslationOffset[index] *= decay;
            RotationOffset[index] = Slerp(Quat{}, RotationOffset[index], decay);
            TranslationVelocity[index] *= decay;
            AngularVelocity[index] *= decay;

            anyOffset =
                anyOffset || !IsSmall(TranslationOffset[index]) || (RotationAngle(RotationOffset[index]) > 1.0e-4F);
        }

        ElapsedSeconds += InDeltaSeconds;
        // MaxDurationSeconds 只是诊断/调参参考，不能在这里硬 Reset。
        // 之前到 0.45 s 时残余权重仍有 ~18%，直接清零会把还看得见的偏移
        // 一帧内丢掉，表现为 0.3–0.5 m 的关节跳变。让指数衰减自然收敛，
        // 只有偏移真正可忽略时才结束。
        // 不要用固定时长硬 Reset：转身时残余旋转经过手臂杠杆可能仍有 0.2 m，
        // 在 0.48 s 一刀切会看到明显的手部跳变。让指数衰减自然收敛。
        if (!anyOffset)
        {
            Reset();
        }
    }

    bool Inertialization::IsActive() const noexcept
    {
        return Active;
    }

    float Inertialization::Elapsed() const noexcept
    {
        return ElapsedSeconds;
    }

    bool Inertialization::WasTruncated() const noexcept
    {
        return Truncated;
    }

    void Inertialization::ClearTruncated() noexcept
    {
        Truncated = false;
    }

    bool Inertialization::BuildCurrentPose(const Pose& InBasePose, Pose& OutPose) const noexcept
    {
        if (!Active || (TranslationOffset.size() != InBasePose.Local.size()))
        {
            return false;
        }
        OutPose = InBasePose;
        Apply(OutPose);
        return true;
    }

    void PoseHistory::WriteState(ByteWriter& InOutWriter) const
    {
        InOutWriter.U32(Size);
        InOutWriter.U32(static_cast<std::uint32_t>(Frames.size()));
        for (std::uint32_t age{0U}; age < Size; ++age)
        {
            const Pose* pose{AtAge(age)};
            InOutWriter.U32(static_cast<std::uint32_t>(pose->Local.size()));
            for (const Transform& transform : pose->Local)
            {
                InOutWriter.F32(transform.Translation.X);
                InOutWriter.F32(transform.Translation.Y);
                InOutWriter.F32(transform.Translation.Z);
                InOutWriter.F32(transform.Rotation.X);
                InOutWriter.F32(transform.Rotation.Y);
                InOutWriter.F32(transform.Rotation.Z);
                InOutWriter.F32(transform.Rotation.W);
                InOutWriter.F32(transform.Scale.X);
                InOutWriter.F32(transform.Scale.Y);
                InOutWriter.F32(transform.Scale.Z);
            }
        }
    }

    bool PoseHistory::ReadState(ByteReader& InOutReader, const Skeleton& InSkeleton)
    {
        std::uint32_t count{0U};
        std::uint32_t capacity{0U};
        if (!InOutReader.U32(count) || !InOutReader.U32(capacity) || (capacity != Frames.size()) || (count > capacity))
        {
            return false;
        }

        std::vector<Pose> poses(count);
        for (Pose& pose : poses)
        {
            std::uint32_t jointCount{0U};
            if (!InOutReader.U32(jointCount) || (jointCount != InSkeleton.Joints.size()))
            {
                return false;
            }
            pose.Local.resize(jointCount);
            for (Transform& transform : pose.Local)
            {
                if (!InOutReader.F32(transform.Translation.X) || !InOutReader.F32(transform.Translation.Y) ||
                    !InOutReader.F32(transform.Translation.Z) || !InOutReader.F32(transform.Rotation.X) ||
                    !InOutReader.F32(transform.Rotation.Y) || !InOutReader.F32(transform.Rotation.Z) ||
                    !InOutReader.F32(transform.Rotation.W) || !InOutReader.F32(transform.Scale.X) ||
                    !InOutReader.F32(transform.Scale.Y) || !InOutReader.F32(transform.Scale.Z))
                {
                    return false;
                }
            }
            pose.ComputeGlobals(InSkeleton);
        }

        Clear();
        for (std::uint32_t index{0U}; index < count; ++index)
        {
            Push(poses[count - 1U - index]);
        }
        return true;
    }

    void Inertialization::WriteState(ByteWriter& InOutWriter) const
    {
        InOutWriter.U32(static_cast<std::uint32_t>(TranslationOffset.size()));
        InOutWriter.Bool(Active);
        InOutWriter.Bool(Truncated);
        InOutWriter.F32(ElapsedSeconds);
        for (const Vec3& value : TranslationOffset)
        {
            InOutWriter.F32(value.X);
            InOutWriter.F32(value.Y);
            InOutWriter.F32(value.Z);
        }
        for (const Quat& value : RotationOffset)
        {
            InOutWriter.F32(value.X);
            InOutWriter.F32(value.Y);
            InOutWriter.F32(value.Z);
            InOutWriter.F32(value.W);
        }
        for (const Vec3& value : TranslationVelocity)
        {
            InOutWriter.F32(value.X);
            InOutWriter.F32(value.Y);
            InOutWriter.F32(value.Z);
        }
        for (const Vec3& value : AngularVelocity)
        {
            InOutWriter.F32(value.X);
            InOutWriter.F32(value.Y);
            InOutWriter.F32(value.Z);
        }
    }

    bool Inertialization::ReadState(ByteReader& InOutReader)
    {
        std::uint32_t jointCount{0U};
        bool active{false};
        bool truncated{false};
        float elapsed{0.0F};
        if (!InOutReader.U32(jointCount) || !InOutReader.Bool(active) || !InOutReader.Bool(truncated) ||
            !InOutReader.F32(elapsed) || (jointCount != TranslationOffset.size()))
        {
            return false;
        }
        for (Vec3& value : TranslationOffset)
        {
            if (!InOutReader.F32(value.X) || !InOutReader.F32(value.Y) || !InOutReader.F32(value.Z))
            {
                return false;
            }
        }
        for (Quat& value : RotationOffset)
        {
            if (!InOutReader.F32(value.X) || !InOutReader.F32(value.Y) || !InOutReader.F32(value.Z) ||
                !InOutReader.F32(value.W))
            {
                return false;
            }
        }
        for (Vec3& value : TranslationVelocity)
        {
            if (!InOutReader.F32(value.X) || !InOutReader.F32(value.Y) || !InOutReader.F32(value.Z))
            {
                return false;
            }
        }
        for (Vec3& value : AngularVelocity)
        {
            if (!InOutReader.F32(value.X) || !InOutReader.F32(value.Y) || !InOutReader.F32(value.Z))
            {
                return false;
            }
        }
        Active = active;
        Truncated = truncated;
        ElapsedSeconds = elapsed;
        return true;
    }
}  // namespace Cbl::Anim
