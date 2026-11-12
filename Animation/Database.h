// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Database.h
 * @brief 动画片段、Motion Matching 数据库、构建结果与 AABB 搜索索引。
 *
 * 数据库是只读的：构建完成后运行时不修改帧、特征与索引。每个 DB 帧保存一份局部姿态，
 * 搜索只读特征，姿态求值只读姿态；两者共享同一帧索引。
 */

#pragma once

#include <Animation/Math.h>
#include <Animation/Pose.h>
#include <Animation/Skeleton.h>
#include <Animation/Types.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace Cbl::Anim
{
    struct ClipFrame
    {
        std::vector<Transform> Local;
    };

    struct ClipData
    {
        std::string Name;
        float Duration{0.0F};
        float SampleRate{DefaultDatabaseFrameRate};
        bool Looping{false};
        std::uint32_t Tags{0U};
        RootMotionPolicy RootPolicy{RootMotionPolicy::Auto};
        float InPlaceSpeedMps{0.0F};
        Vec3 InPlaceDirection{0.0F, 0.0F, 1.0F};
        /** 侧移/后退时身体朝向；默认 +Z，可与位移方向不同。 */
        Vec3 InPlaceFacing{0.0F, 0.0F, 1.0F};
        std::vector<ClipFrame> Frames;
        /** 可选：每帧原始 root yaw；用于 RM Turn 在剥离 root yaw 后仍能重建 RootYawDelta。 */
        std::vector<float> AuthoredRootYaw{};
    };

    struct ClipInfo
    {
        std::string Name;
        float Duration{0.0F};
        float SampleRate{DefaultDatabaseFrameRate};
        bool Looping{false};
        std::uint32_t Tags{0U};
        RootMotionPolicy RootPolicy{RootMotionPolicy::Auto};
        float AuthoredSpeedMps{0.0F};
        /** 预处理：支撑脚在接触相的平均世界速度，供 Demo 直接读取。 */
        float ContactSpeedMps{0.0F};
        /** 预处理：一次支撑相的平均持续时间（秒）。 */
        float ContactSeconds{0.0F};
        /** 预处理：单位质量接触冲量（m/s），按 1×、μ=1 反推。 */
        float ContactImpulsePerKilogram{0.0F};
        std::uint32_t FirstFrame{0U};
        std::uint32_t FrameCount{0U};
    };

    struct FootSample
    {
        Vec3 PositionLocal{};
        Vec3 VelocityLocal{};
        FootPhase Phase{FootPhase::None};
    };

    /**
     * @brief 预处理的单次脚接触事件；Demo 直接消费，不在运行时反推。
     *
     * 一次接触 = 该脚连续处于 @c FootPhase::Support 的帧。事件平均存动画根速度；
     * 逐帧样本另存踝线速度与鞋底材料点速度，三者不是同一个量。
     */
    struct ContactEvent
    {
        std::uint32_t ClipIndex{0U};
        std::uint32_t Foot{0U};
        std::uint32_t FirstFrame{0U};
        std::uint32_t FrameCount{0U};
        /** 接触首帧的鞋底接触点（模型空间）。 */
        Vec3 AnchorLocal{};
        Vec3 ReleaseLocal{};
        /**
         * @brief 整段接触的动画根速度平均（模型空间，水平）。
         *
         * 身体推进读这个值。脚掌滚动时鞋底材料点速度可远高于根速度
         * （Jog 实测趾点约 6.9、踝约 3.5、根 2.81）；点速不能当身体速度。
         */
        Vec3 BodyVelocityLocal{};
        /** 接触相净前馈冲量（m/s per kg）；稳态循环接近 0。 */
        Vec3 ImpulsePerKilogramLocal{};
        float SpeedMps{0.0F};
        float DurationSeconds{0.0F};
        /** @c ImpulsePerKilogramLocal 的模长。 */
        float ImpulsePerKilogram{0.0F};
    };

    /** @brief 接触相逐帧预处理样本；Demo 按当前帧查表。 */
    struct ContactFrame
    {
        std::uint32_t ClipIndex{0U};
        std::uint32_t Foot{0U};
        /** clip 内帧号（相对 ClipInfo::FirstFrame）。 */
        std::uint32_t Frame{0U};
        /** 当前帧的鞋底接触点（模型空间）。 */
        Vec3 AnchorLocal{};
        /** 鞋底接触点的**材料点**速度（模型空间，水平，含踝线速度与脚转动）。 */
        Vec3 FootVelocityLocal{};
        /** 踝/腿根线速度（模型空间，水平）；身体平移基准，不是 -@c FootVelocityLocal。 */
        Vec3 BodyVelocityLocal{};
        /**
         * @brief 逐帧前馈冲量（m/s per kg）。
         *
         * 由“踝线速度 - 动画根速度”得到；它补腿根相对身体的平移差，不是总推进。
         */
        Vec3 ImpulsePerKilogramLocal{};
        /** 按实际接触时长归一化的发力前摇；首帧接近 0，末帧为 1。 */
        float WindupScale{1.0F};
        /** 该次接触的总时长（秒），逐帧重复以便 O(1) 查表。 */
        float ContactSeconds{0.0F};
    };

    struct MotionFrame
    {
        std::uint32_t ClipIndex{0U};
        std::uint32_t FrameIndex{0U};
        float Time{0.0F};
        std::vector<Transform> Local;
        std::array<float, MotionFeatureCount> Features{};
        std::array<FootSample, MaxFeet> Feet{};
        std::uint32_t FootCount{0U};
        Vec3 RootPosition{};
        Quat RootRotation{};
        Vec3 RootDelta{};
        float RootYawDelta{0.0F};
        float AuthoredSpeedMps{0.0F};
        float BodyHeight{1.8F};
        std::uint32_t Tags{0U};
    };

    struct FeatureBox
    {
        std::array<float, MotionFeatureCount> Min{};
        std::array<float, MotionFeatureCount> Max{};
        std::uint32_t FirstFrame{0U};
        std::uint32_t LastFrame{0U};
    };

    struct CoverageEntry
    {
        std::uint32_t ClipIndex{0U};
        std::uint32_t Tags{0U};
        float MinSpeedMps{0.0F};
        float MaxSpeedMps{0.0F};
        std::uint32_t SupportFrames{0U};
        std::uint32_t SwingFrames{0U};
    };

    struct DatabaseBuildResult
    {
        bool Success{false};
        std::string Error;
        std::vector<std::string> Warnings;
    };

    class MotionDatabase
    {
    public:
        Skeleton SkeletonData;
        std::vector<ClipInfo> Clips;
        /** 预处理接触事件；按 ClipIndex / FirstFrame 排序。 */
        std::vector<ContactEvent> Contacts;
        /** 预处理接触相逐帧样本；按 ClipIndex / Foot / Frame 排序。 */
        std::vector<ContactFrame> ContactFrames;
        std::vector<MotionFrame> Frames;
        std::vector<FeatureBox> Boxes16;
        std::vector<FeatureBox> Boxes64;
        /**
         * @brief 每片段 root 位移的前缀和，供长时程代价 O(1) 取窗口和。
         *
         * 布局：片段 c 的前缀占 [FirstFrame + c, FirstFrame + c + FrameCount]，即
         * 每个片段多留一格，片段之间不会互相覆盖。派生数据，不参与序列化，由
         * BuildSearchIndex() 重建。
         */
        std::vector<Vec3> RootDeltaPrefix;
        std::vector<CoverageEntry> Coverage;
        FeatureNormalization Normalization{};
        FeatureWeights Weights{MakeDefaultFeatureWeights()};
        float FrameRate{DefaultDatabaseFrameRate};
        /**
         * @brief 轨迹采样时刻（秒），由 DatabaseBuildOptions 写入并随 .cblmm 序列化。
         *
         * 查询侧必须填同一组 Time；搜索的长时程与方向项据此外推，不能各自硬编码 0.2 s。
         */
        std::array<float, TrajectorySampleCount> TrajectoryTimes{DefaultTrajectoryTimes};

        [[nodiscard]] bool IsValid() const noexcept;

        [[nodiscard]] std::uint32_t FrameCount() const noexcept;

        [[nodiscard]] const MotionFrame* GetFrame(std::uint32_t InFrame) const noexcept;

        [[nodiscard]] std::uint32_t FindClipFrame(std::uint32_t InClipIndex, float InTimeSeconds) const noexcept;

        /** @return 该片段/足/片段内帧的预处理接触样本；不是支撑帧时返回 nullptr。 */
        [[nodiscard]] const ContactFrame* FindContactFrame(std::uint32_t InClipIndex,
                                                           std::uint32_t InFoot,
                                                           std::uint32_t InLocalFrame) const noexcept;

        /** @return 包含该片段/足/片段内帧的接触事件；不是支撑帧时返回 nullptr。 */
        [[nodiscard]] const ContactEvent* FindContactEvent(std::uint32_t InClipIndex,
                                                           std::uint32_t InFoot,
                                                           std::uint32_t InLocalFrame) const noexcept;

        /** 用当前特征重建 16/64 帧 AABB 与 root 位移前缀和。 */
        void BuildSearchIndex();

        /** 用全部帧重算 Mean/StdDev。 */
        void ComputeNormalization();

        /** 重建 @ref RootDeltaPrefix；由 BuildSearchIndex() 调用。 */
        void BuildRootDeltaPrefix();

        [[nodiscard]] bool Save(const char* InPath) const noexcept;

        [[nodiscard]] bool Load(const char* InPath) noexcept;

        void Clear() noexcept;
    };

    class DatabaseBuilder
    {
    public:
        /**
         * @brief 从采样后的片段构建数据库。
         *
         * @param InSkeleton 骨架（必须已 BuildParentOrder）。
         * @param InClips 片段；每帧局部 TRS 与 Skeleton.Joints 对齐。
         * @param InOptions 构建参数。
         * @param OutDatabase 输出数据库；成功时覆盖。
         * @return 构建结果；失败时 OutDatabase 保持清空。
         */
        [[nodiscard]] static DatabaseBuildResult Build(const Skeleton& InSkeleton,
                                                       const std::vector<ClipData>& InClips,
                                                       const DatabaseBuildOptions& InOptions,
                                                       MotionDatabase& OutDatabase);
    };
}  // namespace Cbl::Anim
