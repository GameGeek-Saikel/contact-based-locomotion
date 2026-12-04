// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PcmfTests.cpp
 * @brief PCMF layer tests: field, pattern, phase, planner, contact solve, report, terrain.
 */

#include <Cbl/Animation/Pcmf/Binding.h>
#include <Cbl/Animation/Pcmf/Field.h>
#include <Cbl/Animation/Pcmf/Pattern.h>
#include <Cbl/Animation/Pcmf/Pcmf.h>
#include <Cbl/Animation/Pcmf/Phase.h>
#include <Cbl/Animation/Pcmf/Planner.h>
#include <Cbl/Animation/Pcmf/Skeleton.h>
#include <Cbl/Animation/Pcmf/Solve.h>
#include <Cbl/Coupling/MotionScheduler.h>
#include <Demo/Reference/Pcmf/PcmfReference.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <new>
#include <utility>

namespace
{
    using namespace Cbl::Kernel::Coupling;
    namespace Pcmf = Cbl::Pcmf;
    namespace PcmfReference = Cbl::PcmfReference;

    constexpr float Pi{3.14159265358979323846F};

    /**
     * @brief Rounds to the nearest integer, halfway cases away from zero.
     *
     * `std::lround` is not `constexpr` in the C++ standard; MSVC rejects it in a constant expression while
     * libstdc++ accepts its builtin form. This helper keeps the test helpers usable in constant expressions on
     * every toolchain.
     */
    [[nodiscard]] constexpr long long RoundToNearest(float InValue)
    {
        return static_cast<long long>((InValue < 0.0F) ? (InValue - 0.5F) : (InValue + 0.5F));
    }

    /**
     * @brief Reports the first padding byte that default-initialisation leaves at its background value.
     *
     * Default-initialisation (no braces) keeps the padding bytes from the surrounding storage; value
     * initialisation can zero them and hide the hole. The observability block is compared byte for byte
     * by the PCML determinism test, so it must have no implicit padding.
     */
    template<class T> [[nodiscard]] std::size_t FirstImplicitPaddingByte() noexcept
    {
        alignas(T) unsigned char left[sizeof(T)];
        alignas(T) unsigned char right[sizeof(T)];
        std::memset(left, 0xCD, sizeof(T));
        std::memset(right, 0xAB, sizeof(T));
        ::new (static_cast<void*>(left)) T;
        ::new (static_cast<void*>(right)) T;
        for (std::size_t index{0U}; index < sizeof(T); ++index)
        {
            if (left[index] != right[index])
            {
                return index;
            }
        }
        return sizeof(T);
    }

    constexpr MotionPosition Meter(float InMeters)
    {
        return static_cast<MotionPosition>(RoundToNearest(InMeters * 4096.0F));
    }

    constexpr MotionSpeed Speed(float InMetersPerSecond)
    {
        return static_cast<MotionSpeed>(RoundToNearest(InMetersPerSecond * 65536.0F));
    }

    constexpr MotionAngle Angle(float InRadians)
    {
        return static_cast<MotionAngle>(RoundToNearest(InRadians * 65536.0F));
    }

    constexpr MotionFraction Fraction(float InValue)
    {
        return static_cast<MotionFraction>(RoundToNearest(std::clamp(InValue, 0.0F, 1.0F) * 32767.0F));
    }

    [[nodiscard]] float ToMeters(MotionPosition InRaw)
    {
        return static_cast<float>(InRaw) / 4096.0F;
    }

    [[nodiscard]] float Frac(float InValue) noexcept
    {
        return InValue - std::floor(InValue);
    }

    [[nodiscard]] float LengthOf(const Pcmf::Quaternion& InValue)
    {
        return std::sqrt((InValue.X * InValue.X) + (InValue.Y * InValue.Y) + (InValue.Z * InValue.Z) +
                         (InValue.W * InValue.W));
    }

    /** Committed plan valid at \p InFrom with a both-limbs stance schedule. */
    [[nodiscard]] ContactPlan MakeCommittedPlan(std::uint32_t InPlanId,
                                                std::uint32_t InFrom,
                                                std::uint32_t InHorizon,
                                                std::uint32_t InPatternId,
                                                float InLeftFootX,
                                                float InRightFootX,
                                                float InFootY,
                                                float InSupportHeight)
    {
        ContactPlan plan{};
        plan.PlanId = InPlanId;
        plan.TickKind = PlanTickKind::Replan;
        plan.State = PlanState::Committed;
        plan.PlanValidFrom = InFrom;
        plan.PlanValidTo = InFrom + InHorizon;
        plan.PlanLeaseTicks = InHorizon;
        plan.LeaseRemaining = InHorizon;
        plan.MaxLeaseTicks = MaxPlanHorizon;
        plan.PatternId = InPatternId;
        plan.PhaseEpoch = 1U;
        plan.SupportScheduleCount = InHorizon;
        plan.CandidateCount = 2U;
        plan.Flags = static_cast<std::uint32_t>(PlanFlag::ExpectedLoadValid);
        for (std::uint32_t tick{0U}; tick < InHorizon; ++tick)
        {
            plan.SupportSchedule[tick] = 0x3U;
            plan.ExpectedNormalImpulse[0][tick] = 1000;
            plan.ExpectedNormalImpulse[1][tick] = 1000;
            plan.ExpectedLoadShare[0][tick] = 16383U;
            plan.ExpectedLoadShare[1][tick] = 16384U;
        }
        // L 帧：X 前、Y 右。InFootY 是世界前向偏移，InLeft/RightFootX 是侧向偏移。
        plan.Limbs[0].Foothold = MotionVector{Meter(InFootY), Meter(InLeftFootX), Meter(InSupportHeight)};
        plan.Limbs[1].Foothold = MotionVector{Meter(InFootY), Meter(InRightFootX), Meter(InSupportHeight)};
        plan.Limbs[0].SupportPlaneId = 0U;
        plan.Limbs[1].SupportPlaneId = 1U;
        plan.Limbs[0].PlantTick = InFrom;
        plan.Limbs[1].PlantTick = InFrom;
        plan.Limbs[0].ReleaseTick = InFrom + InHorizon;
        plan.Limbs[1].ReleaseTick = InFrom + InHorizon;
        plan.Limbs[0].Confidence = 30000U;
        plan.Limbs[1].Confidence = 30000U;
        plan.Limbs[0].Flags = 1U;
        plan.Limbs[1].Flags = 1U;
        return plan;
    }

    /** Synthetic-query knobs. All fields are contract-fixed-point on the way out. */
    struct QueryOptions
    {
        std::uint64_t Tick{0U};

        PlanTickKind Kind{PlanTickKind::Replan};

        bool WithPlan{true};

        std::uint32_t PlanId{7U};

        std::uint32_t PlanPatternId{1U};

        std::uint32_t FieldEpoch{1U};

        bool Teleport{false};

        float Speed{1.2F};

        float YawRate{0.0F};

        float Aim{0.0F};

        bool ConfirmLeft{true};

        bool ConfirmRight{true};

        bool HasSupport{true};

        bool HasContactPoints{true};

        float SupportHeight{0.0F};

        float NormalX{0.0F};

        float NormalZ{1.0F};

        float SlipLeft{0.0F};

        float FootLeftX{-0.12F};

        float FootRightX{0.12F};

        float FootY{0.10F};

        std::uint32_t LimbCount{2U};

        std::uint32_t DeltaMicroseconds{16667U};

        std::uint32_t LadderStateId{0U};

        /** Base per-limb plant id; zero models a kernel without a plant record. */
        std::uint32_t PlantIdBase{100U};

        /** Per-limb limb clock; derived from the tick when zero. */
        std::uint32_t LimbClock{0U};

        float NormalLoadLeft{686.0F};

        float NormalLoadRight{686.0F};

        /** Delivered drive impulse this tick, N s, split over the limb's channels. */
        float DeliveredImpulseLeft{0.0F};

        float DeliveredImpulseRight{0.0F};

        float RemainingLeft{0.0F};

        float RemainingRight{0.0F};

        /** Absolute plant slip, metres. */
        float SlipMetersLeft{0.0F};

        float SlipMetersRight{0.0F};

        std::uint16_t LimbFlags{static_cast<std::uint16_t>(MotionLimbFlag::Valid) |
                                static_cast<std::uint16_t>(MotionLimbFlag::Enabled)};

        std::uint16_t Transmission{30000U};
    };

    [[nodiscard]] MotionQuery MakeQuery(const QueryOptions& InOptions)
    {
        MotionQuery query{};
        query.Tick = InOptions.Tick;
        query.TickKind = InOptions.Kind;
        query.DeltaMicroseconds = InOptions.DeltaMicroseconds;
        query.IntentDirection = MotionDirection{static_cast<std::int16_t>(MotionFractionOne), 0, 0};
        query.IntentMagnitude = Fraction(std::min(InOptions.Speed / 4.4F, 1.0F));
        query.DriveEnable = 1U;
        query.StateEpoch = static_cast<std::uint32_t>(InOptions.Tick);
        query.FieldEpoch = InOptions.FieldEpoch;
        query.SkeletonId = 1U;
        query.LimbCount = 2U;
        query.MassGrams = 70000U;
        query.BodyPosition = MotionVector{0, 0, Meter(0.90F)};
        query.BodyVelocity = MotionVector{Speed(InOptions.Speed), 0, 0};
        query.BodyFacing = MotionDirection{static_cast<std::int16_t>(MotionFractionOne), 0, 0};
        query.LadderStateId = InOptions.LadderStateId;
        query.BodyYawRate = Angle(InOptions.YawRate);
        query.BodyHeight = Meter(0.90F);
        query.AimYaw = Angle(InOptions.Aim);
        query.PatternId = 1U;
        query.PhaseEpoch = 1U;
        query.BodyPhase = 0U;
        query.LimbPhase[0] = 0U;
        query.LimbPhase[1] = 16384U;
        query.PhaseRate = 500U;
        query.MotionFlags = 1U;
        query.Flags = static_cast<std::uint32_t>(QueryFlag::Grounded);
        if (InOptions.Teleport)
        {
            query.Flags |= static_cast<std::uint32_t>(QueryFlag::Teleport);
        }

        const float normalLength{
            std::sqrt((InOptions.NormalX * InOptions.NormalX) + (InOptions.NormalZ * InOptions.NormalZ))};
        const float normalScale{(normalLength > 1.0e-4F) ? (1.0F / normalLength) : 1.0F};
        const MotionDirection normal{
            static_cast<std::int16_t>(std::lround(InOptions.NormalX * normalScale * 32767.0F)),
            0,
            static_cast<std::int16_t>(std::lround(InOptions.NormalZ * normalScale * 32767.0F))};
        const MotionVector leftPoint{
            Meter(InOptions.FootY), Meter(InOptions.FootLeftX), Meter(InOptions.SupportHeight)};
        const MotionVector rightPoint{
            Meter(InOptions.FootY), Meter(InOptions.FootRightX), Meter(InOptions.SupportHeight)};

        if (InOptions.WithPlan)
        {
            query.AppliedPlan =
                MakeCommittedPlan(InOptions.PlanId,
                                  (InOptions.Tick > 0U) ? static_cast<std::uint32_t>(InOptions.Tick - 1U) : 0U,
                                  30U,
                                  InOptions.PlanPatternId,
                                  InOptions.FootLeftX,
                                  InOptions.FootRightX,
                                  InOptions.FootY,
                                  InOptions.SupportHeight);
            query.AppliedPlanId = InOptions.PlanId;
        }

        if (InOptions.HasSupport)
        {
            query.MotionSupportCount = 2U;
            query.SupportCount = 2U;
            query.MotionSupports[0].Point = leftPoint;
            query.MotionSupports[1].Point = rightPoint;
            query.MotionSupports[0].Normal = normal;
            query.MotionSupports[1].Normal = normal;
            query.MotionSupports[0].Channel = 0U;
            query.MotionSupports[1].Channel = 1U;
            query.MotionSupports[0].LoadShare = 16383U;
            query.MotionSupports[1].LoadShare = 16384U;
            query.MotionSupports[0].NormalForce =
                static_cast<MotionForce>(std::lround(InOptions.NormalLoadLeft * 1024.0F));
            query.MotionSupports[1].NormalForce =
                static_cast<MotionForce>(std::lround(InOptions.NormalLoadRight * 1024.0F));
            query.MotionSupports[0].Traction = 30000U;
            query.MotionSupports[1].Traction = 30000U;
            query.MotionSupports[0].ContactFrameBase = 0U;
            query.MotionSupports[1].ContactFrameBase = 1U;
            query.MotionSupports[0].ContactFrameCount = 1U;
            query.MotionSupports[1].ContactFrameCount = 1U;
            query.MotionSupports[0].Flags = 1U;
            query.MotionSupports[1].Flags = 1U;
        }
        if (InOptions.HasSupport && InOptions.HasContactPoints)
        {
            query.ContactPointCount = 2U;
            query.ContactFrameCount = 2U;
            for (std::uint32_t limb{0U}; limb < 2U; ++limb)
            {
                const bool confirmed{(limb == 0U) ? InOptions.ConfirmLeft : InOptions.ConfirmRight};
                const MotionVector& point{(limb == 0U) ? leftPoint : rightPoint};
                query.ContactPoints[limb].LimbId = static_cast<std::uint8_t>(limb);
                query.ContactPoints[limb].SolePointIndex = 2U;
                query.ContactPoints[limb].Loaded = confirmed ? 1U : 0U;
                query.ContactPoints[limb].FrameId = static_cast<std::uint16_t>(100U + limb);
                query.ContactPoints[limb].PlaneId = static_cast<std::uint16_t>(limb);
                query.ContactPoints[limb].Point = point;
                query.ContactPoints[limb].Normal = normal;
                query.ContactFrames[limb].ContactPointId = static_cast<std::uint8_t>(limb);
                query.ContactFrames[limb].LimbId = static_cast<std::uint8_t>(limb);
                query.ContactFrames[limb].SolePointIndex = 2U;
                query.ContactFrames[limb].FrameId = static_cast<std::uint16_t>(100U + limb);
                query.ContactFrames[limb].PlaneId = static_cast<std::uint16_t>(limb);
                query.ContactFrames[limb].Point = point;
                query.ContactFrames[limb].Normal = normal;
            }
        }

        const std::uint32_t limbClock{(InOptions.LimbClock != 0U) ? InOptions.LimbClock
                                                                  : static_cast<std::uint32_t>(InOptions.Tick)};
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            const bool confirmed{(limb == 0U) ? InOptions.ConfirmLeft : InOptions.ConfirmRight};
            MotionLimb& data{query.Limbs[limb]};
            data.Contact = confirmed ? ContactState::Confirmed : ContactState::Swing;
            data.Flags = InOptions.LimbFlags;
            data.PlantId = (InOptions.PlantIdBase != 0U) ? (InOptions.PlantIdBase + limb) : 0U;
            data.LimbClock = limbClock;
            data.NormalLoad = static_cast<MotionForce>(
                std::lround((limb == 0U ? InOptions.NormalLoadLeft : InOptions.NormalLoadRight) * 1024.0F));
            data.DeliveredImpulse = static_cast<MotionImpulse>(std::lround(
                (limb == 0U ? InOptions.DeliveredImpulseLeft : InOptions.DeliveredImpulseRight) * 65536.0F));
            data.RemainingImpulse = static_cast<MotionImpulse>(
                std::lround((limb == 0U ? InOptions.RemainingLeft : InOptions.RemainingRight) * 65536.0F));
            data.Traction = 30000;
            data.Slip = Meter(limb == 0U ? InOptions.SlipMetersLeft : InOptions.SlipMetersRight);
            data.Transmission = InOptions.Transmission;
        }
        return query;
    }

    /** @return Field settings derived from the backend configuration. */
    [[nodiscard]] Pcmf::FieldSettings FieldSettingsFor(const Pcmf::PcmfConfig& InConfig) noexcept
    {
        Pcmf::FieldSettings settings{};
        settings.TopK = InConfig.TopK;
        settings.Temperature = InConfig.Temperature;
        settings.PhaseKeys = InConfig.PhaseKeys;
        return settings;
    }

    /**
     * @brief Drive-model reference binding: one rest state plus the three gaits.
     *
     * Idle carries no drive slot. Walk, jog, and run each drive two limb slots, left channel 0
     * and right channel 1, and carry the stride, cadence, and stance window a real binding
     * supplies. The regimes are distinct, so the shared-regime rule is satisfied.
     */
    [[nodiscard]] Pcmf::BindingView MakeReferenceBinding()
    {
        Pcmf::BindingView binding{};
        binding.StateCount = 4U;
        binding.SiteCount = 6U;
        binding.States[0] =
            Pcmf::BindingState{0U, static_cast<std::uint32_t>(ContactRegime::Stop), 0U, 0U, 1.0F, 2.0F, 0.60F, 4U, 0U};
        binding.States[1] =
            Pcmf::BindingState{1U, static_cast<std::uint32_t>(ContactRegime::Walk), 0U, 2U, 1.4F, 2.6F, 0.50F, 4U, 0U};
        binding.States[2] =
            Pcmf::BindingState{2U, static_cast<std::uint32_t>(ContactRegime::Jog), 2U, 2U, 2.2F, 2.8F, 0.35F, 4U, 0U};
        binding.States[3] =
            Pcmf::BindingState{3U, static_cast<std::uint32_t>(ContactRegime::Run), 4U, 2U, 2.8F, 3.0F, 0.28F, 4U, 0U};
        const std::uint16_t channels[2]{0U, 1U};
        const std::uint16_t bones[2]{3U, 7U};
        for (std::uint32_t state{1U}; state < 4U; ++state)
        {
            for (std::uint16_t slot{0U}; slot < 2U; ++slot)
            {
                Pcmf::BindingSite& site{binding.Sites[binding.States[state].FirstSite + slot]};
                site.State = static_cast<std::uint16_t>(state);
                site.Slot = slot;
                site.LimbChannel = channels[slot];
                site.BoneJoint = bones[slot];
            }
        }
        return binding;
    }

    /** Backend plus caller-owned pose/report buffers. */
    struct Harness
    {
        Pcmf::Skeleton SkeletonData{};

        Pcmf::PcmfBackend Backend{};

        Pcmf::PcmfConfig Config{};

        Pcmf::BindingView BindingData{};

        MotionPoseBuffer Pose{};

        MotionReport Report{};

        [[nodiscard]] bool Initialize(const Pcmf::PcmfConfig& InConfig = Pcmf::PcmfConfig{}, bool InWithBinding = false)
        {
            SkeletonData = PcmfReference::MakeReferenceSkeleton();
            Config = InConfig;
            BindingData = InWithBinding ? MakeReferenceBinding() : Pcmf::BindingView{};
            // Keep the ~0.6 MB field off the stack: the builder below also has a ~0.6 MB frame.
            auto field{std::make_unique<Pcmf::Field>()};
            if (!PcmfReference::BuildReferenceField(SkeletonData, FieldSettingsFor(Config), *field))
            {
                return false;
            }
            const bool initialized{Backend.Initialize(SkeletonData, std::move(*field), BindingData, Config)};
            Pose = MotionPoseBuffer{};
            Pose.Capacity = MaxPoseJoints;
            return initialized;
        }

        [[nodiscard]] bool Tick(const MotionQuery& InQuery) { return Backend.Evaluate(InQuery, Pose, Report); }

        [[nodiscard]] const Pcmf::PcmfObservability& Observation() const { return Backend.GetObservability(); }
    };

    /** @return The decoded local pose from a contract buffer. */
    [[nodiscard]] Pcmf::Pose DecodedPose(const MotionPoseBuffer& InPose)
    {
        Pcmf::Pose pose{};
        Pcmf::DecodePose(InPose, pose);
        return pose;
    }

    void ExpectPoseFinite(const Pcmf::Pose& InPose)
    {
        ASSERT_EQ(InPose.JointCount, 18U);
        for (std::uint32_t joint{0U}; joint < InPose.JointCount; ++joint)
        {
            EXPECT_TRUE(std::isfinite(InPose.Joints[joint].Translation.X));
            EXPECT_TRUE(std::isfinite(InPose.Joints[joint].Translation.Y));
            EXPECT_TRUE(std::isfinite(InPose.Joints[joint].Translation.Z));
            EXPECT_NEAR(LengthOf(InPose.Joints[joint].Rotation), 1.0F, 2.0e-3F);
        }
    }
}  // namespace

TEST(PcmfContract, ObservabilityHasNoImplicitPadding)
{
    EXPECT_EQ(FirstImplicitPaddingByte<Pcmf::PcmfObservability>(), sizeof(Pcmf::PcmfObservability))
        << "隐式填充会让 PCML 的逐位确定性比较在无意间读到栈上垃圾";
}

TEST(PcmfSkeleton, ReferenceCountsBindPoseAndRoundTrip)
{
    const Pcmf::Skeleton skeleton{PcmfReference::MakeReferenceSkeleton()};
    EXPECT_EQ(skeleton.JointCount, 18U);
    EXPECT_EQ(skeleton.LimbCount, 2U);
    EXPECT_EQ(skeleton.RootJoint, 0U);

    const Pcmf::Pose bind{Pcmf::MakeBindPose(skeleton)};
    Pcmf::WorldPose world{};
    Pcmf::EvaluateFk(skeleton, bind, Pcmf::Vector3{0.0F, 0.0F, 0.95F}, 0.0F, world);
    ASSERT_EQ(world.JointCount, 18U);
    for (std::uint32_t joint{0U}; joint < world.JointCount; ++joint)
    {
        EXPECT_TRUE(std::isfinite(world.Joints[joint].Translation.X));
        EXPECT_TRUE(std::isfinite(world.Joints[joint].Translation.Y));
        EXPECT_TRUE(std::isfinite(world.Joints[joint].Translation.Z));
        EXPECT_NEAR(LengthOf(world.Joints[joint].Rotation), 1.0F, 2.0e-3F);
    }
    EXPECT_NEAR(world.Joints[0].Translation.Z, 0.95F, 1.0e-4F);

    Pcmf::Pose authored{bind};
    for (std::uint32_t joint{0U}; joint < authored.JointCount; ++joint)
    {
        authored.Joints[joint].Rotation =
            Pcmf::FromAxisAngle(Pcmf::Vector3{0.3F, 1.0F, -0.2F}, 0.02F * static_cast<float>(joint + 1U));
        authored.Joints[joint].Translation =
            Pcmf::Add(bind.Joints[joint].Translation, Pcmf::Vector3{0.001F * static_cast<float>(joint), 0.0F, 0.0F});
    }
    MotionPoseBuffer buffer{};
    buffer.Capacity = MaxPoseJoints;
    Pcmf::EncodePose(authored, buffer);
    EXPECT_EQ(buffer.JointCount, 18U);
    Pcmf::Pose decoded{};
    Pcmf::DecodePose(buffer, decoded);
    ASSERT_EQ(decoded.JointCount, 18U);
    for (std::uint32_t joint{0U}; joint < decoded.JointCount; ++joint)
    {
        EXPECT_NEAR(decoded.Joints[joint].Translation.X, authored.Joints[joint].Translation.X, 2.5e-4F);
        EXPECT_NEAR(decoded.Joints[joint].Translation.Y, authored.Joints[joint].Translation.Y, 2.5e-4F);
        EXPECT_NEAR(decoded.Joints[joint].Translation.Z, authored.Joints[joint].Translation.Z, 2.5e-4F);
        EXPECT_NEAR(decoded.Joints[joint].Rotation.X, authored.Joints[joint].Rotation.X, 1.0e-3F);
        EXPECT_NEAR(decoded.Joints[joint].Rotation.Y, authored.Joints[joint].Rotation.Y, 1.0e-3F);
        EXPECT_NEAR(decoded.Joints[joint].Rotation.Z, authored.Joints[joint].Rotation.Z, 1.0e-3F);
        EXPECT_NEAR(decoded.Joints[joint].Rotation.W, authored.Joints[joint].Rotation.W, 1.0e-3F);
    }
}

TEST(PcmfField, WeightsPartitionTopKAndDeterminism)
{
    const Pcmf::Skeleton skeleton{PcmfReference::MakeReferenceSkeleton()};
    auto fieldStorage{std::make_unique<Pcmf::Field>()};
    Pcmf::Field& field{*fieldStorage};
    Pcmf::FieldSettings settings{};
    settings.TopK = 4U;
    ASSERT_TRUE(PcmfReference::BuildReferenceField(skeleton, settings, field));
    EXPECT_LE(field.GetPrimitiveCount(), Pcmf::MaxFieldPrimitives);
    EXPECT_EQ(field.GetTopK(), 4U);
    for (std::uint32_t primitive{0U}; primitive < field.GetPrimitiveCount(); ++primitive)
    {
        EXPECT_EQ(field.GetPhaseKeyCount(primitive), 8U);
    }

    Pcmf::ControlPoint control{};
    control.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::Speed)] = 0.30F;
    control.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::PhaseRate)] = 0.30F;
    Pcmf::FieldWeights first{};
    Pcmf::FieldWeights second{};
    field.EvaluateWeights(control, static_cast<std::uint32_t>(ContactRegime::Walk), first);
    field.EvaluateWeights(control, static_cast<std::uint32_t>(ContactRegime::Walk), second);
    EXPECT_GT(first.Count, 0U);
    EXPECT_LE(first.Count, 4U);
    ASSERT_EQ(first.Count, second.Count);
    std::uint32_t sum{0U};
    for (std::uint32_t index{0U}; index < first.Count; ++index)
    {
        sum += first.Entries[index].Weight;
        EXPECT_EQ(first.Entries[index].PrimitiveId, second.Entries[index].PrimitiveId);
        EXPECT_EQ(first.Entries[index].Weight, second.Entries[index].Weight);
        if (index > 0U)
        {
            EXPECT_LE(first.Entries[index - 1U].Distance, first.Entries[index].Distance);
            if (first.Entries[index - 1U].Distance == first.Entries[index].Distance)
            {
                EXPECT_LT(first.Entries[index - 1U].PrimitiveId, first.Entries[index].PrimitiveId);
            }
        }
    }
    EXPECT_EQ(sum, static_cast<std::uint32_t>(MotionFractionOne));

    // Phase interpolation is continuous across a key boundary.
    Pcmf::Pose before{};
    Pcmf::Pose atKey{};
    Pcmf::Pose after{};
    field.EvaluatePrimitivePose(0U, 0.25F - 1.0e-4F, before);
    field.EvaluatePrimitivePose(0U, 0.25F, atKey);
    field.EvaluatePrimitivePose(0U, 0.25F + 1.0e-4F, after);
    for (std::uint32_t joint{0U}; joint < atKey.JointCount; ++joint)
    {
        EXPECT_NEAR(before.Joints[joint].Translation.X, atKey.Joints[joint].Translation.X, 2.0e-2F);
        EXPECT_NEAR(after.Joints[joint].Translation.Y, atKey.Joints[joint].Translation.Y, 2.0e-2F);
        EXPECT_NEAR(before.Joints[joint].Rotation.W, atKey.Joints[joint].Rotation.W, 2.0e-2F);
        EXPECT_NEAR(after.Joints[joint].Rotation.Z, atKey.Joints[joint].Rotation.Z, 2.0e-2F);
    }
    Pcmf::Pose wrapBefore{};
    Pcmf::Pose wrapAfter{};
    field.EvaluatePrimitivePose(0U, 1.0F - 1.0e-4F, wrapBefore);
    field.EvaluatePrimitivePose(0U, 0.0F, wrapAfter);
    EXPECT_NEAR(wrapBefore.Joints[0].Rotation.W, wrapAfter.Joints[0].Rotation.W, 2.0e-2F);
}

TEST(PcmfPattern, DiscreteSupportHysteresisAndFallbackOrder)
{
    Pcmf::PatternSelection walk{};
    Pcmf::PatternSelector::BuildWindows(ContactRegime::Walk, GaitDirection::Forward, TerrainClass::Flat, 2U, walk);
    EXPECT_EQ(walk.PatternId, 0U);
    for (std::uint32_t step{0U}; step < 100U; ++step)
    {
        const float phase{static_cast<float>(step) / 100.0F};
        const std::uint32_t mask{walk.SupportMask(phase)};
        std::uint32_t expected{0U};
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            const bool support{walk.IsSupport(limb, phase)};
            if (support)
            {
                expected |= (1U << limb);
            }
        }
        EXPECT_EQ(mask, expected);
        EXPECT_LE(mask, 0x3U);  // exactly two channels, each 0/1
        EXPECT_FALSE(walk.IsSupport(2U, phase));
    }

    // Hysteresis holds through a boundary alternation.
    Pcmf::PatternSelector selector{};
    const Pcmf::PatternSettings settings{};
    QueryOptions options{};
    options.WithPlan = false;
    options.Speed = 0.98F;
    const Pcmf::PatternSelection& initial{selector.Update(MakeQuery(options), settings)};
    const ContactRegime held{initial.Regime};
    for (std::uint32_t tick{0U}; tick < 12U; ++tick)
    {
        options.Tick = tick;
        options.Speed = ((tick % 2U) == 0U) ? 0.98F : 1.02F;
        const Pcmf::PatternSelection& selection{selector.Update(MakeQuery(options), settings)};
        EXPECT_EQ(selection.Regime, held);
    }
    // A stable candidate beyond the counter threshold switches.
    options.Speed = 1.5F;
    ContactRegime selected{held};
    for (std::uint32_t tick{0U}; tick < 8U; ++tick)
    {
        options.Tick = 20U + tick;
        selected = selector.Update(MakeQuery(options), settings).Regime;
    }
    EXPECT_EQ(selected, ContactRegime::Jog);

    // Compatibility fallback order: terrain, then direction, then regime.
    Pcmf::PatternSelection resolved{};
    Pcmf::PatternSelector::Resolve(ContactRegime::Turn, GaitDirection::Forward, TerrainClass::Stair, resolved);
    EXPECT_EQ(resolved.Regime, ContactRegime::Turn);
    EXPECT_EQ(resolved.Direction, GaitDirection::Forward);
    EXPECT_EQ(resolved.Terrain, TerrainClass::Flat);
    EXPECT_TRUE(Pcmf::HasPatternFlag(resolved.Flags, Pcmf::PatternFlag::FallbackTerrain));
    EXPECT_FALSE(Pcmf::HasPatternFlag(resolved.Flags, Pcmf::PatternFlag::FallbackDirection));
    EXPECT_EQ(resolved.PatternId,
              Pcmf::PatternSelector::MakePatternId(ContactRegime::Turn, GaitDirection::Forward, TerrainClass::Flat));

    Pcmf::PatternSelector::Resolve(ContactRegime::Turn, GaitDirection::StrafeLeft, TerrainClass::Flat, resolved);
    EXPECT_EQ(resolved.Direction, GaitDirection::Forward);
    EXPECT_EQ(resolved.Terrain, TerrainClass::Flat);
    EXPECT_TRUE(Pcmf::HasPatternFlag(resolved.Flags, Pcmf::PatternFlag::FallbackDirection));

    Pcmf::PatternSelector::Resolve(ContactRegime::Flight, GaitDirection::Back, TerrainClass::Stair, resolved);
    EXPECT_EQ(resolved.Regime, ContactRegime::Flight);
    EXPECT_EQ(resolved.Direction, GaitDirection::Forward);
    EXPECT_EQ(resolved.Terrain, TerrainClass::Flat);
    EXPECT_TRUE(Pcmf::HasPatternFlag(resolved.Flags, Pcmf::PatternFlag::FallbackDirection));
    EXPECT_TRUE(Pcmf::HasPatternFlag(resolved.Flags, Pcmf::PatternFlag::FallbackTerrain));

    // Pose weights never multiply support into fractional contact: the same phase has
    // the same discrete support for different pose weights.
    Harness slow{};
    ASSERT_TRUE(slow.Initialize());
    Harness fast{};
    ASSERT_TRUE(fast.Initialize());
    QueryOptions slowOptions{};
    slowOptions.Speed = 0.7F;
    QueryOptions fastOptions{};
    fastOptions.Speed = 2.2F;
    ASSERT_TRUE(slow.Tick(MakeQuery(slowOptions)));
    ASSERT_TRUE(fast.Tick(MakeQuery(fastOptions)));
    // The support mask is produced by the discrete pattern, not by the continuous
    // pose field. Rebuild the observed pattern's windows at the same phase and compare.
    Pcmf::PatternSelection expectedPattern{};
    Pcmf::PatternSelector::BuildWindows(static_cast<ContactRegime>(slow.Observation().ContactRegimeId),
                                        static_cast<GaitDirection>(slow.Observation().DirectionId),
                                        static_cast<TerrainClass>(slow.Observation().TerrainId),
                                        2U,
                                        expectedPattern);
    const float phase{static_cast<float>(slow.Observation().BodyPhase) / 32767.0F};
    EXPECT_EQ(slow.Observation().SupportMask & 0x3U, expectedPattern.SupportMask(phase) & 0x3U);
    EXPECT_LE(slow.Observation().SupportMask, 0x3U);
    EXPECT_LE(fast.Observation().SupportMask, 0x3U);
}

TEST(PcmfPhase, RangeMonotonicWarpAndEpochs)
{
    Harness harness{};
    ASSERT_TRUE(harness.Initialize());
    QueryOptions options{};
    options.WithPlan = false;
    options.ConfirmLeft = false;
    options.ConfirmRight = false;

    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    EXPECT_EQ(harness.Report.PhaseConfidence[0], 0U);
    EXPECT_EQ(harness.Report.PhaseConfidence[1], 0U);
    EXPECT_TRUE(HasPhaseFlag(harness.Report.PhaseFlags, PhaseFlag::Bootstrap));
    EXPECT_LT(harness.Report.BodyPhase, static_cast<MotionFraction>(MotionFractionOne));
    EXPECT_LT(harness.Report.LimbPhase[0], static_cast<MotionFraction>(MotionFractionOne));
    EXPECT_LT(harness.Report.LimbPhase[1], static_cast<MotionFraction>(MotionFractionOne));

    MotionFraction previous{harness.Report.BodyPhase};
    for (std::uint32_t tick{1U}; tick < 6U; ++tick)
    {
        options.Tick = tick;
        ASSERT_TRUE(harness.Tick(MakeQuery(options)));
        const MotionFraction current{harness.Report.BodyPhase};
        const std::uint32_t delta{
            (static_cast<std::uint32_t>(current) + 32767U - static_cast<std::uint32_t>(previous)) % 32767U};
        EXPECT_NEAR(static_cast<float>(delta), static_cast<float>(harness.Report.PhaseRate), 4.0F);
        previous = current;
    }

    // Bounded phase warp toward a confirmed window: set a phase that is outside the
    // run contact window and confirm a loaded contact.
    Pcmf::PhaseEstimator estimator{};
    Pcmf::PhaseSettings settings{};
    Pcmf::PatternSelection run{};
    Pcmf::PatternSelector::Resolve(ContactRegime::Run, GaitDirection::Forward, TerrainClass::Flat, run);
    QueryOptions estimatorOptions{};
    estimatorOptions.WithPlan = false;
    estimatorOptions.Speed = 2.6F;
    estimatorOptions.ConfirmLeft = false;
    estimatorOptions.ConfirmRight = false;
    for (std::uint32_t tick{0U}; tick < 30U; ++tick)
    {
        estimatorOptions.Tick = tick;
        estimator.Update(MakeQuery(estimatorOptions), run, settings, 0.0F, false, false, false);
    }
    estimatorOptions.ConfirmLeft = true;
    estimatorOptions.Tick = 31U;
    const Pcmf::PhaseEstimate& corrected{
        estimator.Update(MakeQuery(estimatorOptions), run, settings, 0.0F, false, false, false)};
    EXPECT_LE(corrected.Warp, settings.WarpRate + 1.0e-5F);
    EXPECT_NE(corrected.ConflictMask & 1U, 0U);
    EXPECT_TRUE(HasPhaseFlag(corrected.Flags, PhaseFlag::Conflict));

    // Epoch increments on Reset and on a committed plan change, and not on a refresh.
    Harness epochHarness{};
    ASSERT_TRUE(epochHarness.Initialize());
    QueryOptions epochOptions{};
    epochOptions.WithPlan = true;
    epochOptions.PlanId = 7U;
    ASSERT_TRUE(epochHarness.Tick(MakeQuery(epochOptions)));
    const std::uint32_t firstEpoch{epochHarness.Report.PhaseEpoch};
    ASSERT_TRUE(epochHarness.Tick(MakeQuery(epochOptions)));
    EXPECT_EQ(epochHarness.Report.PhaseEpoch, firstEpoch);
    epochOptions.Tick = 2U;
    epochOptions.PlanId = 8U;
    ASSERT_TRUE(epochHarness.Tick(MakeQuery(epochOptions)));
    EXPECT_GT(epochHarness.Report.PhaseEpoch, firstEpoch);

    epochHarness.Backend.Reset();
    ASSERT_TRUE(epochHarness.Tick(MakeQuery(epochOptions)));
    EXPECT_GT(epochHarness.Report.PhaseEpoch, firstEpoch + 1U);
}

TEST(PcmfPlanner, DraftLifecycleScheduleAndLoad)
{
    Harness harness{};
    ASSERT_TRUE(harness.Initialize());
    QueryOptions options{};
    options.WithPlan = false;

    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    EXPECT_EQ(harness.Report.HasPlanDraft, 1U);
    ASSERT_EQ(harness.Report.PlanDraft.State, PlanState::Draft);
    EXPECT_GT(harness.Report.ProposedPlanId, 0U);
    EXPECT_EQ(harness.Report.PlanDraft.PlanValidFrom, static_cast<std::uint32_t>(options.Tick + 1U));
    EXPECT_EQ(harness.Report.PlanDraft.SupportScheduleCount, harness.Config.PlanHorizonTicks);
    EXPECT_EQ(ValidateContactPlan(harness.Report.PlanDraft), ContractError::None);
    EXPECT_GE(harness.Report.PlanDraft.PlanId, 1U);
    const std::uint32_t firstPlanId{harness.Report.PlanDraft.PlanId};

    const ContactPlan& plan{harness.Report.PlanDraft};
    for (std::uint32_t tick{0U}; tick < plan.SupportScheduleCount; ++tick)
    {
        const std::uint32_t mask{plan.SupportSchedule[tick]};
        std::uint32_t shareSum{0U};
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            if ((mask & (1U << limb)) == 0U)
            {
                continue;
            }
            EXPECT_GT(plan.ExpectedNormalImpulse[limb][tick], 0);
            EXPECT_GT(plan.ExpectedLoadShare[limb][tick], 0U);
            shareSum += plan.ExpectedLoadShare[limb][tick];
        }
        if (mask != 0U)
        {
            EXPECT_NEAR(static_cast<float>(shareSum), 32767.0F, 2.0F);
        }
    }
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        const MotionLimbPlan& limbPlan{plan.Limbs[limb]};
        EXPECT_LE(limbPlan.ContactFrameCount, 1U);
        EXPECT_LT(limbPlan.PlantTick, limbPlan.ReleaseTick);
        const Pcmf::Vector3 foothold{
            ToMeters(limbPlan.Foothold.X), ToMeters(limbPlan.Foothold.Y), ToMeters(limbPlan.Foothold.Z)};
        const Pcmf::Vector3 planePoint{(limb == 0U) ? -0.12F : 0.12F, 0.10F, 0.0F};
        EXPECT_NEAR(foothold.Z, planePoint.Z, 0.011F);
        const float hipX{(limb == 0U) ? -0.12F : 0.12F};
        const float reachDistance{Pcmf::Length(Pcmf::Subtract(foothold, Pcmf::Vector3{hipX, 0.0F, 0.92F}))};
        EXPECT_LE(reachDistance, 1.10F);
        EXPECT_GT(limbPlan.Confidence, 0U);
    }

    // Lease ticks produce no draft and keep the applied plan.
    options.Tick = 1U;
    options.Kind = PlanTickKind::Lease;
    options.WithPlan = true;
    options.PlanId = 7U;
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    EXPECT_EQ(harness.Report.HasPlanDraft, 0U);
    EXPECT_EQ(harness.Report.PlanDraft.State, PlanState::NoPlan);
    EXPECT_EQ(harness.Report.ProposedPlanId, 0U);
    EXPECT_EQ(harness.Report.AppliedPlanId, 7U);

    // A draft id sequence is deterministic across a fresh backend and monotonic.
    Harness other{};
    ASSERT_TRUE(other.Initialize());
    QueryOptions sequence{};
    sequence.WithPlan = false;
    ASSERT_TRUE(other.Tick(MakeQuery(sequence)));
    EXPECT_EQ(other.Report.PlanDraft.PlanId, firstPlanId);
    sequence.Tick = 1U;
    sequence.WithPlan = true;
    sequence.PlanId = 7U;
    ASSERT_TRUE(other.Tick(MakeQuery(sequence)));
    EXPECT_GT(other.Report.PlanDraft.PlanId, firstPlanId);

    // A rejected draft never replaces the applied plan.
    Harness rejecting{};
    ASSERT_TRUE(rejecting.Initialize());
    QueryOptions rejected{};
    rejected.WithPlan = true;
    rejected.PlanId = 7U;
    rejected.HasSupport = false;
    rejected.HasContactPoints = false;
    ASSERT_TRUE(rejecting.Tick(MakeQuery(rejected)));
    EXPECT_EQ(rejecting.Report.HasPlanDraft, 1U);
    EXPECT_EQ(rejecting.Report.PlanDraft.State, PlanState::Rejected);
    EXPECT_EQ(rejecting.Report.ProposedPlanId, 0U);
    EXPECT_EQ(rejecting.Report.AppliedPlanId, 7U);
    EXPECT_TRUE(HasQualityFlag(rejecting.Report.MotionQualityFlags, MotionQualityFlag::PlanRejected));
    EXPECT_TRUE(HasPlanFlag(rejecting.Report.PlanDraft.Flags, PlanFlag::NoCandidate));
}

TEST(PcmfSolve, PlantedFeetReachClampRootAimAndDisplay)
{
    Harness harness{};
    ASSERT_TRUE(harness.Initialize());
    QueryOptions options{};
    options.WithPlan = true;
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));  // second tick provides age/slip evidence

    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        EXPECT_EQ(harness.Report.Anchors[limb].Valid, 1U);
        EXPECT_EQ(harness.Report.Anchors[limb].ReleaseReason, static_cast<std::uint8_t>(AnchorReleaseReason::None));
        const float anchorX{ToMeters(harness.Report.Anchors[limb].Point.X)};
        const float anchorY{ToMeters(harness.Report.Anchors[limb].Point.Y)};
        const float anchorZ{ToMeters(harness.Report.Anchors[limb].Point.Z)};
        const float footX{harness.Observation().FootActual[limb][0]};
        const float footY{harness.Observation().FootActual[limb][1]};
        const float footZ{harness.Observation().FootActual[limb][2]};
        // L 帧：X 是前向（鞋底点沿前向可伸出约 0.16 m），Y 是侧向。
        EXPECT_NEAR(footX, anchorX, 0.18F);
        EXPECT_NEAR(footY, anchorY, 0.06F);
        EXPECT_NEAR(footZ, anchorZ, 0.03F);
        EXPECT_LE(harness.Report.Anchors[limb].Slip, static_cast<MotionPosition>(std::lround(0.01F * 4096.0F)));
    }
    EXPECT_GT(harness.Observation().RootHeight, harness.Observation().LowestSupportHeight);
    EXPECT_NEAR(harness.Observation().RootHeight, 0.90F, 0.08F);

    // Aim yaw is distributed within per-joint limits.
    QueryOptions aimOptions{};
    aimOptions.Aim = 2.5F;
    aimOptions.Tick = 2U;
    ASSERT_TRUE(harness.Tick(MakeQuery(aimOptions)));
    EXPECT_LE(std::abs(harness.Observation().AimYawApplied), 1.51F);
    float aimSum{0.0F};
    for (float value : harness.Observation().AimDistribution)
    {
        EXPECT_LE(std::abs(value), 0.46F);
        aimSum += value;
    }
    EXPECT_NEAR(aimSum, harness.Observation().AimYawApplied, 1.0e-4F);

    // Display residual is clamped within its cap.
    const float residual{ToMeters(harness.Report.DisplayRoot.Residual.Z)};
    EXPECT_LE(std::abs(residual), harness.Config.MaxDisplayResidual + (1.0F / 4096.0F));

    // An unreachable target is reach-clamped, not stretched.
    Harness unreachable{};
    ASSERT_TRUE(unreachable.Initialize());
    QueryOptions farOptions{};
    farOptions.FootLeftX = -0.12F;
    farOptions.FootY = 1.20F;
    ASSERT_TRUE(unreachable.Tick(MakeQuery(farOptions)));
    EXPECT_TRUE(HasQualityFlag(unreachable.Report.MotionQualityFlags, MotionQualityFlag::ReachClamped));
    EXPECT_EQ(unreachable.Observation().FootClamped[0], 1U);
    EXPECT_EQ(unreachable.Report.Anchors[0].Valid, 0U);
    const Pcmf::Pose farPose{DecodedPose(unreachable.Pose)};
    ExpectPoseFinite(farPose);
    Pcmf::WorldPose farWorld{};
    const Pcmf::Vector3 root{ToMeters(unreachable.Report.PoseRootOffset[0]) + 0.0F,
                             ToMeters(unreachable.Report.PoseRootOffset[1]) + 0.0F,
                             ToMeters(unreachable.Report.PoseRootOffset[2]) + 0.90F};
    Pcmf::EvaluateFk(unreachable.SkeletonData, farPose, root, 0.0F, farWorld);
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        const Pcmf::LimbChain& chain{unreachable.SkeletonData.Limbs[limb]};
        const float thigh{Pcmf::Length(
            Pcmf::Subtract(farWorld.Joints[chain.KneeJoint].Translation, farWorld.Joints[chain.HipJoint].Translation))};
        const float shin{Pcmf::Length(Pcmf::Subtract(farWorld.Joints[chain.AnkleJoint].Translation,
                                                     farWorld.Joints[chain.KneeJoint].Translation))};
        EXPECT_NEAR(thigh, chain.ThighLength, 0.02F);
        EXPECT_NEAR(shin, chain.ShinLength, 0.02F);
    }
}

TEST(PcmfSolve, ForceStepChangesPoseAndPhaseButNotQuery)
{
    Harness neutral{};
    ASSERT_TRUE(neutral.Initialize());
    Harness loaded{};
    ASSERT_TRUE(loaded.Initialize());

    QueryOptions neutralOptions{};
    QueryOptions loadedOptions{};
    loadedOptions.NormalLoadLeft = 1400.0F;
    loadedOptions.NormalLoadRight = 900.0F;
    loadedOptions.DeliveredImpulseLeft = 12.0F;
    loadedOptions.SlipMetersLeft = 0.06F;

    const MotionQuery neutralQuery{MakeQuery(neutralOptions)};
    const MotionQuery loadedQuery{MakeQuery(loadedOptions)};
    const MotionQuery neutralSnapshot{neutralQuery};
    const MotionQuery loadedSnapshot{loadedQuery};
    ASSERT_TRUE(neutral.Tick(neutralQuery));
    ASSERT_TRUE(loaded.Tick(loadedQuery));
    EXPECT_EQ(std::memcmp(&neutralQuery, &neutralSnapshot, sizeof(MotionQuery)), 0);
    EXPECT_EQ(std::memcmp(&loadedQuery, &loadedSnapshot, sizeof(MotionQuery)), 0);

    // The solve is the only force path into the phase, so the force response of tick 0 is
    // applied to the proposal of tick 1; compare the second tick.
    neutralOptions.Tick = 1U;
    loadedOptions.Tick = 1U;
    ASSERT_TRUE(neutral.Tick(MakeQuery(neutralOptions)));
    ASSERT_TRUE(loaded.Tick(MakeQuery(loadedOptions)));

    const Pcmf::Pose neutralPose{DecodedPose(neutral.Pose)};
    const Pcmf::Pose loadedPose{DecodedPose(loaded.Pose)};
    float poseDifference{0.0F};
    for (std::uint32_t joint{0U}; joint < neutralPose.JointCount; ++joint)
    {
        poseDifference += std::abs(neutralPose.Joints[joint].Translation.Z - loadedPose.Joints[joint].Translation.Z);
        poseDifference += std::abs(neutralPose.Joints[joint].Rotation.X - loadedPose.Joints[joint].Rotation.X);
    }
    EXPECT_GT(poseDifference, 1.0e-4F);
    EXPECT_NE(neutral.Report.PhaseRate, loaded.Report.PhaseRate);
    EXPECT_NE(loaded.Report.ForceResponse[0].KneeFlexion, 0);
    EXPECT_NE(neutral.Report.BodyPhase, 0U);
    EXPECT_NE(loaded.Report.BodyPhase, 0U);
}

TEST(PcmfReport, AuthorityNullBackendDeterminismAndPoseOverflow)
{
    // The query is read-only authority.
    Harness harness{};
    ASSERT_TRUE(harness.Initialize());
    const MotionQuery query{MakeQuery(QueryOptions{})};
    const MotionQuery snapshot{query};
    ASSERT_TRUE(harness.Tick(query));
    EXPECT_EQ(std::memcmp(&query, &snapshot, sizeof(MotionQuery)), 0);
    EXPECT_EQ(ValidateMotionReport(harness.Report), ContractError::None);

    // Null backend holds a bind pose and invents no plan.
    Pcmf::NullPoseBackend nullBackend{};
    const Pcmf::Skeleton skeleton{PcmfReference::MakeReferenceSkeleton()};
    ASSERT_TRUE(nullBackend.Initialize(skeleton));
    MotionPoseBuffer nullPose{};
    nullPose.Capacity = MaxPoseJoints;
    MotionReport nullReport{};
    QueryOptions nullOptions{};
    nullOptions.FieldEpoch = 3U;
    const MotionQuery nullQuery{MakeQuery(nullOptions)};
    ASSERT_TRUE(nullBackend.Evaluate(nullQuery, nullPose, nullReport));
    EXPECT_EQ(nullReport.PlanDraft.State, PlanState::NoPlan);
    EXPECT_EQ(nullReport.HasPlanDraft, 0U);
    EXPECT_EQ(nullReport.ProposedPlanId, 0U);
    EXPECT_EQ(nullReport.PhaseConfidence[0], 0U);
    EXPECT_EQ(nullReport.PhaseConfidence[1], 0U);
    EXPECT_TRUE(HasQualityFlag(nullReport.MotionQualityFlags, MotionQualityFlag::NullBackend));
    EXPECT_EQ(nullReport.SkeletonId, skeleton.Id);
    EXPECT_EQ(nullReport.FieldEpoch, 3U);
    EXPECT_EQ(ValidateMotionReport(nullReport), ContractError::None);

    // Same input sequence after Reset produces the same pose and report.
    Harness first{};
    Harness second{};
    ASSERT_TRUE(first.Initialize());
    ASSERT_TRUE(second.Initialize());
    for (std::uint32_t tick{0U}; tick < 8U; ++tick)
    {
        QueryOptions sequence{};
        sequence.Tick = tick;
        sequence.WithPlan = (tick > 0U);
        sequence.PlanId = 7U + (tick / 4U);
        sequence.Speed = 0.8F + (0.2F * static_cast<float>(tick));
        ASSERT_TRUE(first.Tick(MakeQuery(sequence)));
        ASSERT_TRUE(second.Tick(MakeQuery(sequence)));
        ASSERT_EQ(first.Pose.JointCount, second.Pose.JointCount);
        EXPECT_EQ(std::memcmp(first.Pose.Joints, second.Pose.Joints, sizeof(MotionPoseJoint) * first.Pose.JointCount),
                  0);
        EXPECT_EQ(std::memcmp(&first.Report, &second.Report, sizeof(MotionReport)), 0);
    }
    first.Backend.Reset();
    second.Backend.Reset();
    QueryOptions replayed{};
    replayed.WithPlan = false;
    ASSERT_TRUE(first.Tick(MakeQuery(replayed)));
    ASSERT_TRUE(second.Tick(MakeQuery(replayed)));
    EXPECT_EQ(std::memcmp(first.Pose.Joints, second.Pose.Joints, sizeof(MotionPoseJoint) * first.Pose.JointCount), 0);

    // A too-small pose buffer is rejected without partial adoption.
    MotionPoseBuffer small{};
    small.Capacity = 5U;
    small.JointCount = 0U;
    MotionReport overflowReport{};
    ASSERT_FALSE(harness.Backend.Evaluate(MakeQuery(QueryOptions{}), small, overflowReport));
    EXPECT_EQ(small.JointCount, 0U);
    EXPECT_TRUE(HasQualityFlag(overflowReport.MotionQualityFlags, MotionQualityFlag::PoseOverflow));
}

TEST(PcmfReport, TeleportResetsPhaseAnchorsAndConfidence)
{
    Harness harness{};
    ASSERT_TRUE(harness.Initialize());
    QueryOptions options{};
    options.WithPlan = true;
    for (std::uint32_t tick{0U}; tick < 4U; ++tick)
    {
        options.Tick = tick;
        ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    }
    EXPECT_GT(harness.Report.PhaseConfidence[0], 0U);
    EXPECT_EQ(harness.Report.Anchors[0].Valid, 1U);
    const std::uint32_t epochBefore{harness.Report.PhaseEpoch};

    options.Tick = 4U;
    options.Teleport = true;
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    EXPECT_EQ(harness.Report.PhaseConfidence[0], 0U);
    EXPECT_EQ(harness.Report.PhaseConfidence[1], 0U);
    EXPECT_GT(harness.Report.PhaseEpoch, epochBefore);
    EXPECT_TRUE(HasPhaseFlag(harness.Report.PhaseFlags, PhaseFlag::Reset));
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        EXPECT_EQ(harness.Report.Anchors[limb].Valid, 0U);
        EXPECT_EQ(harness.Report.Anchors[limb].ReleaseReason, static_cast<std::uint8_t>(AnchorReleaseReason::Teleport));
    }
}

TEST(PcmfTerrain, FlatSlopeAndStepStayBounded)
{
    struct TerrainCase
    {
        float NormalX;
        float NormalZ;
        float SupportHeight;
    };
    const TerrainCase cases[3]{
        TerrainCase{0.0F, 1.0F, 0.0F},
        TerrainCase{std::sin(12.0F * Pi / 180.0F), std::cos(12.0F * Pi / 180.0F), 0.0F},
        TerrainCase{0.0F, 1.0F, 0.18F},
    };
    for (const TerrainCase& terrainCase : cases)
    {
        Harness harness{};
        ASSERT_TRUE(harness.Initialize());
        QueryOptions options{};
        options.WithPlan = true;
        options.SupportHeight = terrainCase.SupportHeight;
        options.NormalX = terrainCase.NormalX;
        options.NormalZ = terrainCase.NormalZ;
        for (std::uint32_t tick{0U}; tick < 6U; ++tick)
        {
            options.Tick = tick;
            ASSERT_TRUE(harness.Tick(MakeQuery(options)));
            const Pcmf::Pose pose{DecodedPose(harness.Pose)};
            ExpectPoseFinite(pose);
            EXPECT_TRUE(std::isfinite(harness.Observation().RootHeight));
            EXPECT_TRUE(std::isfinite(harness.Observation().LowestSupportHeight));
            EXPECT_GT(harness.Observation().RootHeight, harness.Observation().LowestSupportHeight);
            EXPECT_GE(harness.Observation().RootHeight, harness.Observation().LowestSupportHeight + 0.60F);
            EXPECT_LE(harness.Observation().RootHeight, harness.Observation().LowestSupportHeight + 1.15F);
            for (std::uint32_t limb{0U}; limb < 2U; ++limb)
            {
                const float penetration{harness.Observation().FootActual[limb][2] - terrainCase.SupportHeight};
                EXPECT_GE(penetration, -0.06F);
                EXPECT_LE(penetration, 0.20F);
            }
            EXPECT_EQ(ValidateMotionReport(harness.Report), ContractError::None);
        }
    }
}

TEST(PcmfIntegration, SchedulerCommitLoopKeepsACommittedPlan)
{
    Pcmf::Skeleton skeleton{PcmfReference::MakeReferenceSkeleton()};
    Pcmf::PcmfConfig config{};
    config.PlanHorizonTicks = 24U;
    auto fieldStorage{std::make_unique<Pcmf::Field>()};
    Pcmf::Field& field{*fieldStorage};
    ASSERT_TRUE(PcmfReference::BuildReferenceField(skeleton, FieldSettingsFor(config), field));
    Pcmf::PcmfBackend backend{};
    ASSERT_TRUE(backend.Initialize(skeleton, std::move(field), config));

    MotionScheduler scheduler{};
    MotionSchedulerConfig schedulerConfig{};
    schedulerConfig.ReplanIntervalTicks = 4U;
    schedulerConfig.PlanHorizonTicks = 24U;
    scheduler.SetConfig(schedulerConfig);
    scheduler.Reset();

    MotionPoseBuffer pose{};
    pose.Capacity = MaxPoseJoints;
    MotionReport report{};
    std::uint32_t replanCount{0U};
    for (std::uint64_t tick{0U}; tick < 24U; ++tick)
    {
        const MotionStep step{scheduler.BeginTick(static_cast<std::uint32_t>(tick))};
        QueryOptions options{};
        options.Tick = tick;
        options.WithPlan = false;
        options.Speed = 2.2F;
        MotionQuery query{MakeQuery(options)};
        query.TickKind = step.TickKind;
        if (step.PlanApplied != 0U)
        {
            query.AppliedPlan = scheduler.GetAppliedPlan();
            query.AppliedPlanId = step.AppliedPlanId;
            query.PlanLeaseTicks = static_cast<std::uint16_t>(scheduler.GetAppliedPlan().PlanLeaseTicks);
        }
        (void)scheduler.Predict(query);
        ASSERT_TRUE(backend.Evaluate(query, pose, report)) << "tick " << tick;
        (void)scheduler.Reconcile(query, report);
        if (step.TickKind == PlanTickKind::Replan)
        {
            ++replanCount;
            EXPECT_EQ(report.PlanDraft.State, PlanState::Draft) << "tick " << tick;
            EXPECT_TRUE(scheduler.CommitPlan(report.PlanDraft, static_cast<std::uint32_t>(tick))) << "tick " << tick;
        }
        else
        {
            EXPECT_TRUE(scheduler.CarryLease(static_cast<std::uint32_t>(tick))) << "tick " << tick;
        }
        EXPECT_EQ(step.LeaseExpired, 0U) << "tick " << tick;
        if (tick > 0U)
        {
            EXPECT_EQ(step.PlanApplied, 1U) << "tick " << tick;
        }
        EXPECT_TRUE(scheduler.IsPlanValid(static_cast<std::uint32_t>(tick) + 1U)) << "tick " << tick;
    }
    EXPECT_GE(replanCount, 5U);
}

TEST(PcmfPattern, PatternChangeBlendsWithContactEvent)
{
    Harness harness{};
    ASSERT_TRUE(harness.Initialize());
    QueryOptions options{};
    options.WithPlan = true;
    options.Speed = 0.8F;
    for (std::uint32_t tick{0U}; tick < 4U; ++tick)
    {
        options.Tick = tick;
        ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    }
    const std::uint32_t changesBefore{harness.Observation().PatternChangeCount};
    bool sawChanged{false};
    bool sawTransition{false};
    for (std::uint32_t tick{4U}; tick < 18U; ++tick)
    {
        options.Tick = tick;
        options.Speed = 4.4F;
        ASSERT_TRUE(harness.Tick(MakeQuery(options)));
        sawChanged = sawChanged || (harness.Observation().PatternChanged != 0U);
        sawTransition = sawTransition || (harness.Observation().TransitionActive != 0U);
        ExpectPoseFinite(DecodedPose(harness.Pose));
    }
    EXPECT_GT(harness.Observation().PatternChangeCount, changesBefore);
    EXPECT_TRUE(sawChanged);
    EXPECT_TRUE(sawTransition);
    EXPECT_GT(harness.Observation().PatternChangeTick, 0U);
    EXPECT_EQ(harness.Report.ContactRegimeId, static_cast<std::uint32_t>(ContactRegime::Run));
}

TEST(PcmfPhase, ValidKernelContactIsNotVetoedByPhaseProposal)
{
    Harness harness{};
    ASSERT_TRUE(harness.Initialize());
    QueryOptions options{};
    options.WithPlan = true;
    options.PlanId = 7U;
    options.Speed = 1.2F;
    bool sawConflict{false};
    bool sawPhaseConflictRelease{false};
    bool sawValidAnchor{false};
    for (std::uint32_t tick{0U}; tick < 100U; ++tick)
    {
        options.Tick = tick;
        ASSERT_TRUE(harness.Tick(MakeQuery(options)));
        EXPECT_EQ(harness.Report.Limbs[1].Contact, ContactState::Confirmed);
        sawConflict = sawConflict || HasPhaseFlag(harness.Report.PhaseFlags, PhaseFlag::Conflict);
        sawPhaseConflictRelease =
            sawPhaseConflictRelease || ((harness.Report.Anchors[1].Valid == 0U) &&
                                        (harness.Report.Anchors[1].ReleaseReason ==
                                         static_cast<std::uint8_t>(AnchorReleaseReason::PhaseConflict)));
        sawValidAnchor = sawValidAnchor || (harness.Report.Anchors[1].Valid == 1U);
        if (harness.Observation().FootActual[1][0] != 0.0F)
        {
            EXPECT_LT(std::abs(harness.Observation().FootActual[1][0]), 0.40F);
        }
    }
    EXPECT_TRUE(sawConflict);
    EXPECT_TRUE(sawPhaseConflictRelease);
    EXPECT_TRUE(sawValidAnchor);
}
TEST(PcmfBinding, ValidationRejectsBadTables)
{
    const Pcmf::Skeleton skeleton{PcmfReference::MakeReferenceSkeleton()};
    Pcmf::BindingView binding{MakeReferenceBinding()};
    EXPECT_EQ(Pcmf::ValidateBindingView(binding, skeleton.LimbCount, skeleton.JointCount), Pcmf::BindingError::None);
    EXPECT_FALSE(Pcmf::IsBindingEmpty(binding));

    Pcmf::BindingView bad{binding};
    bad.StateCount = Pcmf::MaxBindingStates + 1U;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::StateCountOutOfRange);

    bad = binding;
    bad.SiteCount = Pcmf::MaxBindingSites + 1U;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::SiteCountOutOfRange);

    bad = binding;
    bad.States[1].StateId = 7U;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::StateIdNotSequential);

    bad = binding;
    bad.States[1].RegimeId = 99U;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::RegimeOutOfRange);

    bad = binding;
    bad.States[1].StrideM = 0.0F;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::StrideNotPositive);

    bad = binding;
    bad.States[1].CadenceMaxHz = -1.0F;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::CadenceNotPositive);

    bad = binding;
    bad.States[1].StanceWindowS = 0.0F;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::StanceNotPositive);

    bad = binding;
    bad.States[1].SolePointCount = 0U;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::SolePointCountOutOfRange);

    bad = binding;
    bad.States[1].FirstSite = 1U;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::SiteRangeOutOfRange);

    bad = binding;
    bad.Sites[0].LimbChannel = 2U;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::LimbChannelOutOfRange);

    bad = binding;
    bad.Sites[1].LimbChannel = bad.Sites[0].LimbChannel;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::DuplicateLimbChannel);

    bad = binding;
    bad.Sites[0].BoneJoint = 18U;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::BoneJointOutOfRange);

    bad = binding;
    bad.Sites[1].Slot = bad.Sites[0].Slot;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::SiteOrderInvalid);

    bad = binding;
    bad.States[2].RegimeId = bad.States[1].RegimeId;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::SharedRegimeMismatch);

    bad = binding;
    bad.Sites[1].State = 2U;
    EXPECT_EQ(Pcmf::ValidateBindingView(bad, 2U, 18U), Pcmf::BindingError::SiteStateOutOfRange);

    // The backend rejects an invalid binding at initialization.
    auto field{std::make_unique<Pcmf::Field>()};
    Pcmf::PcmfBackend backend{};
    Pcmf::PcmfConfig config{};
    const Pcmf::FieldSettings settings{FieldSettingsFor(config)};
    ASSERT_TRUE(PcmfReference::BuildReferenceField(skeleton, settings, *field));
    EXPECT_FALSE(backend.Initialize(skeleton, std::move(*field), bad, config));

    // An empty binding is valid and selects the prototype fallback.
    Pcmf::BindingView empty{};
    EXPECT_TRUE(Pcmf::IsBindingEmpty(empty));
    EXPECT_EQ(Pcmf::ValidateBindingView(empty, 2U, 18U), Pcmf::BindingError::None);
    auto fallbackField{std::make_unique<Pcmf::Field>()};
    ASSERT_TRUE(PcmfReference::BuildReferenceField(skeleton, settings, *fallbackField));
    Pcmf::PcmfBackend fallbackBackend{};
    EXPECT_TRUE(fallbackBackend.Initialize(skeleton, std::move(*fallbackField), empty, config));
    EXPECT_TRUE(Pcmf::IsBindingEmpty(fallbackBackend.GetBinding()));
}

TEST(PcmfBinding, StanceTicksAndStateLookup)
{
    const Pcmf::BindingView binding{MakeReferenceBinding()};
    EXPECT_EQ(Pcmf::FindBindingStateByRegime(binding, static_cast<std::uint32_t>(ContactRegime::Walk)), 1U);
    EXPECT_EQ(Pcmf::FindBindingStateByRegime(binding, static_cast<std::uint32_t>(ContactRegime::Flight)), 0xFFFFFFFFU);
    EXPECT_EQ(Pcmf::FindBindingSite(binding, 1U, 0U), 0U);
    EXPECT_EQ(Pcmf::FindBindingSite(binding, 1U, 1U), 1U);
    EXPECT_EQ(Pcmf::FindBindingSite(binding, 0U, 0U), 0xFFFFFFFFU);
    EXPECT_EQ(Pcmf::FindBindingSite(binding, 3U, 1U), 5U);
    EXPECT_EQ(binding.Sites[4].BoneJoint, 3U);

    // 0.5 s at the 1/60 s step is 30 ticks; a 2.0 s window rounds up to 120.
    EXPECT_EQ(Pcmf::BindingStanceTicks(binding.States[1], 16667U), 30U);
    Pcmf::BindingState slow{binding.States[1]};
    slow.StanceWindowS = 2.0F;
    EXPECT_EQ(Pcmf::BindingStanceTicks(slow, 16667U), 120U);
    slow.StanceWindowS = 0.0F;
    EXPECT_EQ(Pcmf::BindingStanceTicks(slow, 16667U), 0U);
}

TEST(PcmfPhase, AchievedSpeedOverBindingStride)
{
    // Walk state: stride 1.4 m. Below the 3.64 m/s cap the advance is exactly speed/stride*dt.
    constexpr float stride{1.4F};
    constexpr float deltaSeconds{16667.0e-6F};
    for (const float speed : {0.4F, 0.8F, 1.5F, 2.0F})
    {
        Harness harness{};
        ASSERT_TRUE(harness.Initialize(Pcmf::PcmfConfig{}, true));
        QueryOptions options{};
        options.WithPlan = false;
        options.Speed = speed;
        options.LadderStateId = 2U;  // binding state 2 = walk (one-based query id)
        options.ConfirmLeft = false;
        options.ConfirmRight = false;
        ASSERT_TRUE(harness.Tick(MakeQuery(options)));
        const Pcmf::PcmfObservability& observation{harness.Observation()};
        EXPECT_EQ(observation.PhaseStateId, 1U);
        EXPECT_NEAR(observation.PhaseStrideM, stride, 1.0e-5F);
        EXPECT_NEAR(observation.PhaseCadenceMaxHz, 2.6F, 1.0e-5F);
        EXPECT_EQ(observation.CadenceClamped, 0U);
        const float expected{(speed / stride) * deltaSeconds};
        const float actual{static_cast<float>(harness.Report.PhaseRate) / 32767.0F};
        EXPECT_NEAR(actual, expected, 2.0F / 32767.0F);
        EXPECT_EQ(observation.PhaseSpeed, static_cast<std::int32_t>(std::lround(speed * 65536.0F)));
        EXPECT_EQ(observation.PhaseSpeedCap, static_cast<std::int32_t>(std::lround(stride * 2.6F * 65536.0F)));
    }

    // The rate is achieved-speed driven: the intent block cannot move it.
    Harness lazy{};
    Harness eager{};
    ASSERT_TRUE(lazy.Initialize(Pcmf::PcmfConfig{}, true));
    ASSERT_TRUE(eager.Initialize(Pcmf::PcmfConfig{}, true));
    QueryOptions options{};
    options.WithPlan = false;
    options.Speed = 1.0F;
    options.LadderStateId = 2U;
    options.ConfirmLeft = false;
    options.ConfirmRight = false;
    MotionQuery lazyQuery{MakeQuery(options)};
    lazyQuery.IntentMagnitude = 0U;
    MotionQuery eagerQuery{MakeQuery(options)};
    eagerQuery.IntentMagnitude = MotionFractionOne;
    ASSERT_TRUE(lazy.Tick(lazyQuery));
    ASSERT_TRUE(eager.Tick(eagerQuery));
    EXPECT_EQ(lazy.Report.PhaseRate, eager.Report.PhaseRate);
}

TEST(PcmfPhase, CadenceClampReportsStateSpeedCap)
{
    Harness harness{};
    ASSERT_TRUE(harness.Initialize(Pcmf::PcmfConfig{}, true));
    QueryOptions options{};
    options.WithPlan = false;
    options.Speed = 5.0F;
    options.LadderStateId = 2U;  // walk, 1.4 m * 2.6 Hz = 3.64 m/s cap
    options.ConfirmLeft = false;
    options.ConfirmRight = false;
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    const Pcmf::PcmfObservability& observation{harness.Observation()};
    EXPECT_TRUE(HasPhaseFlag(harness.Report.PhaseFlags, PhaseFlag::CadenceClamped));
    EXPECT_EQ(observation.CadenceClamped, 1U);
    EXPECT_EQ(observation.PhaseStateId, 1U);
    EXPECT_EQ(observation.PhaseSpeed, static_cast<std::int32_t>(std::lround(5.0F * 65536.0F)));
    EXPECT_EQ(observation.PhaseSpeedCap, static_cast<std::int32_t>(std::lround(3.64F * 65536.0F)));
    const float rate{static_cast<float>(harness.Report.PhaseRate) / 32767.0F};
    const float capRate{2.6F * 16667.0e-6F};
    EXPECT_NEAR(rate, capRate, 2.0F / 32767.0F);
}

TEST(PcmfPhase, ZeroRateAtZeroSpeedAndNeverNegative)
{
    Harness harness{};
    ASSERT_TRUE(harness.Initialize(Pcmf::PcmfConfig{}, true));
    QueryOptions options{};
    options.WithPlan = false;
    options.Speed = 0.0F;
    options.LadderStateId = 2U;
    options.ConfirmLeft = false;
    options.ConfirmRight = false;
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    EXPECT_EQ(harness.Report.PhaseRate, 0U);
    EXPECT_EQ(harness.Report.BodyPhase, 0U);
    EXPECT_EQ(harness.Observation().CadenceClamped, 0U);
    for (std::uint32_t tick{1U}; tick < 6U; ++tick)
    {
        options.Tick = tick;
        ASSERT_TRUE(harness.Tick(MakeQuery(options)));
        EXPECT_EQ(harness.Report.PhaseRate, 0U);
        EXPECT_EQ(harness.Report.BodyPhase, 0U);
    }
}

TEST(PcmfPhase, UsesRealTickDelta)
{
    // A 0.7 m/s body over a 1.4 m stride advances one cycle per second at every tick rate.
    const std::uint32_t deltas[4]{50000U, 16667U, 15625U, 7813U};
    for (const std::uint32_t delta : deltas)
    {
        Harness harness{};
        ASSERT_TRUE(harness.Initialize(Pcmf::PcmfConfig{}, true));
        QueryOptions options{};
        options.WithPlan = false;
        options.Speed = 0.7F;
        options.LadderStateId = 2U;
        options.DeltaMicroseconds = delta;
        options.ConfirmLeft = false;
        options.ConfirmRight = false;
        ASSERT_TRUE(harness.Tick(MakeQuery(options)));
        const float perTick{static_cast<float>(harness.Report.PhaseRate) / 32767.0F};
        const float secondsPerTick{static_cast<float>(delta) * 1.0e-6F};
        const float cyclesPerSecond{perTick / secondsPerTick};
        EXPECT_NEAR(cyclesPerSecond, (0.7F / 1.4F), 0.02F) << delta;
    }
}

TEST(PcmfPattern, LadderStateRegimeComesFromBinding)
{
    Harness harness{};
    ASSERT_TRUE(harness.Initialize(Pcmf::PcmfConfig{}, true));
    QueryOptions options{};
    options.WithPlan = false;
    options.Speed = 0.2F;        // below every speed threshold
    options.LadderStateId = 4U;  // binding state 4 = run
    options.ConfirmLeft = false;
    options.ConfirmRight = false;
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    EXPECT_EQ(harness.Report.ContactRegimeId, static_cast<std::uint32_t>(ContactRegime::Run));
    EXPECT_EQ(harness.Observation().PhaseStateId, 3U);
    EXPECT_EQ(harness.Observation().LadderStateId, 4U);
    EXPECT_NEAR(harness.Observation().PhaseStrideM, 2.8F, 1.0e-5F);

    // Without a selected state the speed thresholds remain the fallback.
    Harness fallbackHarness{};
    ASSERT_TRUE(fallbackHarness.Initialize(Pcmf::PcmfConfig{}, true));
    QueryOptions fallbackOptions{};
    fallbackOptions.WithPlan = false;
    fallbackOptions.Speed = 0.2F;
    fallbackOptions.ConfirmLeft = false;
    fallbackOptions.ConfirmRight = false;
    ASSERT_TRUE(fallbackHarness.Tick(MakeQuery(fallbackOptions)));
    EXPECT_EQ(fallbackHarness.Report.ContactRegimeId, static_cast<std::uint32_t>(ContactRegime::Stop));
    EXPECT_EQ(fallbackHarness.Observation().PhaseStateId, 0U);
}

TEST(PcmfPattern, StrafeDirectionFollowsTheClipTags)
{
    // The clip table tags the source's left family (Walk_L, Jog_Left) as StrafeLeft; that family
    // travels +Y here. This locks the tag mapping, not the L-frame right label.
    Pcmf::PatternSettings settings{};
    QueryOptions options{};
    options.WithPlan = false;
    options.Speed = 0.0F;
    MotionQuery query{MakeQuery(options)};
    query.BodyVelocity = MotionVector{0, Speed(1.5F), 0};
    Pcmf::PatternSelector selector{};
    EXPECT_EQ(selector.Update(query, settings).Direction, GaitDirection::StrafeLeft);

    query.BodyVelocity = MotionVector{0, Speed(-1.5F), 0};
    Pcmf::PatternSelector other{};
    EXPECT_EQ(other.Update(query, settings).Direction, GaitDirection::StrafeRight);
}

TEST(PcmfPlan, ReleaseTickFromContactWindowIsNotTruncated)
{
    Pcmf::PcmfConfig config{};
    config.PlanHorizonTicks = 8U;
    Harness harness{};
    ASSERT_TRUE(harness.Initialize(config, true));
    QueryOptions options{};
    options.WithPlan = false;
    options.Speed = 0.8F;
    options.LadderStateId = 2U;
    options.ConfirmLeft = false;
    options.ConfirmRight = false;
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    ASSERT_EQ(harness.Report.HasPlanDraft, 1U);
    const ContactPlan& plan{harness.Report.PlanDraft};
    ASSERT_EQ(plan.State, PlanState::Draft);
    const std::uint32_t validFrom{plan.PlanValidFrom};
    EXPECT_EQ(validFrom, static_cast<std::uint32_t>(options.Tick + 1U));

    // Walk stance at 0.8 m/s lasts about 65 ticks; the 8-tick horizon must not clip it.
    bool beyondHorizon{false};
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        beyondHorizon = beyondHorizon || (plan.Limbs[limb].ReleaseTick > plan.PlanValidTo);
        EXPECT_LT(plan.Limbs[limb].PlantTick, plan.Limbs[limb].ReleaseTick);
    }
    EXPECT_TRUE(beyondHorizon);

    // The window-end phase image agrees with the drafted release tick within two ticks.
    Pcmf::PatternSelection expected{};
    Pcmf::PatternSelector::BuildWindows(static_cast<ContactRegime>(harness.Report.ContactRegimeId),
                                        static_cast<GaitDirection>(harness.Report.DirectionId),
                                        static_cast<TerrainClass>(harness.Report.TerrainId),
                                        2U,
                                        expected);
    const float phaseRate{static_cast<float>(harness.Observation().PhaseRate) / 32767.0F};
    // The window is expressed in body phase; its start is the limb offset, so the offset enters
    // the image through window.End only and is never added to the sampled body phase.
    const float bodyPhaseAtValidFrom{
        Frac((static_cast<float>(harness.Observation().BodyPhase) / 32767.0F) + phaseRate)};
    ASSERT_GT(phaseRate, 0.0F);
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        const float releaseOffset{Frac(expected.GetWindow(limb).End - bodyPhaseAtValidFrom) / phaseRate};
        const auto expectedRelease{static_cast<std::uint32_t>(std::lround(releaseOffset))};
        EXPECT_NEAR(
            static_cast<double>(plan.Limbs[limb].ReleaseTick), static_cast<double>(validFrom + expectedRelease), 2.0)
            << "limb " << limb;
    }
    // The limb windows are rotated by their offsets, so their release images differ.
    EXPECT_NE(plan.Limbs[0].ReleaseTick, plan.Limbs[1].ReleaseTick);
}

TEST(PcmfPlan, RefreshKeepsInForceReleaseTick)
{
    Harness harness{};
    ASSERT_TRUE(harness.Initialize());
    QueryOptions options{};
    options.WithPlan = true;
    options.PlanId = 7U;
    options.PlanPatternId = 1U;  // walk/forward/flat
    options.Speed = 0.8F;
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    options.Tick = 1U;
    const MotionQuery query{MakeQuery(options)};
    ASSERT_TRUE(harness.Tick(query));
    ASSERT_EQ(harness.Report.HasPlanDraft, 1U);
    ASSERT_EQ(harness.Report.PlanDraft.PatternId, query.AppliedPlan.PatternId);
    // The applied plant spans ticks 0..29; at validFrom = 2 it is in force, so the draft keeps
    // its window even though the recomputed phase image would differ.
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        EXPECT_EQ(harness.Report.PlanDraft.Limbs[limb].PlantTick, query.AppliedPlan.Limbs[limb].PlantTick);
        EXPECT_EQ(harness.Report.PlanDraft.Limbs[limb].ReleaseTick, query.AppliedPlan.Limbs[limb].ReleaseTick);
    }

    // A pattern change is not a refresh: the draft re-images the window. The regime axis has
    // hysteresis, so hold the faster speed until the new regime is selected.
    options.Speed = 3.5F;
    for (options.Tick = 2U; options.Tick < 8U; ++options.Tick)
    {
        const MotionQuery changed{MakeQuery(options)};
        ASSERT_TRUE(harness.Tick(changed));
    }
    EXPECT_EQ(harness.Report.ContactRegimeId, static_cast<std::uint32_t>(ContactRegime::Run));
    ASSERT_EQ(harness.Report.HasPlanDraft, 1U);
    EXPECT_NE(harness.Report.PlanDraft.PatternId, 1U);
}

TEST(PcmfPlan, BindingStanceFallback)
{
    const Pcmf::Skeleton skeleton{PcmfReference::MakeReferenceSkeleton()};
    Pcmf::ContactPlanner planner{};
    QueryOptions options{};
    options.WithPlan = false;
    const MotionQuery query{MakeQuery(options)};

    Pcmf::PatternSelection pattern{};
    Pcmf::PatternSelector::BuildWindows(ContactRegime::Flight, GaitDirection::Forward, TerrainClass::Flat, 2U, pattern);
    pattern.Stride = 2.8F;
    pattern.CadenceMaxHz = 3.0F;
    pattern.StanceWindowS = 0.4F;
    pattern.BindingStateValid = 1U;
    pattern.PatternId = 99U;
    Pcmf::PhaseEstimate phase{};
    phase.BodyPhase = 0.1F;
    phase.PhaseRate = 0.02F;
    const Pcmf::PlanSettings settings{};
    const Pcmf::PlanDraftResult draft{planner.Draft(query, skeleton, pattern, phase, settings)};
    ASSERT_EQ(draft.Produced, 1U);
    ASSERT_EQ(draft.Accepted, 1U);
    const std::uint32_t stanceTicks{24U};  // ceil(0.4 s / 1/60 s)
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        EXPECT_EQ(draft.Plan.Limbs[limb].PlantTick, draft.Plan.PlanValidFrom);
        EXPECT_EQ(draft.Plan.Limbs[limb].ReleaseTick, draft.Plan.PlanValidFrom + stanceTicks);
    }
}

TEST(PcmfPlan, HipProxyMatchesTheFootholdSide)
{
    const Pcmf::Skeleton skeleton{PcmfReference::MakeReferenceSkeleton()};
    Pcmf::ContactPlanner planner{};
    QueryOptions options{};
    options.WithPlan = false;
    MotionQuery query{MakeQuery(options)};
    query.BodyPosition = MotionVector{0, 0, Meter(0.2F)};
    query.BodyVelocity = MotionVector{0, 0, 0};

    Pcmf::PatternSelection pattern{};
    Pcmf::PatternSelector::BuildWindows(ContactRegime::Walk, GaitDirection::Forward, TerrainClass::Flat, 2U, pattern);
    Pcmf::PhaseEstimate phase{};
    phase.BodyPhase = 0.0F;
    phase.PhaseRate = 0.02F;
    Pcmf::PlanSettings settings{};
    settings.StanceHalfWidth = 0.4F;
    settings.ReachScale = 0.5F;
    settings.PelvisHeight = 0.1F;
    const Pcmf::PlanDraftResult draft{planner.Draft(query, skeleton, pattern, phase, settings)};
    ASSERT_EQ(draft.Produced, 1U);
    // A mirrored hip proxy puts the far hip outside the reach and drops both limbs to the
    // low-confidence fallback, even though the nominal foothold itself is reachable.
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        EXPECT_EQ(draft.Plan.Limbs[limb].Confidence, settings.FootholdConfidence) << "limb " << limb;
    }
}

TEST(PcmfReport, EchoesDriveCountersFromQuery)
{
    Harness harness{};
    ASSERT_TRUE(harness.Initialize());
    QueryOptions options{};
    options.WithPlan = true;
    options.ConfirmLeft = true;
    options.ConfirmRight = false;
    options.NormalLoadLeft = 500.0F;
    options.NormalLoadRight = 700.0F;
    options.DeliveredImpulseLeft = 6.0F;
    options.RemainingLeft = 30.0F;
    options.SlipMetersLeft = 0.02F;
    options.PlantIdBase = 41U;
    options.LimbClock = 9U;
    const MotionQuery query{MakeQuery(options)};
    ASSERT_TRUE(harness.Tick(query));
    ASSERT_EQ(harness.Report.LimbCount, 2U);
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        EXPECT_EQ(std::memcmp(&harness.Report.Limbs[limb], &query.Limbs[limb], sizeof(MotionLimb)), 0)
            << "limb " << limb;
    }
    EXPECT_EQ(harness.Report.Limbs[0].DeliveredImpulse, static_cast<MotionImpulse>(std::lround(6.0F * 65536.0F)));
    EXPECT_EQ(harness.Report.Limbs[0].RemainingImpulse, static_cast<MotionImpulse>(std::lround(30.0F * 65536.0F)));
    EXPECT_EQ(harness.Report.Limbs[0].NormalLoad, static_cast<MotionForce>(std::lround(500.0F * 1024.0F)));
    EXPECT_EQ(harness.Report.Limbs[0].Slip, Meter(0.02F));
    EXPECT_EQ(harness.Report.Limbs[1].Contact, ContactState::Swing);
    // The anchors echo the kernel plant identity and the limb clock; the swing limb holds no
    // anchor, so its report entry stays at the zero record.
    EXPECT_EQ(harness.Report.Anchors[0].PlantId, 41U);
    EXPECT_EQ(harness.Report.Anchors[1].PlantId, 0U);
    EXPECT_EQ(harness.Report.Anchors[0].Age, 9U);
    EXPECT_EQ(harness.Observation().PlantId[0], 41U);
    EXPECT_EQ(harness.Observation().LimbClock[1], 9U);
}

TEST(PcmfAnchor, EchoesKernelPlantAndClockAndReleasesOnChange)
{
    Harness harness{};
    ASSERT_TRUE(harness.Initialize());
    QueryOptions options{};
    options.WithPlan = true;
    options.PlantIdBase = 100U;
    options.LimbClock = 3U;
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    EXPECT_EQ(harness.Report.Anchors[0].Valid, 1U);
    EXPECT_EQ(harness.Report.Anchors[0].PlantId, 100U);
    EXPECT_EQ(harness.Report.Anchors[0].Age, 3U);

    // Same plant: the anchor is held and the echoed clock advances with the kernel's clock.
    options.Tick = 1U;
    options.LimbClock = 4U;
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    EXPECT_EQ(harness.Report.Anchors[0].Valid, 1U);
    EXPECT_EQ(harness.Report.Anchors[0].Age, 4U);

    // A new plant id ends the old anchor; the solver mints no identity of its own.
    options.Tick = 2U;
    options.LimbClock = 0U;
    options.PlantIdBase = 200U;
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    EXPECT_EQ(harness.Report.Anchors[0].Valid, 0U);
    EXPECT_EQ(harness.Report.Anchors[0].ReleaseReason, static_cast<std::uint8_t>(AnchorReleaseReason::PlantChanged));

    // The next confirmed tick captures the new kernel plant.
    options.Tick = 3U;
    ASSERT_TRUE(harness.Tick(MakeQuery(options)));
    EXPECT_EQ(harness.Report.Anchors[0].Valid, 1U);
    EXPECT_EQ(harness.Report.Anchors[0].PlantId, 200U);
}
TEST(PcmfReport, CadenceClampedReplayIsDeterministic)
{
    Harness first{};
    Harness second{};
    ASSERT_TRUE(first.Initialize(Pcmf::PcmfConfig{}, true));
    ASSERT_TRUE(second.Initialize(Pcmf::PcmfConfig{}, true));
    QueryOptions options{};
    options.WithPlan = false;
    options.Speed = 5.0F;
    options.LadderStateId = 2U;  // walk; 3.64 m/s cap so the clamp stays active
    options.ConfirmLeft = false;
    options.ConfirmRight = false;
    for (std::uint32_t tick{0U}; tick < 4U; ++tick)
    {
        options.Tick = tick;
        ASSERT_TRUE(first.Tick(MakeQuery(options)));
        ASSERT_TRUE(second.Tick(MakeQuery(options)));
        EXPECT_TRUE(HasPhaseFlag(first.Report.PhaseFlags, PhaseFlag::CadenceClamped));
        EXPECT_EQ(first.Report.PhaseFlags, second.Report.PhaseFlags);
        EXPECT_EQ(first.Observation().CadenceClamped, 1U);
        EXPECT_EQ(std::memcmp(&first.Report, &second.Report, sizeof(MotionReport)), 0);
    }
}
