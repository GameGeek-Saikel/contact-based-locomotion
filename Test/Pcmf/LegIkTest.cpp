// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LegIkTest.cpp
 * @brief Two-bone leg solve: authored knee plane, one hinge axis, reach clamp, determinism.
 */

#include <Cbl/Animation/Pcmf/LegIk.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace
{
    namespace Pcmf = Cbl::Pcmf;

    constexpr float ThighLength{0.45F};

    constexpr float ShinLength{0.44F};

    /** @return The rotation of a thigh pitched about world Y and rolled about world Z. */
    [[nodiscard]] Pcmf::Quaternion ThighRotation(float InPitch, float InRoll) noexcept
    {
        const Pcmf::Quaternion pitch{Pcmf::FromAxisAngle(Pcmf::Vector3{0.0F, 1.0F, 0.0F}, InPitch)};
        const Pcmf::Quaternion roll{Pcmf::FromAxisAngle(Pcmf::Vector3{0.0F, 0.0F, 1.0F}, InRoll)};
        return Pcmf::Normalize(Pcmf::Multiply(pitch, roll));
    }

    /** @return The authored knee position for a thigh at @p InThigh with a downward bone. */
    [[nodiscard]] Pcmf::Vector3 AuthoredKnee(const Pcmf::Vector3& InHip, const Pcmf::Quaternion& InThigh) noexcept
    {
        return Pcmf::Add(InHip, Pcmf::Scale(Pcmf::Rotate(InThigh, Pcmf::Vector3{0.0F, 0.0F, -1.0F}), ThighLength));
    }

    /** @return The authored ankle for a knee flexed @p InFlexion radians toward the thigh's back. */
    [[nodiscard]] Pcmf::Vector3 AuthoredAnkle(const Pcmf::Vector3& InHip,
                                              const Pcmf::Quaternion& InThigh,
                                              float InFlexion) noexcept
    {
        const Pcmf::Vector3 knee{AuthoredKnee(InHip, InThigh)};
        const Pcmf::Vector3 down{Pcmf::Rotate(InThigh, Pcmf::Vector3{0.0F, 0.0F, -1.0F})};
        const Pcmf::Vector3 hinge{Pcmf::Rotate(InThigh, Pcmf::Vector3{0.0F, 1.0F, 0.0F})};
        const Pcmf::Vector3 shin{Pcmf::Rotate(Pcmf::FromAxisAngle(hinge, InFlexion), down)};
        return Pcmf::Add(knee, Pcmf::Scale(shin, ShinLength));
    }

    /** @return One solve input whose knee plane comes from @p InThigh and the authored leg. */
    [[nodiscard]] Pcmf::LegIkInput MakeInput(const Pcmf::Vector3& InHip,
                                             const Pcmf::Vector3& InAnkleTarget,
                                             const Pcmf::Quaternion& InThigh) noexcept
    {
        Pcmf::LegIkInput input{};
        input.Hip = InHip;
        input.AnkleTarget = InAnkleTarget;
        input.HingeAxis = Pcmf::Rotate(InThigh, Pcmf::Vector3{0.0F, 1.0F, 0.0F});
        input.KneeHinge = input.HingeAxis;
        input.AuthoredKnee = Pcmf::Subtract(AuthoredKnee(InHip, InThigh), InHip);
        input.ThighLength = ThighLength;
        input.ShinLength = ShinLength;
        input.ReachScale = 0.985F;
        return input;
    }

    /** @return The angle between the knee plane normal and the hinge axis, radians. */
    [[nodiscard]] float HingeError(const Pcmf::LegIkInput& InInput, const Pcmf::LegIkResult& InResult) noexcept
    {
        const Pcmf::Vector3 thigh{Pcmf::Normalize(Pcmf::Subtract(InResult.Knee, InInput.Hip))};
        const Pcmf::Vector3 shin{Pcmf::Normalize(Pcmf::Subtract(InResult.Ankle, InResult.Knee))};
        const Pcmf::Vector3 normal{Pcmf::Normalize(Pcmf::Cross(thigh, shin))};
        // The solve orthogonalizes the authored axis against the actual hip-ankle line, so the
        // invariant measures the plane against that same orthogonalized axis.
        const Pcmf::Vector3 axis{Pcmf::Normalize(Pcmf::Subtract(InResult.Ankle, InInput.Hip))};
        const Pcmf::Vector3 hinge{
            Pcmf::Normalize(Pcmf::Subtract(InInput.HingeAxis, Pcmf::Scale(axis, Pcmf::Dot(InInput.HingeAxis, axis))))};
        if (Pcmf::Length(hinge) < 1.0e-6F)
        {
            return 0.0F;
        }
        return std::acos(std::clamp(std::fabs(Pcmf::Dot(normal, hinge)), 0.0F, 1.0F));
    }
}  // namespace

TEST(LegIk, AuthoredPoseIsAFixedPoint)
{
    for (float flexion : {0.45F, 0.80F, 1.20F})
    {
        const Pcmf::Quaternion thigh{ThighRotation(0.35F, 0.12F)};
        const Pcmf::Vector3 hip{1.0F, -0.2F, 0.9F};
        const Pcmf::Vector3 ankle{AuthoredAnkle(hip, thigh, flexion)};
        const Pcmf::Vector3 knee{AuthoredKnee(hip, thigh)};
        const Pcmf::LegIkInput input{MakeInput(hip, ankle, thigh)};

        Pcmf::LegIkResult result{};
        ASSERT_TRUE(Pcmf::SolveLegIk(input, result));
        EXPECT_LT(Pcmf::Length(Pcmf::Subtract(result.Knee, knee)), 1.0e-4F) << "flexion " << flexion;
        EXPECT_LT(Pcmf::Length(Pcmf::Subtract(result.Ankle, ankle)), 1.0e-4F) << "flexion " << flexion;
        EXPECT_NEAR(result.ClampAmount, 0.0F, 1.0e-6F);
        EXPECT_LT(HingeError(input, result), 1.0e-3F);
    }
}

TEST(LegIk, KneeLocalRotationIsASingleHinge)
{
    const Pcmf::Vector3 hip{0.0F, 0.0F, 0.95F};
    for (float pitch : {-0.4F, 0.0F, 0.4F})
    {
        for (float roll : {-0.3F, 0.0F, 0.3F})
        {
            const Pcmf::Quaternion thigh{ThighRotation(pitch, roll)};
            const Pcmf::Vector3 ankle{AuthoredAnkle(hip, thigh, 0.4F)};
            Pcmf::LegIkInput input{MakeInput(hip, ankle, thigh)};
            input.AnkleTarget = Pcmf::Add(ankle, Pcmf::Vector3{0.03F, 0.02F, -0.02F});

            Pcmf::LegIkResult result{};
            ASSERT_TRUE(Pcmf::SolveLegIk(input, result));
            const Pcmf::Quaternion inverse{
                -result.ThighRotation.X, -result.ThighRotation.Y, -result.ThighRotation.Z, result.ThighRotation.W};
            const Pcmf::Quaternion knee{Pcmf::Normalize(Pcmf::Multiply(inverse, result.ShinRotation))};
            // A hinge about local Y leaves no X or Z component in the knee rotation.
            EXPECT_LT(std::fabs(knee.X), 1.0e-5F);
            EXPECT_LT(std::fabs(knee.Z), 1.0e-5F);
            EXPECT_GT(std::fabs(knee.Y), 1.0e-3F);
            EXPECT_LT(HingeError(input, result), 1.0e-3F);
        }
    }
}

TEST(LegIk, TargetSweepStaysContinuousNearFullExtension)
{
    const Pcmf::Quaternion thigh{ThighRotation(0.2F, 0.0F)};
    const Pcmf::Vector3 hip{0.0F, 0.0F, 0.9F};
    const Pcmf::Vector3 direction{Pcmf::Normalize(Pcmf::Subtract(AuthoredAnkle(hip, thigh, 0.6F), hip))};
    // The authored knee offset, projected off the hip-ankle axis, is the side to preserve.
    const Pcmf::Vector3 authoredKnee{MakeInput(hip, hip, thigh).AuthoredKnee};
    const Pcmf::Vector3 side{
        Pcmf::Normalize(Pcmf::Subtract(authoredKnee, Pcmf::Scale(direction, Pcmf::Dot(authoredKnee, direction))))};
    const float fullReach{(ThighLength + ShinLength) * 0.985F};

    Pcmf::LegIkResult previous{};
    bool started{false};
    for (std::uint32_t step{0U}; step < 200U; ++step)
    {
        const float reach{0.55F + ((fullReach - 0.55F) * static_cast<float>(step) / 199.0F)};
        const Pcmf::LegIkInput input{MakeInput(hip, Pcmf::Add(hip, Pcmf::Scale(direction, reach)), thigh)};
        Pcmf::LegIkResult result{};
        ASSERT_TRUE(Pcmf::SolveLegIk(input, result));
        EXPECT_LT(HingeError(input, result), 1.0e-3F);
        // The knee stays on the authored side all the way to the reach clamp.
        EXPECT_GT(Pcmf::Dot(Pcmf::Subtract(result.Knee, hip), side), 0.0F) << "step " << step;
        if (started)
        {
            // No frame may move the knee more than 2 cm.
            EXPECT_LT(Pcmf::Length(Pcmf::Subtract(result.Knee, previous.Knee)), 0.02F) << "step " << step;
        }
        previous = result;
        started = true;
    }
}

TEST(LegIk, UnreachableTargetIsClampedToTheLegReach)
{
    const Pcmf::Quaternion thigh{ThighRotation(0.1F, 0.0F)};
    const Pcmf::Vector3 hip{0.0F, 0.0F, 0.9F};
    const Pcmf::Vector3 farTarget{0.0F, 0.0F, -0.5F};
    const Pcmf::LegIkInput input{MakeInput(hip, farTarget, thigh)};

    Pcmf::LegIkResult result{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, result));
    const float maximumReach{(ThighLength + ShinLength) * input.ReachScale};
    EXPECT_NEAR(Pcmf::Length(Pcmf::Subtract(result.Ankle, hip)), maximumReach, 1.0e-4F);
    EXPECT_GT(result.ClampAmount, 0.4F);
    EXPECT_NEAR(Pcmf::Length(Pcmf::Subtract(result.Knee, hip)), ThighLength, 1.0e-4F);
    EXPECT_NEAR(Pcmf::Length(Pcmf::Subtract(result.Ankle, result.Knee)), ShinLength, 1.0e-4F);
}

TEST(LegIk, DegeneratePoleKeepsTheSideLock)
{
    // The target is straight down, so the authored pole is parallel to the hip-ankle line and
    // carries no side. The side lock is the previous drawn knee: the solve must keep it.
    Pcmf::LegIkInput input{};
    input.Hip = Pcmf::Vector3{0.0F, 0.0F, 0.9F};
    input.AnkleTarget = Pcmf::Vector3{0.0F, 0.0F, 0.1F};
    input.HingeAxis = Pcmf::Vector3{0.0F, 1.0F, 0.0F};
    input.AuthoredKnee = Pcmf::Vector3{0.0F, 0.0F, -ThighLength};
    input.Pole = Pcmf::Vector3{0.0F, 0.0F, -1.0F};
    input.SideLock = Pcmf::Vector3{1.0F, 0.0F, 0.6F};
    input.ThighLength = ThighLength;
    input.ShinLength = ShinLength;
    input.ReachScale = 0.985F;

    Pcmf::LegIkResult result{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, result));
    EXPECT_GT(result.Knee.X, 0.10F) << "the degenerate pole lost the previous knee side";
}

TEST(LegIk, AuthoredPoleWinsWhenItAgreesWithTheSideLock)
{
    // The authored knee is clearly forward and the previous side agrees on that hemisphere, so
    // the plane must follow the authored pole, not freeze on the previous side. Freezing was the
    // bug: the side slowly walked backwards as the hip passed over a planted foot.
    Pcmf::LegIkInput input{};
    input.Hip = Pcmf::Vector3{0.0F, 0.0F, 0.9F};
    input.AnkleTarget = Pcmf::Vector3{0.0F, 0.0F, 0.1F};
    input.HingeAxis = Pcmf::Vector3{0.0F, 1.0F, 0.0F};
    input.AuthoredKnee = Pcmf::Vector3{0.20F, 0.0F, -0.40F};
    input.Pole = Pcmf::Vector3{1.0F, 0.0F, 0.0F};
    input.SideLock = Pcmf::Vector3{0.20F, 0.20F, 0.0F};
    input.ThighLength = ThighLength;
    input.ShinLength = ShinLength;
    input.ReachScale = 0.985F;

    Pcmf::LegIkResult result{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, result));
    EXPECT_GT(result.Knee.X, 0.10F);
    EXPECT_LT(std::fabs(result.Knee.Y), 0.02F) << "the side lock overrode the authored pole";
}

TEST(LegIk, CrossedPoleKeepsThePreviousSide)
{
    // The authored pole is clearly on the other side of the line from the previous side. A knee
    // cannot hyperextend to follow it, and switching in one tick would snap the joint across the
    // leg, so the previous side wins until the pole returns to it.
    Pcmf::LegIkInput input{};
    input.Hip = Pcmf::Vector3{0.0F, 0.0F, 0.9F};
    input.AnkleTarget = Pcmf::Vector3{0.0F, 0.0F, 0.1F};
    input.HingeAxis = Pcmf::Vector3{0.0F, 1.0F, 0.0F};
    input.AuthoredKnee = Pcmf::Vector3{-0.20F, 0.0F, -0.40F};
    input.Pole = Pcmf::Vector3{-1.0F, 0.0F, 0.0F};
    input.SideLock = Pcmf::Vector3{1.0F, 0.0F, 0.0F};
    input.ThighLength = ThighLength;
    input.ShinLength = ShinLength;
    input.ReachScale = 0.985F;

    Pcmf::LegIkResult result{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, result));
    EXPECT_GT(result.Knee.X, 0.10F) << "a crossed pole flipped the knee across the leg";
}

TEST(LegIk, DegenerateHintsUseTheForwardFallback)
{
    // Neither the authored knee nor the previous side carries a plane, and the thigh lateral
    // axis points so that the analytic cross product picks the back. The caller's forward
    // fallback must keep the knee folding forward.
    Pcmf::LegIkInput input{};
    input.Hip = Pcmf::Vector3{0.0F, 0.0F, 0.9F};
    input.AnkleTarget = Pcmf::Vector3{0.0F, 0.0F, 0.1F};
    input.HingeAxis = Pcmf::Vector3{0.0F, -1.0F, 0.0F};
    input.AuthoredKnee = Pcmf::Vector3{0.0F, 0.0F, -ThighLength};
    input.Pole = Pcmf::Vector3{0.0F, 0.0F, -1.0F};
    input.FallbackSide = Pcmf::Vector3{1.0F, 0.0F, 0.0F};
    input.ThighLength = ThighLength;
    input.ShinLength = ShinLength;
    input.ReachScale = 0.985F;

    Pcmf::LegIkResult result{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, result));
    EXPECT_GT(result.Knee.X, 0.10F) << "the degenerate plane fell back to the wrong side";
}

TEST(LegIk, SmallPoleOffsetsAreNoise)
{
    // A two millimetre authored offset is below the noise floor of a nearly straight leg. It must
    // not choose the plane; the previous side is the stable fact.
    Pcmf::LegIkInput input{};
    input.Hip = Pcmf::Vector3{0.0F, 0.0F, 0.9F};
    input.AnkleTarget = Pcmf::Vector3{0.0F, 0.0F, 0.1F};
    input.HingeAxis = Pcmf::Vector3{0.0F, -1.0F, 0.0F};
    input.AuthoredKnee = Pcmf::Vector3{0.002F, 0.0F, -ThighLength};
    input.Pole = Pcmf::Vector3{-0.002F, 0.0F, -1.0F};
    input.SideLock = Pcmf::Vector3{0.20F, 0.0F, 0.0F};
    input.ThighLength = ThighLength;
    input.ShinLength = ShinLength;
    input.ReachScale = 0.985F;

    Pcmf::LegIkResult result{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, result));
    EXPECT_GT(result.Knee.X, 0.10F) << "a two millimetre pole offset chose the knee side";
}

TEST(LegIk, PlaneStepLimitKeepsTheKneeContinuous)
{
    // A weak authored pole near full extension points sixty degrees away from the previous
    // drawn side. Without a budget that is a 0.2 m knee step in one frame; with one, the knee
    // turns toward the data at the caller's angular rate instead of snapping across the leg.
    Pcmf::LegIkInput input{};
    input.Hip = Pcmf::Vector3{0.0F, 0.0F, 0.9F};
    input.AnkleTarget = Pcmf::Vector3{0.0F, 0.0F, 0.1F};
    input.HingeAxis = Pcmf::Vector3{0.0F, 1.0F, 0.0F};
    input.ThighLength = ThighLength;
    input.ShinLength = ShinLength;
    input.ReachScale = 0.985F;
    input.Pole = Pcmf::Vector3{0.20F, 0.0F, 0.0F};

    Pcmf::LegIkResult previous{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, previous));
    const Pcmf::Vector3 axis{Pcmf::Normalize(Pcmf::Subtract(input.AnkleTarget, input.Hip))};
    Pcmf::Vector3 previousSide{Pcmf::Subtract(previous.Knee, input.Hip)};
    previousSide = Pcmf::Subtract(previousSide, Pcmf::Scale(axis, Pcmf::Dot(previousSide, axis)));
    previousSide = Pcmf::Normalize(previousSide);

    constexpr float WeakAngle{1.04719755F};
    input.Pole = Pcmf::Vector3{0.025F * std::cos(WeakAngle), 0.025F * std::sin(WeakAngle), 0.0F};
    input.SideLock = previousSide;
    input.MaxPlaneStepRadians = 0.167F;
    Pcmf::LegIkResult limited{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, limited));
    Pcmf::Vector3 limitedSide{Pcmf::Subtract(limited.Knee, input.Hip)};
    limitedSide = Pcmf::Subtract(limitedSide, Pcmf::Scale(axis, Pcmf::Dot(limitedSide, axis)));
    limitedSide = Pcmf::Normalize(limitedSide);
    EXPECT_GT(Pcmf::Dot(limitedSide, previousSide), std::cos(0.20F));
    EXPECT_LT(Pcmf::Length(Pcmf::Subtract(limited.Knee, previous.Knee)), 0.05F);

    // The budget is a rate, not a lock: feeding the drawn side back converges to the data.
    for (std::uint32_t step{0U}; step < 40U; ++step)
    {
        input.SideLock = limitedSide;
        ASSERT_TRUE(Pcmf::SolveLegIk(input, limited));
        limitedSide = Pcmf::Subtract(limited.Knee, input.Hip);
        limitedSide = Pcmf::Subtract(limitedSide, Pcmf::Scale(axis, Pcmf::Dot(limitedSide, axis)));
        limitedSide = Pcmf::Normalize(limitedSide);
    }
    const Pcmf::Vector3 poleDir{Pcmf::Normalize(input.Pole)};
    EXPECT_GT(Pcmf::Dot(limitedSide, poleDir), 0.99F);
}

TEST(LegIk, PlaneStepLimitNeverCrossesTheLeg)
{
    Pcmf::LegIkInput input{};
    input.Hip = Pcmf::Vector3{0.0F, 0.0F, 0.9F};
    input.AnkleTarget = Pcmf::Vector3{0.0F, 0.0F, 0.1F};
    input.HingeAxis = Pcmf::Vector3{0.0F, 1.0F, 0.0F};
    input.ThighLength = ThighLength;
    input.ShinLength = ShinLength;
    input.ReachScale = 0.985F;
    input.Pole = Pcmf::Vector3{-1.0F, 0.0F, 0.0F};
    input.SideLock = Pcmf::Vector3{1.0F, 0.0F, 0.0F};
    input.MaxPlaneStepRadians = 0.500F;

    Pcmf::LegIkResult result{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, result));
    EXPECT_GT(result.Knee.X, 0.10F) << "a crossed pole flipped the knee through the leg";
}

TEST(LegIk, KneeHingeCarriesThePlaneWhenThePoleIsDegenerate)
{
    // The pole has no length and the hip's lateral axis points the wrong way. The knee joint's
    // own hinge is the pose fact that still defines the plane, so the knee must stay forward.
    Pcmf::LegIkInput input{};
    input.Hip = Pcmf::Vector3{0.0F, 0.0F, 0.9F};
    input.AnkleTarget = Pcmf::Vector3{0.0F, 0.0F, 0.1F};
    input.HingeAxis = Pcmf::Vector3{0.0F, -1.0F, 0.0F};
    input.KneeHinge = Pcmf::Vector3{0.0F, 1.0F, 0.0F};
    input.ThighLength = ThighLength;
    input.ShinLength = ShinLength;
    input.ReachScale = 0.985F;

    Pcmf::LegIkResult result{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, result));
    EXPECT_GT(result.Knee.X, 0.10F) << "the knee hinge lost the authored bend plane";
}

TEST(LegIk, SideLockIsAnOffsetNotThePreviousKneePosition)
{
    // Two ticks of a planted stance with a degenerate authored pole. The hip has moved past the
    // previous knee. The previous side *offset* still points forward; the previous knee *position*
    // relative to the new hip points backwards and would fold the knee.
    const Pcmf::Vector3 axis{0.0F, 0.0F, -1.0F};
    const Pcmf::Vector3 hip0{0.0F, 0.0F, 0.9F};
    const Pcmf::Vector3 hip1{0.35F, 0.0F, 0.9F};
    const Pcmf::Vector3 forwardPole{0.20F, 0.0F, 0.0F};
    Pcmf::LegIkInput input{};
    input.Hip = hip0;
    input.AnkleTarget = Pcmf::Vector3{0.0F, 0.0F, 0.1F};
    input.HingeAxis = Pcmf::Vector3{0.0F, 1.0F, 0.0F};
    input.AuthoredKnee = Pcmf::Vector3{0.20F, 0.0F, -0.40F};
    input.Pole = forwardPole;
    input.ThighLength = ThighLength;
    input.ShinLength = ShinLength;
    input.ReachScale = 0.985F;
    Pcmf::LegIkResult first{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, first));
    const Pcmf::Vector3 firstSide{Pcmf::Subtract(Pcmf::Subtract(first.Knee, hip0),
                                                 Pcmf::Scale(axis, Pcmf::Dot(Pcmf::Subtract(first.Knee, hip0), axis)))};
    ASSERT_GT(firstSide.X, 0.05F);

    input.Hip = hip1;
    input.AnkleTarget = Pcmf::Vector3{0.35F, 0.0F, 0.1F};
    input.Pole = Pcmf::Vector3{0.0F, 0.0F, -1.0F};
    input.SideLock = firstSide;
    Pcmf::LegIkResult offsetResult{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, offsetResult));
    EXPECT_GT(offsetResult.Knee.X, hip1.X + 0.05F) << "the stored side offset was treated as a position";

    input.SideLock = Pcmf::Subtract(first.Knee, hip1);
    Pcmf::LegIkResult positionResult{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, positionResult));
    EXPECT_LT(positionResult.Knee.X, hip1.X) << "the previous knee position should demonstrate the trap";
}

TEST(LegIk, SolveIsDeterministic)
{
    const Pcmf::Quaternion thigh{ThighRotation(-0.25F, 0.18F)};
    const Pcmf::Vector3 hip{2.0F, 0.5F, 1.1F};
    const Pcmf::LegIkInput input{MakeInput(hip, Pcmf::Add(hip, Pcmf::Vector3{-0.2F, 0.05F, -0.78F}), thigh)};
    Pcmf::LegIkResult first{};
    Pcmf::LegIkResult second{};
    ASSERT_TRUE(Pcmf::SolveLegIk(input, first));
    ASSERT_TRUE(Pcmf::SolveLegIk(input, second));
    EXPECT_EQ(std::memcmp(&first, &second, sizeof(Pcmf::LegIkResult)), 0);
}
