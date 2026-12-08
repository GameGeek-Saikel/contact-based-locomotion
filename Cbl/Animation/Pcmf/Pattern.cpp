// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Pattern.cpp
 * @brief Pattern selection, compatibility fallback, hysteresis, and contact windows.
 */

#include <Cbl/Animation/Pcmf/Pattern.h>

#include <algorithm>
#include <cmath>

namespace Cbl::Pcmf
{
    namespace
    {
        constexpr float Pi{3.14159265358979323846F};

        constexpr std::uint32_t RegimeCount{7U};

        constexpr std::uint32_t DirectionCount{6U};

        constexpr std::uint32_t TerrainCount{3U};

        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        [[nodiscard]] float Fractional(float InValue) noexcept
        {
            return InValue - std::floor(InValue);
        }

        [[nodiscard]] float WrapPi(float InRadians) noexcept
        {
            float wrapped{InRadians};
            while (wrapped > Pi)
            {
                wrapped -= 2.0F * Pi;
            }
            while (wrapped < -Pi)
            {
                wrapped += 2.0F * Pi;
            }
            return wrapped;
        }

        [[nodiscard]] bool IsGaitDirection(Coupling::GaitDirection InDirection) noexcept
        {
            return (InDirection == Coupling::GaitDirection::Forward) ||
                   (InDirection == Coupling::GaitDirection::Back) ||
                   (InDirection == Coupling::GaitDirection::StrafeLeft) ||
                   (InDirection == Coupling::GaitDirection::StrafeRight);
        }

        /** Terrain candidates in fallback order: the requested class first. */
        [[nodiscard]] std::uint32_t BuildTerrainOrder(Coupling::TerrainClass InTerrain,
                                                      Coupling::TerrainClass (&OutOrder)[TerrainCount]) noexcept
        {
            OutOrder[0] = InTerrain;
            switch (InTerrain)
            {
                case Coupling::TerrainClass::Flat:
                    OutOrder[1] = Coupling::TerrainClass::Slope;
                    OutOrder[2] = Coupling::TerrainClass::Stair;
                    break;
                case Coupling::TerrainClass::Slope:
                    OutOrder[1] = Coupling::TerrainClass::Flat;
                    OutOrder[2] = Coupling::TerrainClass::Stair;
                    break;
                case Coupling::TerrainClass::Stair:
                default:
                    // Keep the requested stair class, then prefer flat over slope so a
                    // disallowed stair tuple degrades toward ground level first.
                    OutOrder[1] = Coupling::TerrainClass::Flat;
                    OutOrder[2] = Coupling::TerrainClass::Slope;
                    break;
            }
            return TerrainCount;
        }

        [[nodiscard]] std::uint32_t BuildDirectionOrder(Coupling::GaitDirection InDirection,
                                                        Coupling::GaitDirection (&OutOrder)[DirectionCount]) noexcept
        {
            constexpr Coupling::GaitDirection preference[DirectionCount]{Coupling::GaitDirection::Forward,
                                                                         Coupling::GaitDirection::Back,
                                                                         Coupling::GaitDirection::StrafeLeft,
                                                                         Coupling::GaitDirection::StrafeRight,
                                                                         Coupling::GaitDirection::AimLeft,
                                                                         Coupling::GaitDirection::AimRight};
            std::uint32_t count{0U};
            OutOrder[count] = InDirection;
            ++count;
            for (const Coupling::GaitDirection candidate : preference)
            {
                if (candidate == InDirection)
                {
                    continue;
                }
                OutOrder[count] = candidate;
                ++count;
            }
            return count;
        }

        [[nodiscard]] std::uint32_t BuildRegimeOrder(Coupling::ContactRegime InRegime,
                                                     Coupling::ContactRegime (&OutOrder)[RegimeCount]) noexcept
        {
            constexpr Coupling::ContactRegime preference[RegimeCount]{Coupling::ContactRegime::Walk,
                                                                      Coupling::ContactRegime::Stop,
                                                                      Coupling::ContactRegime::Jog,
                                                                      Coupling::ContactRegime::Run,
                                                                      Coupling::ContactRegime::Turn,
                                                                      Coupling::ContactRegime::Flight,
                                                                      Coupling::ContactRegime::Land};
            std::uint32_t count{0U};
            OutOrder[count] = InRegime;
            ++count;
            for (const Coupling::ContactRegime candidate : preference)
            {
                if (candidate == InRegime)
                {
                    continue;
                }
                OutOrder[count] = candidate;
                ++count;
            }
            return count;
        }
    }  // namespace

    bool PatternSelection::IsSupport(std::uint32_t InLimb, float InPhase) const noexcept
    {
        if (InLimb >= LimbCount)
        {
            return false;
        }
        const ContactWindow& window{Windows[InLimb]};
        if (window.Duty <= 0.0F)
        {
            return false;
        }
        const float wrapped{Fractional(InPhase - window.Start)};
        return wrapped < window.Duty;
    }

    std::uint32_t PatternSelection::SupportMask(float InPhase) const noexcept
    {
        std::uint32_t mask{0U};
        for (std::uint32_t limb{0U}; limb < LimbCount; ++limb)
        {
            if (IsSupport(limb, InPhase))
            {
                mask |= (1U << limb);
            }
        }
        return mask;
    }

    float PatternSelection::SwingProgress(std::uint32_t InLimb, float InPhase) const noexcept
    {
        if ((InLimb >= LimbCount) || IsSupport(InLimb, InPhase))
        {
            return 0.0F;
        }
        const ContactWindow& window{Windows[InLimb]};
        const float swingDuration{1.0F - window.Duty};
        if (swingDuration <= 1.0e-4F)
        {
            return 0.0F;
        }
        const float start{window.Start + window.Duty};
        return Clamp(Fractional(InPhase - start) / swingDuration, 0.0F, 1.0F);
    }

    ContactWindow PatternSelection::GetWindow(std::uint32_t InLimb) const noexcept
    {
        if (InLimb >= LimbCount)
        {
            return ContactWindow{0.0F, 0.0F, 0.0F};
        }
        return Windows[InLimb];
    }

    bool PatternSelector::IsCompatible(Coupling::ContactRegime InRegime,
                                       Coupling::GaitDirection InDirection,
                                       Coupling::TerrainClass InTerrain) noexcept
    {
        switch (InRegime)
        {
            case Coupling::ContactRegime::Walk:
            case Coupling::ContactRegime::Jog:
            case Coupling::ContactRegime::Run:
            case Coupling::ContactRegime::Stop:
                return IsGaitDirection(InDirection) &&
                       ((InTerrain == Coupling::TerrainClass::Flat) || (InTerrain == Coupling::TerrainClass::Slope) ||
                        (InTerrain == Coupling::TerrainClass::Stair));
            case Coupling::ContactRegime::Turn:
                return ((InDirection == Coupling::GaitDirection::Forward) ||
                        (InDirection == Coupling::GaitDirection::AimLeft) ||
                        (InDirection == Coupling::GaitDirection::AimRight)) &&
                       ((InTerrain == Coupling::TerrainClass::Flat) || (InTerrain == Coupling::TerrainClass::Slope));
            case Coupling::ContactRegime::Flight:
            case Coupling::ContactRegime::Land:
                return (InDirection == Coupling::GaitDirection::Forward) && (InTerrain == Coupling::TerrainClass::Flat);
            default:
                return false;
        }
    }

    std::uint32_t PatternSelector::MakePatternId(Coupling::ContactRegime InRegime,
                                                 Coupling::GaitDirection InDirection,
                                                 Coupling::TerrainClass InTerrain) noexcept
    {
        const std::uint32_t regime{static_cast<std::uint32_t>(InRegime)};
        const std::uint32_t direction{static_cast<std::uint32_t>(InDirection)};
        const std::uint32_t terrain{static_cast<std::uint32_t>(InTerrain)};
        return 1U + (((regime * DirectionCount) + direction) * TerrainCount) + terrain;
    }

    void PatternSelector::BuildWindows(Coupling::ContactRegime InRegime,
                                       Coupling::GaitDirection InDirection,
                                       Coupling::TerrainClass InTerrain,
                                       std::uint32_t InLimbCount,
                                       PatternSelection& OutSelection) noexcept
    {
        OutSelection.Regime = InRegime;
        OutSelection.Direction = InDirection;
        OutSelection.Terrain = InTerrain;
        OutSelection.LimbCount = std::clamp(InLimbCount, 1U, Coupling::MaxMotionLimbs);

        float duty{0.62F};
        float stride{1.4F};
        float clearance{0.10F};
        switch (InRegime)
        {
            case Coupling::ContactRegime::Walk:
                duty = 0.62F;
                stride = 1.4F;
                clearance = 0.10F;
                break;
            case Coupling::ContactRegime::Jog:
                duty = 0.55F;
                stride = 2.2F;
                clearance = 0.14F;
                break;
            case Coupling::ContactRegime::Run:
                duty = 0.42F;
                stride = 2.8F;
                clearance = 0.18F;
                break;
            case Coupling::ContactRegime::Stop:
                duty = 1.0F;
                stride = 1.0F;
                clearance = 0.04F;
                break;
            case Coupling::ContactRegime::Turn:
                duty = 0.90F;
                stride = 1.2F;
                clearance = 0.06F;
                break;
            case Coupling::ContactRegime::Flight:
                duty = 0.0F;
                stride = 2.8F;
                clearance = 0.20F;
                break;
            case Coupling::ContactRegime::Land:
                duty = 0.90F;
                stride = 1.4F;
                clearance = 0.12F;
                break;
            default:
                break;
        }
        if (InDirection == Coupling::GaitDirection::Back)
        {
            stride *= 0.90F;
        }
        else if ((InDirection == Coupling::GaitDirection::StrafeLeft) ||
                 (InDirection == Coupling::GaitDirection::StrafeRight))
        {
            stride *= 0.80F;
        }
        if (InTerrain == Coupling::TerrainClass::Slope)
        {
            stride *= 0.85F;
        }
        else if (InTerrain == Coupling::TerrainClass::Stair)
        {
            stride *= 0.75F;
            clearance += 0.04F;
        }
        OutSelection.Duty = duty;
        OutSelection.Stride = stride;
        OutSelection.SwingClearance = clearance;
        for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
        {
            const float offset{(OutSelection.LimbCount > 1U)
                                   ? (static_cast<float>(limb) / static_cast<float>(OutSelection.LimbCount))
                                   : 0.0F};
            OutSelection.PhaseOffsets[limb] = offset;
            OutSelection.Windows[limb].Start = offset;
            OutSelection.Windows[limb].End = offset + duty;
            OutSelection.Windows[limb].Duty = duty;
        }
    }

    std::uint32_t PatternSelector::ResolveLadderState(const BindingView& InBinding,
                                                      std::uint32_t InLadderStateId) noexcept
    {
        if (IsBindingEmpty(InBinding) || (InLadderStateId == 0U))
        {
            return 0xFFFFFFFFU;
        }
        const std::uint32_t stateCount{std::min(InBinding.StateCount, MaxBindingStates)};
        if (InLadderStateId > stateCount)
        {
            return 0xFFFFFFFFU;
        }
        const std::uint32_t index{InLadderStateId - 1U};
        return (InBinding.States[index].StateId == index) ? index : 0xFFFFFFFFU;
    }

    void PatternSelector::ApplyBinding(const BindingView& InBinding,
                                       std::uint32_t InBindingState,
                                       PatternSelection& InOutSelection) noexcept
    {
        if (IsBindingEmpty(InBinding))
        {
            return;
        }
        const std::uint32_t regime{static_cast<std::uint32_t>(InOutSelection.Regime)};
        std::uint32_t stateId{0xFFFFFFFFU};
        if ((InBindingState < MaxBindingStates) && (InBinding.States[InBindingState].RegimeId == regime))
        {
            stateId = InBindingState;
        }
        else
        {
            stateId = FindBindingStateByRegime(InBinding, regime);
        }
        if (stateId >= MaxBindingStates)
        {
            return;
        }
        const BindingState& state{InBinding.States[stateId]};
        // The binding stride is authoritative; the built-in pattern table and the direction
        // and terrain multipliers are the no-binding fallback only.
        InOutSelection.Stride = state.StrideM;
        InOutSelection.CadenceMaxHz = state.CadenceMaxHz;
        InOutSelection.StanceWindowS = state.StanceWindowS;
        InOutSelection.BindingStateId = stateId;
        InOutSelection.BindingStateValid = 1U;
    }

    void PatternSelector::Resolve(Coupling::ContactRegime InRegime,
                                  Coupling::GaitDirection InDirection,
                                  Coupling::TerrainClass InTerrain,
                                  PatternSelection& OutSelection) noexcept
    {
        OutSelection = PatternSelection{};
        Coupling::TerrainClass terrainOrder[TerrainCount]{};
        const std::uint32_t terrainCount{BuildTerrainOrder(InTerrain, terrainOrder)};
        Coupling::GaitDirection directionOrder[DirectionCount]{};
        const std::uint32_t directionCount{BuildDirectionOrder(InDirection, directionOrder)};
        Coupling::ContactRegime regimeOrder[RegimeCount]{};
        const std::uint32_t regimeCount{BuildRegimeOrder(InRegime, regimeOrder)};

        const auto select = [&OutSelection](Coupling::ContactRegime InSelectedRegime,
                                            Coupling::GaitDirection InSelectedDirection,
                                            Coupling::TerrainClass InSelectedTerrain,
                                            std::uint32_t InFlags)
        {
            OutSelection.Regime = InSelectedRegime;
            OutSelection.Direction = InSelectedDirection;
            OutSelection.Terrain = InSelectedTerrain;
            OutSelection.Flags = InFlags;
            OutSelection.PatternId = MakePatternId(InSelectedRegime, InSelectedDirection, InSelectedTerrain);
        };

        // Axis order: terrain first, so a slope walk falls back to a flat walk before it
        // falls back to a slope jog.
        for (std::uint32_t terrainIndex{0U}; terrainIndex < terrainCount; ++terrainIndex)
        {
            if (IsCompatible(InRegime, InDirection, terrainOrder[terrainIndex]))
            {
                const std::uint32_t flags{(terrainIndex == 0U)
                                              ? static_cast<std::uint32_t>(PatternFlag::None)
                                              : static_cast<std::uint32_t>(PatternFlag::FallbackTerrain)};
                select(InRegime, InDirection, terrainOrder[terrainIndex], flags);
                BuildWindows(OutSelection.Regime, OutSelection.Direction, OutSelection.Terrain, 2U, OutSelection);
                OutSelection.PatternId =
                    MakePatternId(OutSelection.Regime, OutSelection.Direction, OutSelection.Terrain);
                return;
            }
        }
        for (std::uint32_t directionIndex{0U}; directionIndex < directionCount; ++directionIndex)
        {
            for (std::uint32_t terrainIndex{0U}; terrainIndex < terrainCount; ++terrainIndex)
            {
                if (IsCompatible(InRegime, directionOrder[directionIndex], terrainOrder[terrainIndex]))
                {
                    std::uint32_t flags{static_cast<std::uint32_t>(PatternFlag::FallbackDirection)};
                    if (terrainIndex != 0U)
                    {
                        flags |= static_cast<std::uint32_t>(PatternFlag::FallbackTerrain);
                    }
                    select(InRegime, directionOrder[directionIndex], terrainOrder[terrainIndex], flags);
                    BuildWindows(OutSelection.Regime, OutSelection.Direction, OutSelection.Terrain, 2U, OutSelection);
                    OutSelection.PatternId =
                        MakePatternId(OutSelection.Regime, OutSelection.Direction, OutSelection.Terrain);
                    return;
                }
            }
        }
        for (std::uint32_t regimeIndex{0U}; regimeIndex < regimeCount; ++regimeIndex)
        {
            for (std::uint32_t directionIndex{0U}; directionIndex < directionCount; ++directionIndex)
            {
                for (std::uint32_t terrainIndex{0U}; terrainIndex < terrainCount; ++terrainIndex)
                {
                    if (IsCompatible(
                            regimeOrder[regimeIndex], directionOrder[directionIndex], terrainOrder[terrainIndex]))
                    {
                        std::uint32_t flags{static_cast<std::uint32_t>(PatternFlag::FallbackRegime)};
                        if (directionIndex != 0U)
                        {
                            flags |= static_cast<std::uint32_t>(PatternFlag::FallbackDirection);
                        }
                        if (terrainIndex != 0U)
                        {
                            flags |= static_cast<std::uint32_t>(PatternFlag::FallbackTerrain);
                        }
                        select(regimeOrder[regimeIndex],
                               directionOrder[directionIndex],
                               terrainOrder[terrainIndex],
                               flags);
                        BuildWindows(
                            OutSelection.Regime, OutSelection.Direction, OutSelection.Terrain, 2U, OutSelection);
                        OutSelection.PatternId =
                            MakePatternId(OutSelection.Regime, OutSelection.Direction, OutSelection.Terrain);
                        return;
                    }
                }
            }
        }
        select(Coupling::ContactRegime::Walk,
               Coupling::GaitDirection::Forward,
               Coupling::TerrainClass::Flat,
               static_cast<std::uint32_t>(PatternFlag::Incompatible));
        BuildWindows(OutSelection.Regime, OutSelection.Direction, OutSelection.Terrain, 2U, OutSelection);
        OutSelection.PatternId = MakePatternId(OutSelection.Regime, OutSelection.Direction, OutSelection.Terrain);
    }

    void PatternSelector::Reset() noexcept
    {
        State_ = PatternState{};
    }

    const PatternState& PatternSelector::GetState() const noexcept
    {
        return State_;
    }

    const PatternSelection& PatternSelector::GetSelection() const noexcept
    {
        return State_.Selection;
    }

    std::uint32_t PatternSelector::GetLastPatternId() const noexcept
    {
        return State_.LastPatternId;
    }

    void PatternSelector::UpdateAxis(PatternAxisState& InOutAxis,
                                     std::uint32_t InCandidate,
                                     std::uint32_t InThreshold,
                                     bool InBootstrap) noexcept
    {
        if ((InOutAxis.Initialized == 0U) || InBootstrap)
        {
            InOutAxis.Selected = InCandidate;
            InOutAxis.Pending = InCandidate;
            InOutAxis.Counter = 0U;
            InOutAxis.Initialized = 1U;
            return;
        }
        if (InCandidate == InOutAxis.Selected)
        {
            InOutAxis.Pending = InCandidate;
            InOutAxis.Counter = 0U;
            return;
        }
        if (InCandidate != InOutAxis.Pending)
        {
            InOutAxis.Pending = InCandidate;
            InOutAxis.Counter = 1U;
        }
        else
        {
            ++InOutAxis.Counter;
        }
        const std::uint32_t threshold{std::max(InThreshold, 1U)};
        if (InOutAxis.Counter >= threshold)
        {
            InOutAxis.Selected = InCandidate;
            InOutAxis.Counter = 0U;
        }
    }

    Coupling::ContactRegime PatternSelector::SelectRegime(const Coupling::MotionQuery& InQuery,
                                                          float InAimOffset,
                                                          const PatternSettings& InSettings) noexcept
    {
        const float velocityX{static_cast<float>(InQuery.BodyVelocity.X) / 65536.0F};
        const float velocityY{static_cast<float>(InQuery.BodyVelocity.Y) / 65536.0F};
        const float speed{std::sqrt((velocityX * velocityX) + (velocityY * velocityY))};
        const float yawRate{static_cast<float>(InQuery.BodyYawRate) / 65536.0F};

        if (speed < InSettings.StopSpeed)
        {
            if ((std::abs(yawRate) >= InSettings.TurnYawRate) || (std::abs(InAimOffset) >= InSettings.AimTurnAngle))
            {
                return Coupling::ContactRegime::Turn;
            }
            return Coupling::ContactRegime::Stop;
        }
        if (speed < InSettings.WalkSpeed)
        {
            if ((std::abs(yawRate) >= InSettings.TurnYawRate) && (speed < 0.6F))
            {
                return Coupling::ContactRegime::Turn;
            }
            return Coupling::ContactRegime::Walk;
        }
        if (speed < InSettings.JogSpeed)
        {
            return Coupling::ContactRegime::Jog;
        }
        return Coupling::ContactRegime::Run;
    }

    Coupling::GaitDirection PatternSelector::SelectDirection(const Coupling::MotionQuery& InQuery,
                                                             float InAimOffset,
                                                             const PatternSettings& InSettings) noexcept
    {
        const float velocityX{static_cast<float>(InQuery.BodyVelocity.X) / 65536.0F};
        const float velocityY{static_cast<float>(InQuery.BodyVelocity.Y) / 65536.0F};
        const float speed{std::sqrt((velocityX * velocityX) + (velocityY * velocityY))};
        float facingX{static_cast<float>(InQuery.BodyFacing.X) / 32767.0F};
        float facingY{static_cast<float>(InQuery.BodyFacing.Y) / 32767.0F};
        const float facingLength{std::sqrt((facingX * facingX) + (facingY * facingY))};
        if (facingLength <= 1.0e-4F)
        {
            facingX = 0.0F;
            facingY = 1.0F;
        }
        else
        {
            facingX /= facingLength;
            facingY /= facingLength;
        }
        // Direction selection must be able to start a lateral walk from rest. Body velocity is
        // feedback, not intent: at rest it is zero, so a strafe input would select Forward and
        // never create the lateral velocity that would change the choice. Use the query intent
        // while the body is nearly stationary, then hand back to the measured velocity.
        const float intentMagnitude{static_cast<float>(InQuery.IntentMagnitude) / 32768.0F};
        float directionX{velocityX};
        float directionY{velocityY};
        const bool intentDrives{(speed < 0.15F) && (intentMagnitude > 0.10F)};
        if (intentDrives)
        {
            directionX = static_cast<float>(InQuery.IntentDirection.X) / 32767.0F;
            directionY = static_cast<float>(InQuery.IntentDirection.Y) / 32767.0F;
        }
        const float forward{(directionX * facingX) + (directionY * facingY)};
        // The clip tags use the source's lateral convention: the left family (Walk_L, Jog_Left)
        // travels +Y here and is tagged StrafeLeft. Keep the sign aligned with the clip table in
        // Demo/Animation/MotionAdapter.cpp; flipping it selects the opposite clip.
        const float lateral{(directionX * facingY) - (directionY * facingX)};

        if ((speed < 0.15F) && !intentDrives)
        {
            if (InAimOffset >= (InSettings.AimTurnAngle * 0.8F))
            {
                return Coupling::GaitDirection::AimLeft;
            }
            if (InAimOffset <= (-InSettings.AimTurnAngle * 0.8F))
            {
                return Coupling::GaitDirection::AimRight;
            }
            return Coupling::GaitDirection::Forward;
        }
        if ((std::abs(lateral) > (std::abs(forward) * 1.1F)) && (std::abs(lateral) > 0.15F))
        {
            return (lateral > 0.0F) ? Coupling::GaitDirection::StrafeRight : Coupling::GaitDirection::StrafeLeft;
        }
        return (forward >= 0.0F) ? Coupling::GaitDirection::Forward : Coupling::GaitDirection::Back;
    }

    Coupling::TerrainClass PatternSelector::SelectTerrain(const Coupling::MotionQuery& InQuery,
                                                          float& OutTilt,
                                                          float& OutStepHeight,
                                                          const PatternSettings& InSettings) noexcept
    {
        OutTilt = 0.0F;
        OutStepHeight = 0.0F;
        float lowestHeight{0.0F};
        float highestHeight{0.0F};
        bool hasHeight{false};
        const std::uint32_t supportCount{std::min(InQuery.MotionSupportCount, Coupling::MaxMotionSupports)};
        for (std::uint32_t support{0U}; support < supportCount; ++support)
        {
            const Coupling::MotionSupport& plane{InQuery.MotionSupports[support]};
            const float normalX{static_cast<float>(plane.Normal.X) / 32767.0F};
            const float normalY{static_cast<float>(plane.Normal.Y) / 32767.0F};
            const float normalZ{static_cast<float>(plane.Normal.Z) / 32767.0F};
            const float normalLength{std::sqrt((normalX * normalX) + (normalY * normalY) + (normalZ * normalZ))};
            if (normalLength > 1.0e-4F)
            {
                const float tilt{std::acos(Clamp(normalZ / normalLength, -1.0F, 1.0F))};
                OutTilt = std::max(OutTilt, std::abs(tilt));
            }
            const float height{static_cast<float>(plane.Point.Z) / 4096.0F};
            if (!hasHeight)
            {
                lowestHeight = height;
                highestHeight = height;
                hasHeight = true;
            }
            else
            {
                lowestHeight = std::min(lowestHeight, height);
                highestHeight = std::max(highestHeight, height);
            }
        }
        const std::uint32_t heightCount{std::min(InQuery.EnvironmentHeightCount, Coupling::MaxEnvironmentHeights)};
        for (std::uint32_t heightIndex{0U}; heightIndex < heightCount; ++heightIndex)
        {
            const float height{static_cast<float>(InQuery.EnvironmentHeights[heightIndex]) / 4096.0F};
            if (!hasHeight)
            {
                lowestHeight = height;
                highestHeight = height;
                hasHeight = true;
            }
            else
            {
                lowestHeight = std::min(lowestHeight, height);
                highestHeight = std::max(highestHeight, height);
            }
        }
        OutStepHeight = hasHeight ? (highestHeight - lowestHeight) : 0.0F;

        if (OutStepHeight > InSettings.StairHeight)
        {
            return Coupling::TerrainClass::Stair;
        }
        if (OutTilt > InSettings.SlopeTilt)
        {
            return Coupling::TerrainClass::Slope;
        }
        return Coupling::TerrainClass::Flat;
    }

    const PatternSelection& PatternSelector::Update(const Coupling::MotionQuery& InQuery,
                                                    const PatternSettings& InSettings,
                                                    const BindingView* InBinding) noexcept
    {
        const bool bootstrap{State_.Primed == 0U};
        const float aimOffset{WrapPi(static_cast<float>(InQuery.AimYaw) / 65536.0F)};
        float tilt{0.0F};
        float stepHeight{0.0F};
        const Coupling::ContactRegime regimeCandidate{SelectRegime(InQuery, aimOffset, InSettings)};
        const Coupling::GaitDirection directionCandidate{SelectDirection(InQuery, aimOffset, InSettings)};
        const Coupling::TerrainClass terrainCandidate{SelectTerrain(InQuery, tilt, stepHeight, InSettings)};

        // The ladder state selected by the host is authoritative for the regime axis: the
        // binding maps the state to exactly one pattern regime. Without a selected state the
        // speed/yaw thresholds remain the fallback.
        std::uint32_t ladderState{0xFFFFFFFFU};
        bool ladderRegime{false};
        if (InBinding != nullptr)
        {
            ladderState = ResolveLadderState(*InBinding, InQuery.LadderStateId);
            if (ladderState < MaxBindingStates)
            {
                State_.Regime.Selected = InBinding->States[ladderState].RegimeId;
                State_.Regime.Pending = State_.Regime.Selected;
                State_.Regime.Counter = 0U;
                State_.Regime.Initialized = 1U;
                ladderRegime = true;
            }
        }
        if (!ladderRegime)
        {
            UpdateAxis(State_.Regime, static_cast<std::uint32_t>(regimeCandidate), InSettings.RegimeTicks, bootstrap);
        }
        UpdateAxis(
            State_.Direction, static_cast<std::uint32_t>(directionCandidate), InSettings.DirectionTicks, bootstrap);
        UpdateAxis(State_.Terrain, static_cast<std::uint32_t>(terrainCandidate), InSettings.TerrainTicks, bootstrap);

        PatternSelection resolved{};
        Resolve(static_cast<Coupling::ContactRegime>(State_.Regime.Selected),
                static_cast<Coupling::GaitDirection>(State_.Direction.Selected),
                static_cast<Coupling::TerrainClass>(State_.Terrain.Selected),
                resolved);
        BuildWindows(resolved.Regime,
                     resolved.Direction,
                     resolved.Terrain,
                     std::min(InQuery.LimbCount, Coupling::MaxMotionLimbs),
                     resolved);
        resolved.SupportTilt = tilt;
        resolved.StepHeight = stepHeight;
        if (InBinding != nullptr)
        {
            ApplyBinding(*InBinding, ladderState, resolved);
        }
        resolved.PatternId = MakePatternId(resolved.Regime, resolved.Direction, resolved.Terrain);
        if ((State_.LastPatternId != 0U) && (State_.LastPatternId != resolved.PatternId))
        {
            resolved.Flags |= static_cast<std::uint32_t>(PatternFlag::Changed);
        }
        State_.LastPatternId = resolved.PatternId;
        State_.Selection = resolved;
        State_.Primed = 1U;
        return State_.Selection;
    }
}  // namespace Cbl::Pcmf
