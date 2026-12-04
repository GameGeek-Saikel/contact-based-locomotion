// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Binding.h
 * @brief Rig binding view for the drive-model PCMF: gait data per ladder state and the slot channels.
 *
 * The binding is authored data. It supplies what the designer profile does not: the pattern
 * regime that presents a ladder state, the stride, the maximum cadence, the stance window,
 * the sole-point count, and the mapping from a limb slot to a limb channel and a bone. The
 * PCMF never authors these values; a host parses the binding and passes this fixed-capacity
 * view at initialization. Only runtime validity is checked here; the profile-coupled
 * feasibility checks (windup versus stance, calibration peak force, cadence headroom) belong
 * to the host loader that owns both files.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Skeleton.h>
#include <Cbl/Coupling/MotionData.h>

#include <algorithm>
#include <cstdint>

namespace Cbl::Pcmf
{
    namespace Coupling = Cbl::Kernel::Coupling;

    /** Maximum ladder states in one binding. */
    inline constexpr std::uint32_t MaxBindingStates{8U};

    /** Maximum binding sites: one row per state and limb slot. */
    inline constexpr std::uint32_t MaxBindingSites{64U};

    /** Default tick length used when a query carries no tick delta, microseconds. */
    inline constexpr std::uint32_t BindingFallbackDeltaMicroseconds{16667U};

    /** Largest accepted stride, metres; bounds the speed cap and the fixed-point payload. */
    inline constexpr float MaxBindingStrideM{100.0F};

    /** Largest accepted maximum cadence, hertz. */
    inline constexpr float MaxBindingCadenceHz{200.0F};

    /** Largest accepted stance window, seconds. */
    inline constexpr float MaxBindingStanceWindowS{60.0F};

    /** Binding validation result. */
    enum class BindingError : std::uint32_t
    {
        None = 0U,

        StateCountOutOfRange = 1U,

        SiteCountOutOfRange = 2U,

        /** State entries must be ordered and addressed by their index. */
        StateIdNotSequential = 3U,

        /** A state's site range exceeds the declared site count. */
        SiteRangeOutOfRange = 4U,

        SiteStateOutOfRange = 5U,

        /** Sites must partition the table in state order; a site names the wrong state. */
        SiteOrderInvalid = 6U,

        /** One state names the same slot twice. */
        DuplicateSlot = 7U,

        /** The pattern regime id is outside the contract enumeration. */
        RegimeOutOfRange = 8U,

        StrideNotPositive = 9U,

        CadenceNotPositive = 10U,

        StanceNotPositive = 11U,

        SolePointCountOutOfRange = 12U,

        /** A limb channel is outside the skeleton's limb count. */
        LimbChannelOutOfRange = 13U,

        /** Two slots of one state drive the same limb channel. */
        DuplicateLimbChannel = 14U,

        BoneJointOutOfRange = 15U,

        /** Two states share a regime but disagree on stride, cadence, or stance window. */
        SharedRegimeMismatch = 16U,
    };

    /** One ladder state's gait data. */
    struct BindingState
    {
        /** Ladder index; equals the entry's position in c BindingView::States. */
        std::uint32_t StateId{0U};

        /** The pattern regime that presents this state; a \c Coupling::ContactRegime value. */
        std::uint32_t RegimeId{0U};

        /** Index of this state's first row in \c BindingView::Sites. */
        std::uint32_t FirstSite{0U};

        std::uint32_t SiteCount{0U};

        /** Stride of one gait cycle, metres; authoritative for the phase rate. */
        float StrideM{0.0F};

        /** Fastest cadence the clip set can play before it reads as a slide, hertz. */
        float CadenceMaxHz{0.0F};

        /** The state's stance window, seconds; the drive-window fallback and load-check bound. */
        float StanceWindowS{0.0F};

        /** Sole points that carry this state's contact, one to \ref MaxSolePoints. */
        std::uint16_t SolePointCount{0U};

        /** Explicit padding: keeps the byte-wise table free of implicit holes. */
        std::uint16_t Reserved{0U};
    };

    static_assert(sizeof(BindingState) == 32U, "binding state must stay 32 bytes");

    /** One binding row: a limb slot of one state drives a limb channel and a bone. */
    struct BindingSite
    {
        /** Owning ladder state index. */
        std::uint16_t State{0U};

        /** Limb slot id; the profile names the same slot. */
        std::uint16_t Slot{0U};

        /** Limb channel in the PCMF and kernel, below the skeleton limb count. */
        std::uint16_t LimbChannel{0U};

        /** Bone (joint) that carries the slot presentation. */
        std::uint16_t BoneJoint{0U};

        /** Explicit padding: keeps the byte-wise table free of implicit holes. */
        std::uint32_t Reserved{0U};
    };

    static_assert(sizeof(BindingSite) == 12U, "binding site must stay 12 bytes");

    /** Fixed-capacity immutable binding view. */
    struct BindingView
    {
        /** Ladder state count; zero means no binding and keeps the prototype fallback. */
        std::uint32_t StateCount{0U};

        /** Total site rows across all states. */
        std::uint32_t SiteCount{0U};

        BindingState States[MaxBindingStates]{};

        BindingSite Sites[MaxBindingSites]{};
    };

    /** @return Whether \p InBinding is the empty no-binding fallback. */
    [[nodiscard]] constexpr bool IsBindingEmpty(const BindingView& InBinding) noexcept
    {
        return InBinding.StateCount == 0U;
    }

    /** @return The first state that presents \p InRegimeId; \c 0xFFFFFFFF when none. */
    [[nodiscard]] constexpr std::uint32_t FindBindingStateByRegime(const BindingView& InBinding,
                                                                   std::uint32_t InRegimeId) noexcept
    {
        const std::uint32_t stateCount{std::min(InBinding.StateCount, MaxBindingStates)};
        for (std::uint32_t index{0U}; index < stateCount; ++index)
        {
            if (InBinding.States[index].RegimeId == InRegimeId)
            {
                return index;
            }
        }
        return 0xFFFFFFFFU;
    }

    /** @return The site row for \p InState and \p InSlot; \c 0xFFFFFFFF when none. */
    [[nodiscard]] constexpr std::uint32_t FindBindingSite(const BindingView& InBinding,
                                                          std::uint32_t InState,
                                                          std::uint32_t InSlot) noexcept
    {
        const std::uint32_t stateCount{std::min(InBinding.StateCount, MaxBindingStates)};
        if (InState >= stateCount)
        {
            return 0xFFFFFFFFU;
        }
        const BindingState& state{InBinding.States[InState]};
        const std::uint32_t firstSite{std::min(state.FirstSite, MaxBindingSites)};
        const std::uint32_t siteCount{std::min(state.SiteCount, MaxBindingSites - firstSite)};
        for (std::uint32_t offset{0U}; offset < siteCount; ++offset)
        {
            if (InBinding.Sites[firstSite + offset].Slot == InSlot)
            {
                return firstSite + offset;
            }
        }
        return 0xFFFFFFFFU;
    }

    /**
     * @brief Convert a stance window into whole ticks.
     *
     * The result rounds up to the first tick beyond the authored window, so a window of two
     * ticks is reported as two ticks.
     *
     * @param InState Binding state that owns the stance window.
     * @param InDeltaMicroseconds Tick length from the query; zero selects the fallback step.
     * @return Stance window in ticks; zero when the binding supplies no stance window.
     */
    [[nodiscard]] constexpr std::uint32_t BindingStanceTicks(const BindingState& InState,
                                                             std::uint32_t InDeltaMicroseconds) noexcept
    {
        if (!(InState.StanceWindowS > 0.0F))
        {
            return 0U;
        }
        const std::uint32_t deltaMicroseconds{(InDeltaMicroseconds > 0U) ? InDeltaMicroseconds
                                                                         : BindingFallbackDeltaMicroseconds};
        const float microseconds{static_cast<float>(deltaMicroseconds)};
        const float rawTicks{(InState.StanceWindowS * 1000000.0F) / microseconds};
        std::uint32_t ticks{static_cast<std::uint32_t>(rawTicks)};
        if (static_cast<float>(ticks) < rawTicks)
        {
            ++ticks;
        }
        return (ticks > 0U) ? ticks : 1U;
    }

    /**
     * @brief Validate one binding view against the bound skeleton.
     *
     * Rejects capacity overflow, a non-sequential state table, a site table that does not
     * partition in state order, duplicate slots or limb channels, an out-of-range regime,
     * a non-positive stride/cadence/stance window, an out-of-range sole-point count, a limb
     * channel or bone outside the skeleton, and two states that share a regime without
     * sharing their gait data.
     *
     * @param InBinding Binding view to validate; an empty view is valid.
     * @param InLimbCount Skeleton limb count; zero skips the channel range check.
     * @param InJointCount Skeleton joint count; zero skips the bone range check.
     * @return The first error, or c BindingError::None.
     */
    [[nodiscard]] inline BindingError ValidateBindingView(const BindingView& InBinding,
                                                          std::uint32_t InLimbCount,
                                                          std::uint32_t InJointCount) noexcept
    {
        if (InBinding.StateCount > MaxBindingStates)
        {
            return BindingError::StateCountOutOfRange;
        }
        if (InBinding.SiteCount > MaxBindingSites)
        {
            return BindingError::SiteCountOutOfRange;
        }
        const std::uint32_t regimeCount{static_cast<std::uint32_t>(Coupling::ContactRegime::Land) + 1U};
        std::uint32_t nextSite{0U};
        for (std::uint32_t state{0U}; state < InBinding.StateCount; ++state)
        {
            const BindingState& entry{InBinding.States[state]};
            if (entry.StateId != state)
            {
                return BindingError::StateIdNotSequential;
            }
            if (entry.RegimeId >= regimeCount)
            {
                return BindingError::RegimeOutOfRange;
            }
            if (!(entry.StrideM > 0.0F) || (entry.StrideM > MaxBindingStrideM))
            {
                return BindingError::StrideNotPositive;
            }
            if (!(entry.CadenceMaxHz > 0.0F) || (entry.CadenceMaxHz > MaxBindingCadenceHz))
            {
                return BindingError::CadenceNotPositive;
            }
            if (!(entry.StanceWindowS > 0.0F) || (entry.StanceWindowS > MaxBindingStanceWindowS))
            {
                return BindingError::StanceNotPositive;
            }
            if ((entry.SolePointCount == 0U) || (entry.SolePointCount > MaxSolePoints))
            {
                return BindingError::SolePointCountOutOfRange;
            }
            if ((entry.FirstSite != nextSite) || ((entry.FirstSite + entry.SiteCount) > InBinding.SiteCount))
            {
                return BindingError::SiteRangeOutOfRange;
            }
            std::uint32_t channelMask{0U};
            for (std::uint32_t site{0U}; site < entry.SiteCount; ++site)
            {
                const BindingSite& row{InBinding.Sites[entry.FirstSite + site]};
                if (row.State != state)
                {
                    return BindingError::SiteStateOutOfRange;
                }
                if ((site > 0U) && (row.Slot <= InBinding.Sites[entry.FirstSite + site - 1U].Slot))
                {
                    return BindingError::SiteOrderInvalid;
                }
                if ((InLimbCount > 0U) && (row.LimbChannel >= InLimbCount))
                {
                    return BindingError::LimbChannelOutOfRange;
                }
                if ((InJointCount > 0U) && (row.BoneJoint >= InJointCount))
                {
                    return BindingError::BoneJointOutOfRange;
                }
                if (row.LimbChannel >= 32U)
                {
                    return BindingError::LimbChannelOutOfRange;
                }
                const std::uint32_t bit{1U << row.LimbChannel};
                if ((channelMask & bit) != 0U)
                {
                    return BindingError::DuplicateLimbChannel;
                }
                channelMask |= bit;
            }
            nextSite += entry.SiteCount;
        }
        if (nextSite != InBinding.SiteCount)
        {
            return BindingError::SiteOrderInvalid;
        }
        for (std::uint32_t first{0U}; first < InBinding.StateCount; ++first)
        {
            for (std::uint32_t second{first + 1U}; second < InBinding.StateCount; ++second)
            {
                const BindingState& left{InBinding.States[first]};
                const BindingState& right{InBinding.States[second]};
                if (left.RegimeId != right.RegimeId)
                {
                    continue;
                }
                if ((left.StrideM != right.StrideM) || (left.CadenceMaxHz != right.CadenceMaxHz) ||
                    (left.StanceWindowS != right.StanceWindowS))
                {
                    return BindingError::SharedRegimeMismatch;
                }
            }
        }
        return BindingError::None;
    }
}  // namespace Cbl::Pcmf
