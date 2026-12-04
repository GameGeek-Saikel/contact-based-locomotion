// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ClipContacts.h
 * @brief Per-clip foot contact windows shared by the host pose player and the loop.
 *
 * The windows are detected the way the Studio analysis detects them: hysteresis on the skinned
 * sole height with the analysis settings, two consecutive frames to enter and to leave. The
 * drive opens a plant on the detected landing frame and closes it on the lift-off frame, so a
 * row's onset is measured from the frame the foot really lands.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace Cbl::Demo::PcmfLab
{
    /** Maximum contact windows one limb can report for one clip. */
    inline constexpr std::uint32_t MaxClipContacts{8U};

    /** One detected foot contact window, seconds from the clip start. */
    struct ClipContact
    {
        float StartS{0.0F};

        float EndS{0.0F};
    };

    /** Both limbs' contact windows for the clip the host is playing. */
    struct ClipContactSet
    {
        /** Clip duration, seconds; zero when no clip is bound. */
        float DurationS{0.0F};

        /** True when the clip is a steady loop and its wrapped stance crosses the seam. */
        bool Loop{false};

        std::uint8_t Count[2]{0U, 0U};

        ClipContact Windows[2][MaxClipContacts]{};
    };

    /** One logical stance: a normal contact or the wrapped anchor/head pair of a loop. */
    struct ClipStance
    {
        /** Start time in clip time; negative for the copy that started before this cycle. */
        float StartS{0.0F};

        /** End time in clip time; may exceed the clip duration for the next-cycle copy. */
        float EndS{0.0F};

        /** Foot index: 0 left, 1 right. */
        std::uint8_t Foot{0U};

        /** Contact segment index of the stance within its foot. */
        std::uint8_t ContactIndex{0U};

        /** True when the stance contains the loop-seam fragments. */
        bool Wrapped{false};

        /** Half-open tick window of this copy, relative to the layer start. */
        std::int32_t StartTick{0};
        std::int32_t EndTick{0};
    };

    /**
     * @brief Compute the loaded-stance fraction of one clip cycle.
     *
     * The duty is the union of both feet's windows over one cycle divided by the clip duration.
     * It is the fraction of the cycle with at least one plant, so a walk is near one and a run is
     * near its stance duty. The kernel uses it to distribute the cycle gravity demand over the
     * loaded support phases.
     *
     * @return The duty in [0, 1]; zero when the clip has no duration or no contact.
     */
    inline float ComputeSupportDuty(const ClipContactSet& InContacts) noexcept
    {
        const float duration{InContacts.DurationS};
        if (!(duration > 1.0e-6F))
        {
            return 0.0F;
        }
        struct Interval
        {
            float Start;
            float End;
        };
        Interval intervals[2U * 2U * MaxClipContacts]{};
        std::uint32_t count{0U};
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            const std::uint32_t windows{std::min<std::uint32_t>(InContacts.Count[foot], MaxClipContacts)};
            for (std::uint32_t index{0U}; index < windows; ++index)
            {
                const ClipContact& window{InContacts.Windows[foot][index]};
                if (window.EndS < window.StartS)
                {
                    if (count + 2U <= 2U * 2U * MaxClipContacts)
                    {
                        intervals[count++] = Interval{0.0F, std::clamp(window.EndS, 0.0F, duration)};
                        intervals[count++] = Interval{std::clamp(window.StartS, 0.0F, duration), duration};
                    }
                    continue;
                }
                const float low{std::clamp(window.StartS, 0.0F, duration)};
                const float high{std::clamp(window.EndS, 0.0F, duration)};
                if ((high > low) && (count < 2U * 2U * MaxClipContacts))
                {
                    intervals[count++] = Interval{low, high};
                }
            }
        }
        if (count == 0U)
        {
            return 0.0F;
        }
        for (std::uint32_t index{1U}; index < count; ++index)
        {
            const Interval value{intervals[index]};
            std::uint32_t current{index};
            while ((current > 0U) && (intervals[current - 1U].Start > value.Start))
            {
                intervals[current] = intervals[current - 1U];
                --current;
            }
            intervals[current] = value;
        }
        float covered{0.0F};
        float start{intervals[0].Start};
        float end{intervals[0].End};
        for (std::uint32_t index{1U}; index < count; ++index)
        {
            if (intervals[index].Start <= end)
            {
                end = std::max(end, intervals[index].End);
            }
            else
            {
                covered += end - start;
                start = intervals[index].Start;
                end = intervals[index].End;
            }
        }
        covered += end - start;
        return std::clamp(covered / duration, 0.0F, 1.0F);
    }
    /**
     * @brief Build the logical stances of one clip.
     *
     * A loop's head fragment (starts at zero) and tail fragment (ends at the clip duration) are
     * one stance: the tail is the anchor and the head is its continuation in the next cycle. The
     * returned stance starts at the anchor and ends after the head, so its window may exceed the
     * clip duration; the host repeats it every cycle. Other windows are one stance each.
     *
     * @return The number of stances written, at most @p InCapacity.
     */
    inline std::uint32_t BuildClipStances(const ClipContactSet& InContacts,
                                          ClipStance* OutStances,
                                          std::uint32_t InCapacity) noexcept
    {
        if ((OutStances == nullptr) || (InCapacity == 0U) || !(InContacts.DurationS > 1.0e-6F))
        {
            return 0U;
        }
        constexpr float Tolerance{1.0e-4F};
        const float duration{InContacts.DurationS};
        std::uint32_t count{0U};
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            const std::uint32_t windowCount{std::min<std::uint32_t>(InContacts.Count[foot], MaxClipContacts)};
            if (windowCount == 0U)
            {
                continue;
            }
            if (InContacts.Loop && (windowCount >= 2U))
            {
                std::uint32_t head{MaxClipContacts};
                std::uint32_t tail{MaxClipContacts};
                for (std::uint32_t index{0U}; index < windowCount; ++index)
                {
                    const ClipContact& window{InContacts.Windows[foot][index]};
                    if (window.StartS <= Tolerance)
                    {
                        head = index;
                    }
                    if (window.EndS >= (duration - Tolerance))
                    {
                        tail = index;
                    }
                }
                if ((head < MaxClipContacts) && (tail < MaxClipContacts) && (head != tail))
                {
                    const float anchorStart{InContacts.Windows[foot][tail].StartS};
                    const float headEnd{InContacts.Windows[foot][head].EndS};
                    const float stanceDuration{(duration - anchorStart) + headEnd};
                    if ((stanceDuration > 1.0e-6F) && (count < InCapacity))
                    {
                        OutStances[count] = ClipStance{
                            anchorStart, anchorStart + stanceDuration, static_cast<std::uint8_t>(foot), 0U, true};
                        ++count;
                    }
                    continue;
                }
            }
            for (std::uint32_t index{0U}; (index < windowCount) && (count < InCapacity); ++index)
            {
                const ClipContact& window{InContacts.Windows[foot][index]};
                if (!(window.EndS > window.StartS))
                {
                    continue;
                }
                OutStances[count] = ClipStance{window.StartS,
                                               window.EndS,
                                               static_cast<std::uint8_t>(foot),
                                               InContacts.Loop ? 0U : static_cast<std::uint8_t>(index),
                                               false};
                ++count;
            }
        }
        for (std::uint32_t index{1U}; index < count; ++index)
        {
            const ClipStance value{OutStances[index]};
            std::uint32_t current{index};
            while ((current > 0U) && (OutStances[current - 1U].StartS > value.StartS))
            {
                OutStances[current] = OutStances[current - 1U];
                --current;
            }
            OutStances[current] = value;
        }
        return count;
    }

    /**
     * @brief Find the logical stance of one foot that contains @p InElapsedS.
     *
     * A loop repeats the stance pattern every clip duration, so the previous copy (negative
     * start) and the next-cycle copy (end past the clip) are both considered. A one-shot uses
     * the clip-time window once.
     */
    inline bool FindActiveClipStance(const ClipStance* InStances,
                                     std::uint32_t InCount,
                                     std::uint8_t InFoot,
                                     std::uint32_t InTick,
                                     double InTickRateHz,
                                     double InElapsedS,
                                     double InDurationS,
                                     bool InLoop,
                                     ClipStance& OutStance) noexcept
    {
        if ((InStances == nullptr) || !(InDurationS > 1.0e-6) || !(InTickRateHz > 0.0))
        {
            return false;
        }
        for (std::uint32_t index{0U}; index < InCount; ++index)
        {
            const ClipStance& stance{InStances[index]};
            if (stance.Foot != InFoot)
            {
                continue;
            }
            const double stanceDuration{static_cast<double>(stance.EndS) - static_cast<double>(stance.StartS)};
            if (!(stanceDuration > 1.0e-6))
            {
                continue;
            }
            std::int64_t first{0};
            std::int64_t last{0};
            if (InLoop)
            {
                // The elapsed time and the stored start can differ by one float ULP; a one-copy
                // margin on each side keeps the tick-window test authoritative.
                const double center{(InElapsedS - static_cast<double>(stance.StartS)) / InDurationS};
                first = static_cast<std::int64_t>(std::floor(center)) - 1;
                last = first + 2;
            }
            else if ((InElapsedS >= static_cast<double>(stance.StartS)) &&
                     (InElapsedS < static_cast<double>(stance.EndS)))
            {
                first = 0;
                last = 0;
            }
            else
            {
                continue;
            }
            for (std::int64_t cycle{first}; cycle <= last; ++cycle)
            {
                const double start{static_cast<double>(stance.StartS) + (static_cast<double>(cycle) * InDurationS)};
                const double end{static_cast<double>(stance.EndS) + (static_cast<double>(cycle) * InDurationS)};
                const double startTick{std::ceil((start - 1.0e-6) * InTickRateHz)};
                const double endTick{std::ceil((end - 1.0e-6) * InTickRateHz)};
                if ((static_cast<double>(InTick) >= startTick) && (static_cast<double>(InTick) < endTick))
                {
                    OutStance = stance;
                    OutStance.StartS = static_cast<float>(start);
                    OutStance.EndS = static_cast<float>(end);
                    OutStance.StartTick = static_cast<std::int32_t>(startTick);
                    OutStance.EndTick = static_cast<std::int32_t>(endTick);
                    return true;
                }
            }
        }
        return false;
    }

    /** @return The Q16 curve share the stance has already delivered at @p InTick. */
    inline std::uint16_t ClipStanceStartShareQ16(const ClipStance& InStance, std::uint32_t InTick) noexcept
    {
        const std::int32_t span{InStance.EndTick - InStance.StartTick};
        if (span <= 0)
        {
            return 0U;
        }
        const double share{std::clamp(static_cast<double>(static_cast<std::int32_t>(InTick) - InStance.StartTick) /
                                          static_cast<double>(span),
                                      0.0,
                                      1.0)};
        return static_cast<std::uint16_t>(std::lround(share * 65535.0));
    }

    /**
     * @brief Contact detection settings.
     *
     * These mirror the Studio analysis settings: c contactHeightToleranceM, c contactExitFactor,
     * c contactMinFrames, and c sampleRateHz. Keep them equal to the Studio values; a threshold
     * mismatch moves every plant open and close by a frame or more.
     */
    struct ContactDetectSettings
    {
        /** Probe height at or below which a sample may enter contact, metres. */
        float EnterHeightM{0.005F};

        /** Exit height as a multiple of the entry height. */
        float ExitFactor{1.0F};

        /** Consecutive samples required to enter and to leave contact. */
        std::uint32_t MinFrames{2U};

        /** Sampling rate of the detection, Hz. */
        std::uint32_t SampleRateHz{120U};

        /** Extra contact band per foot, metres; the parameter panel's per-foot contact offset. */
        float ContactOffsetM[2]{0.0F, 0.0F};

        /** True when both the heel and the toe must touch; false for either probe ("any"). */
        bool BothFeet{false};
    };

    /** @return True when the clip name ends in `_Loop`, the project's steady-loop convention. */
    [[nodiscard]] inline bool IsLoopClipName(const char* InName) noexcept
    {
        if (InName == nullptr)
        {
            return false;
        }
        const std::size_t length{std::strlen(InName)};
        return (length >= 5U) && (std::strcmp(InName + (length - 5U), "_Loop") == 0);
    }
}  // namespace Cbl::Demo::PcmfLab
