// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SlideSupport.h
 * @brief collide-and-slide 状态机的公共驱动：有界循环 + 结束判定。
 *
 * 循环上界取内核自己的 @ref Contacts::MaxSlideIterations（@c MaxSlides 会被内核钳到该值），
 * 并把「是否真的结束」显式回传——上界用尽时调用点必须显式失败，而不是把没跑完当成数值结果。
 */

#pragma once

#include <Cbl/Tests/KernelAliases.h>

#include <Cbl/Core/Contacts/Slide.h>

#include <cstdint>

namespace Cbl::Tests
{
    struct TSlideRun
    {
        /** 最后一次 @c ContinueSlide 的结果；一次扫掠都没跑时由结束状态补出。 */
        Contacts::SlideResult Result{};

        Contacts::SlideState State{};

        std::uint32_t HostSweeps{0U};

        /** 状态机是否在迭代上界内正常结束；为假即上界用尽仍未结束。 */
        bool Completed{false};
    };

    /**
     * @brief 驱动 collide-and-slide 状态机直到结束。
     *
     * 不变式：循环上界是内核自己的迭代上限，不是调用点的魔数；@c Completed 为假时调用点必须
     * 显式失败，而不是把「没跑完」当成一个普通的数值结果继续断言。起点与位移单位 1/2^24 m。
     */
    template<typename SweepType>
    [[nodiscard]] inline TSlideRun RunSlideStateMachine(const Contacts::SlideConfig& InConfig,
                                                        const Contacts::RawVector3& InStart,
                                                        const Contacts::RawVector3& InDisplacement,
                                                        SweepType InSweep) noexcept
    {
        TSlideRun run{};
        run.State = Contacts::MakeSlideState(InConfig, InStart, InDisplacement);
        for (std::uint32_t sweep = 0U; (sweep < Contacts::MaxSlideIterations) && (!Contacts::IsSlideDone(run.State));
             ++sweep)
        {
            const Contacts::SlideCommand command{Contacts::GetNextSlideCommand(run.State)};
            run.Result = Contacts::ContinueSlide(run.State, InSweep(command));
            ++run.HostSweeps;
        }
        run.Completed = Contacts::IsSlideDone(run.State);
        if (run.HostSweeps == 0U)
        {
            run.Result.Position = run.State.Position;
            run.Result.Displacement.X = run.State.Position.X - InStart.X;
            run.Result.Displacement.Y = run.State.Position.Y - InStart.Y;
            run.Result.Displacement.Z = run.State.Position.Z - InStart.Z;
            run.Result.SweepCount = run.State.SweepCount;
            run.Result.Flags = run.State.Flags;
            run.Result.Done = 1U;
        }
        return run;
    }
}  // namespace Cbl::Tests
