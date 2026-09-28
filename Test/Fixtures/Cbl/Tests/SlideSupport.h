// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SlideSupport.h
 * @brief collide-and-slide 状态机的公共驱动：有界循环 + 结束判定。
 *
 * 状态机是「宿主扫掠 ↔ 内核投影」的往返：每轮由内核给出下一条命令，宿主扫掠后把命中交回去。
 * 三段测试代码（宿主适配器的扫掠驱动、接触层的命中脚本驱动、Teleport 之外的确定性用例）
 * 原先各写一份循环，其中两份用与契约无关的魔数（64、无上界）兜底，一份根本没有上界——
 * 状态机一旦卡住，调用点只会看到「位移没走完」，把死循环读成数值差异。
 *
 * 这里把循环固定成一条：上界取内核自己的 @ref Contacts::MaxSlideIterations（@c MaxSlides 会被
 * 内核钳到该值，因此任何合法配置都在上界内结束），并把「是否真的结束」显式回传。
 */

#pragma once

#include <Cbl/Tests/KernelAliases.h>

#include <Cbl/Core/Contacts/Slide.h>

#include <cstdint>

namespace Cbl::Tests
{
    /** 一次完整的状态机运行：结束状态、结果、宿主扫掠次数与「是否正常结束」。 */
    struct TSlideRun
    {
        /** 最后一次 @c ContinueSlide 的结果；一次扫掠都没跑时由结束状态补出。 */
        Contacts::SlideResult Result{};

        /** 结束（或上界用尽）时的状态机状态。 */
        Contacts::SlideState State{};

        /** 实际发生的宿主扫掠次数。 */
        std::uint32_t HostSweeps{0U};

        /** 状态机是否在迭代上界内正常结束；为假即上界用尽仍未结束。 */
        bool bCompleted{false};
    };

    /**
     * @brief 驱动 collide-and-slide 状态机直到结束。
     *
     * 不变式：循环上界是内核自己的迭代上限，不是调用点的魔数；@c bCompleted 为假时
     * 调用点必须显式失败，而不是把「没跑完」当成一个普通的数值结果继续断言。
     *
     * @tparam TSweep 可调用对象：@c const Contacts::SlideCommand& → @c Contacts::SweepHit。
     * @param InConfig 滑动配置。
     * @param InStart 起点，1/2^24 m。
     * @param InDisplacement 期望位移，1/2^24 m。
     * @param InSweep 宿主扫掠：给定命令，返回命中（未命中返回默认构造的 @c SweepHit）。
     * @return 运行汇总。
     */
    template<typename TSweep>
    [[nodiscard]] inline TSlideRun RunSlideStateMachine(const Contacts::SlideConfig& InConfig,
                                                        const Contacts::RawVector3& InStart,
                                                        const Contacts::RawVector3& InDisplacement,
                                                        TSweep InSweep) noexcept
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
        run.bCompleted = Contacts::IsSlideDone(run.State);
        if (run.HostSweeps == 0U)
        {
            // 一次扫掠都没跑就结束（例如 MaxSlides = 0）：结果只能由结束状态补出。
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
