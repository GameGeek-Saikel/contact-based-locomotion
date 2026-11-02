// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootSlip.h
 * @brief 脚滑健康度指标（规范 §13.6）：健康度 = **代码累计位移 / 动画距离曲线的累计推进**。
 *
 * 阈值 ±5%，**每秒比较一次**，纳入 CI。比值 > 1 说明"代码走得比动画多"（动画偏慢 ⇒ 脚在滑），
 * < 1 说明"动画推进得比代码多"（动画偏快 ⇒ 脚被拖）。两者都是缺陷，不是"调参"。
 *
 * 本文件是**纯函数 + 累加器**：内核不认识动画资产，调用方把"这一步的代码位移"与"这一步动画距离
 * 曲线的推进量"喂进来即可；分母为 0（Idle / 未推进）时判为 @c NoAnimationAdvance，不产生假报警。
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace Cbl::Kernel::Coupling
{
    /** 规范 §13.6 的判定阈值（±5%）。 */
    inline constexpr double FootSlipTolerance{0.05};

    /** 规范 §13.6 的比较窗口：每秒一次。 */
    inline constexpr double FootSlipWindowSeconds{1.0};

    /**
     * @ref FootSlipSample::Flags 的取值。
     *
     * 每一项必须是**互斥的位**：@ref HasFootSlipFlag 做的是按位与，取顺序号会让
     * 高序号包含低位（AlarmLow=3 含 Ok 位），一次告警同时被判成 Ok 与 AlarmHigh。
     */
    enum class FootSlipFlag : std::uint8_t
    {
        /** 窗口未闭合：还没有可比的比值。 */
        None = 0U,

        Ok = 1U,

        /** 代码位移 > 动画推进（动画偏慢，脚在滑）。 */
        AlarmHigh = 2U,

        /** 动画推进 > 代码位移（动画偏快，脚被拖）。 */
        AlarmLow = 4U,

        /** 分母为 0：无法比较（Idle / 片段未推进）。 */
        NoAnimationAdvance = 8U,
    };

    [[nodiscard]] constexpr bool HasFootSlipFlag(std::uint8_t InFlags, FootSlipFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint8_t>(InFlag)) != 0U;
    }

    /** @return 比值是否跑出 ±5%（规范 §13.6 的报警条件）。 */
    [[nodiscard]] inline bool FootSlipExceedsTolerance(double InRatio) noexcept
    {
        return std::isfinite(InRatio) && (std::fabs(InRatio - 1.0) > FootSlipTolerance);
    }

    /** 一个比较窗口内的累加器。 */
    struct FootSlipAccumulator
    {
        double CodeMeters{0.0};

        double AnimationMeters{0.0};

        double ElapsedSeconds{0.0};
    };

    /** 一次取样的结果。 */
    struct FootSlipSample
    {
        /** 代码累计位移 / 动画累计推进；窗口未闭合或分母为 0 时为 1。 */
        double Ratio{1.0};

        double CodeMeters{0.0};

        double AnimationMeters{0.0};

        /** @ref FootSlipFlag。 */
        std::uint8_t Flags{0U};

        /** 本步是否闭合了一个窗口（每秒一次）。 */
        std::uint8_t WindowClosed{0U};
    };

    /**
     * @brief 累加一步的位移；满 @ref FootSlipWindowSeconds 时给出比值并清零窗口。
     *
     * 非有限或负的位移整条忽略（不让一次配置笔误变成假报警）。
     */
    [[nodiscard]] inline FootSlipSample FootSlipTick(FootSlipAccumulator& InOutAccumulator,
                                                     double InCodeDeltaMeters,
                                                     double InAnimationDeltaMeters,
                                                     double InDeltaSeconds) noexcept
    {
        if (std::isfinite(InCodeDeltaMeters) && std::isfinite(InAnimationDeltaMeters) && (InCodeDeltaMeters >= 0.0) &&
            (InAnimationDeltaMeters >= 0.0))
        {
            InOutAccumulator.CodeMeters += InCodeDeltaMeters;
            InOutAccumulator.AnimationMeters += InAnimationDeltaMeters;
        }
        if (std::isfinite(InDeltaSeconds) && (InDeltaSeconds > 0.0))
        {
            InOutAccumulator.ElapsedSeconds += InDeltaSeconds;
        }

        FootSlipSample sample{};
        sample.CodeMeters = InOutAccumulator.CodeMeters;
        sample.AnimationMeters = InOutAccumulator.AnimationMeters;
        if (InOutAccumulator.ElapsedSeconds < FootSlipWindowSeconds)
        {
            sample.Flags = static_cast<std::uint8_t>(FootSlipFlag::None);
            return sample;
        }

        sample.WindowClosed = 1U;
        if (InOutAccumulator.AnimationMeters > 0.0)
        {
            sample.Ratio = InOutAccumulator.CodeMeters / InOutAccumulator.AnimationMeters;
            if (!std::isfinite(sample.Ratio))
            {
                // 动画推进小到比值溢出时不能判 Ok：那正是最严重的“动画偏慢”。按高侧告警。
                sample.Flags = static_cast<std::uint8_t>(FootSlipFlag::AlarmHigh);
            }
            else if (!FootSlipExceedsTolerance(sample.Ratio))
            {
                sample.Flags = static_cast<std::uint8_t>(FootSlipFlag::Ok);
            }
            else
            {
                sample.Flags =
                    static_cast<std::uint8_t>((sample.Ratio > 1.0) ? FootSlipFlag::AlarmHigh : FootSlipFlag::AlarmLow);
            }
        }
        else
        {
            sample.Flags = static_cast<std::uint8_t>(FootSlipFlag::NoAnimationAdvance);
        }
        InOutAccumulator = FootSlipAccumulator{};
        return sample;
    }
}  // namespace Cbl::Kernel::Coupling
