// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootAnchorSlip.h
 * @brief 支撑脚绝对滑移：当前接触点到本次落脚锚点的水平距离。
 *
 * 判据以**绝对距离**为准，速率只作诊断。两者对同一个动作给出相反的结论：
 *
 * - 一个 tick 内脚位修正 2 cm，60 Hz 下速率是 1.2 m/s，但绝对滑移只有 2 cm；
 * - 每 tick 拖 1 mm、连续 50 tick，速率只有 0.06 m/s，绝对滑移却是 5 cm。
 *
 * 门禁若读速率，前者被误杀、后者被放过。本文件用纯状态机维护一次落脚（plant）的
 * 锚点、当前距离、峰值与宽限 tick，供宿主接触层与 Demo 的逐腿滑移门禁共用。
 *
 * 生命周期：
 * - 首次支撑 tick 记录锚点，距离从 0 开始累计；
 * - 同一次落脚内不做累计距离重锚（0.18 m 之类的重锚会藏掉真实拖拽）；
 * - 相邻 tick 位移超过 @ref FootAnchorSlipConfig::TeleportMeters 才视为传送，
 *   重锚并计数，但传送位移**不计入**滑移；
 * - 脚掌滚动换接触点时调用 @ref FootAnchorSlip::Reanchor，同样不计滑移；
 * - 支撑结束保留上一次落脚的峰值，下一次落脚重新建锚。
 *
 * 本文件无引擎、无动画、无内核依赖：宿主只需喂入接触点的世界 XZ 与支撑标志。
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace Cbl::Host::Backend
{
    /** 绝对滑移状态机的采样配置；门限由调用方按逐腿策略另行传给 @ref FootAnchorSlipDerateFactor。 */
    struct FootAnchorSlipConfig
    {
        /**
         * @brief 单 tick 位移超过它视为传送/换点，单位 m。
         *
         * 0 = 不识别传送。传送只重锚并计数，不把这一跳算成滑移。
         */
        double TeleportMeters{0.30};

        /** 落脚后的宽限 tick 数：距离照记，门禁从第 GraceTicks + 1 个支撑 tick 起生效。 */
        std::uint32_t GraceTicks{2U};
    };

    /** 一次取样的绝对滑移读数。 */
    struct FootAnchorSlipSample
    {
        /** 当前是否持有落脚锚点（支撑相内）。 */
        bool HasAnchor{false};

        /** 本 tick 是否产生了有效样本（支撑相内的任意一 tick，包括宽限帧）。 */
        bool Valid{false};

        /** 门禁是否已过宽限期；力衰减只读这个为真的帧。 */
        bool GateEligible{false};

        /** 本 tick 是否因传送重锚（这一跳不计入滑移）。 */
        bool Teleported{false};

        /** 当前接触点到本次落脚锚点的水平距离，单位 m；绝对滑移主指标。 */
        double SlipMeters{0.0};

        /** 本次落脚至今的绝对滑移峰值，单位 m。 */
        double PeakMeters{0.0};

        /** 相邻 tick 的径向距离变化率，单位 m/s；**仅诊断**，不参与门禁。 */
        double RateMps{0.0};

        /** 本次落脚已连续的支撑 tick 数。 */
        std::uint32_t PlantTicks{0U};

        /** 该脚的累计传送重锚次数。 */
        std::uint32_t TeleportCount{0U};
    };

    /**
     * @brief 一次落脚的绝对滑移追踪器；每只脚一个。
     *
     * 状态机幂等：同一个输入重复调用不会重复累计传送计数以外的副作用；时间只用于
     * 诊断速率，绝对距离与 tick 频率无关。
     */
    class FootAnchorSlip
    {
    public:
        /**
         * @brief 推进一帧。
         *
         * @param InX            当前接触点的世界 X，单位 m。
         * @param InZ            当前接触点的世界 Z，单位 m。
         * @param InPlanted      本帧是否处于支撑相。
         * @param InDeltaSeconds 本帧时长，单位 s；非正或非有限时速率记 0。
         * @param InConfig       判据配置。
         */
        [[nodiscard]] FootAnchorSlipSample Update(double InX,
                                                  double InZ,
                                                  bool InPlanted,
                                                  double InDeltaSeconds,
                                                  const FootAnchorSlipConfig& InConfig = {}) noexcept
        {
            FootAnchorSlipSample sample{};
            if (!InPlanted || !std::isfinite(InX) || !std::isfinite(InZ))
            {
                CompletePlant();
                return sample;
            }

            if (!HasAnchor_)
            {
                BeginPlant(InX, InZ);
                FillSample(sample, InConfig, true);
                return sample;
            }

            ++PlantTicks_;
            const double dx{InX - AnchorX_};
            const double dz{InZ - AnchorZ_};
            const double slip{std::sqrt((dx * dx) + (dz * dz))};
            if ((InConfig.TeleportMeters > 0.0) && (slip > InConfig.TeleportMeters))
            {
                // 传送是采样不连续，不是脚在地面上的位移：重锚、计数，但这一跳不记滑移。
                AnchorX_ = InX;
                AnchorZ_ = InZ;
                PreviousMeters_ = 0.0;
                ++TeleportCount_;
                sample.Teleported = true;
                FillSample(sample, InConfig, true);
                return sample;
            }

            const double rate{((InDeltaSeconds > 0.0) && std::isfinite(InDeltaSeconds))
                                  ? (std::fabs(slip - PreviousMeters_) / InDeltaSeconds)
                                  : 0.0};
            PreviousMeters_ = slip;
            CurrentMeters_ = slip;
            PeakMeters_ = std::max(PeakMeters_, slip);
            ++SampleCount_;
            FillSample(sample, InConfig, true);
            sample.RateMps = rate;
            return sample;
        }

        /** @brief 中止当前落脚（支撑结束）；保留上一次落脚的峰值与累计计数。 */
        void CompletePlant() noexcept
        {
            if (!HasAnchor_)
            {
                return;
            }
            LastPlantPeakMeters_ = PeakMeters_;
            MaxPlantPeakMeters_ = std::max(MaxPlantPeakMeters_, PeakMeters_);
            ++PlantCount_;
            HasAnchor_ = false;
            CurrentMeters_ = 0.0;
            PeakMeters_ = 0.0;
            PreviousMeters_ = 0.0;
            PlantTicks_ = 0U;
        }

        /**
         * @brief 把锚点移到当前接触点，不把这次换点算成滑移。
         *
         * 用于脚掌滚动（趾/跟接触点切换）或宿主明确知道的重定位；保留本落脚的峰值、
         * tick 数与传送计数。
         */
        void Reanchor(double InX, double InZ) noexcept
        {
            if (!std::isfinite(InX) || !std::isfinite(InZ))
            {
                return;
            }
            if (!HasAnchor_)
            {
                BeginPlant(InX, InZ);
                return;
            }
            AnchorX_ = InX;
            AnchorZ_ = InZ;
            CurrentMeters_ = 0.0;
            PreviousMeters_ = 0.0;
        }

        /** @brief 清空全部状态与累计计数（传送、探针重置）。 */
        void Reset() noexcept { *this = FootAnchorSlip{}; }

        [[nodiscard]] bool HasAnchor() const noexcept { return HasAnchor_; }

        /** @return 当前落脚锚点的世界 X（米）；没有锚点时返回 0。 */
        [[nodiscard]] double AnchorX() const noexcept { return AnchorX_; }

        /** @return 当前落脚锚点的世界 Z（米）；没有锚点时返回 0。 */
        [[nodiscard]] double AnchorZ() const noexcept { return AnchorZ_; }

        [[nodiscard]] double CurrentMeters() const noexcept { return CurrentMeters_; }

        [[nodiscard]] double PeakMeters() const noexcept { return PeakMeters_; }

        [[nodiscard]] double LastPlantPeakMeters() const noexcept { return LastPlantPeakMeters_; }

        [[nodiscard]] double MaxPlantPeakMeters() const noexcept { return MaxPlantPeakMeters_; }

        [[nodiscard]] std::uint32_t PlantTicks() const noexcept { return PlantTicks_; }

        [[nodiscard]] std::uint32_t PlantCount() const noexcept { return PlantCount_; }

        [[nodiscard]] std::uint32_t SampleCount() const noexcept { return SampleCount_; }

        [[nodiscard]] std::uint32_t TeleportCount() const noexcept { return TeleportCount_; }

    private:
        void BeginPlant(double InX, double InZ) noexcept
        {
            AnchorX_ = InX;
            AnchorZ_ = InZ;
            HasAnchor_ = true;
            PlantTicks_ = 1U;
            CurrentMeters_ = 0.0;
            PeakMeters_ = 0.0;
            PreviousMeters_ = 0.0;
            ++SampleCount_;
        }

        void FillSample(FootAnchorSlipSample& OutSample,
                        const FootAnchorSlipConfig& InConfig,
                        bool InMeasured) const noexcept
        {
            OutSample.HasAnchor = HasAnchor_;
            OutSample.Valid = true;
            OutSample.GateEligible = InMeasured && (PlantTicks_ > InConfig.GraceTicks);
            OutSample.SlipMeters = CurrentMeters_;
            OutSample.PeakMeters = PeakMeters_;
            OutSample.PlantTicks = PlantTicks_;
            OutSample.TeleportCount = TeleportCount_;
        }

        bool HasAnchor_{false};
        double AnchorX_{0.0};
        double AnchorZ_{0.0};
        double CurrentMeters_{0.0};
        double PeakMeters_{0.0};
        double PreviousMeters_{0.0};
        double LastPlantPeakMeters_{0.0};
        double MaxPlantPeakMeters_{0.0};
        std::uint32_t PlantTicks_{0U};
        std::uint32_t PlantCount_{0U};
        std::uint32_t SampleCount_{0U};
        std::uint32_t TeleportCount_{0U};
    };

    /**
     * @brief 绝对滑移的线性衰减系数：门限内为 1，达到两倍门限时为 0。
     *
     * 形状与旧的速度门禁一致，只是输入从 m/s 换成 m。门限 <= 0 表示不门控。
     */
    [[nodiscard]] inline double FootAnchorSlipDerateFactor(double InSlipMeters, double InLimitMeters) noexcept
    {
        if (!(InLimitMeters > 0.0) || !std::isfinite(InLimitMeters))
        {
            return 1.0;
        }
        if (std::isnan(InSlipMeters) || (InSlipMeters <= 0.0))
        {
            return 1.0;
        }
        if (InSlipMeters <= InLimitMeters)
        {
            return 1.0;
        }
        return std::clamp(1.0 - ((InSlipMeters - InLimitMeters) / InLimitMeters), 0.0, 1.0);
    }
}  // namespace Cbl::Host::Backend
