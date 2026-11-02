// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file InputMerge.cpp
 * @brief 输入归并的实现：窗口求和、径向死区、一次量化与饱和。
 */

#include <Cbl/Core/Locomotion/InputMerge.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>

namespace Cbl::Kernel::Locomotion
{
    namespace
    {
        /** 移动轴的整数刻度上界：量化到 [-127, 127]。 */
        constexpr std::int64_t MoveAxisMinRaw{-127};
        constexpr std::int64_t MoveAxisMaxRaw{127};
        constexpr double MoveAxisScale{127.0};

        /** 蓄力的整数刻度：量化到 [0, 255]。 */
        constexpr double ChargeScale{255.0};

        /** 蓄力的整数刻度上界：量化到 [0, 255]。 */
        constexpr std::int64_t ChargeMinRaw{0};
        constexpr std::int64_t ChargeMaxRaw{255};

        /** 视角偏航的 int16 量程；直接窄化会回绕，必须先量化饱和。 */
        constexpr std::int64_t LookYawMinRaw{-32768};
        constexpr std::int64_t LookYawMaxRaw{32767};

        /** @return 有限性判定；NaN 与 ±Inf 都返回 false。 */
        [[nodiscard]] bool IsFinite(double InValue) noexcept
        {
            return std::isfinite(InValue);
        }

        /**
         * @brief 轴累加器刻度：1/2^40。
         *
         * 逐样本先量化到 1/2^40 再整数累加，使求和可交换：输入排列或分块不会改变结果。
         * 相对最终 1/127 的轴量化，单样本附加误差 ≤2^-41，可忽略。
         */
        constexpr std::uint32_t AxisAccumulatorFractionBits{40U};
        constexpr double AxisAccumulatorScale{static_cast<double>(1ULL << AxisAccumulatorFractionBits)};

        /** 单样本轴幅值的硬上限：避免 2^40 定标后乘出 int64 溢出。 */
        constexpr double AxisSampleLimit{1048576.0};

        /** LookYaw 累加器刻度：1/2^20，与时间轴同刻度。 */
        constexpr std::uint32_t LookAccumulatorFractionBits{20U};
        constexpr double LookAccumulatorQuantum{1.0 / static_cast<double>(1ULL << LookAccumulatorFractionBits)};

        [[nodiscard]] std::int64_t SaturatingAdd(std::int64_t InLeft, std::int64_t InRight) noexcept
        {
            if ((InRight > 0) &&
                (InLeft > (std::numeric_limits<std::int64_t>::max() - InRight)))  // CBL-ALLOW: int64 加法饱和检查
            {
                return std::numeric_limits<std::int64_t>::max();
            }
            if ((InRight < 0) &&
                (InLeft < (std::numeric_limits<std::int64_t>::lowest() - InRight)))  // CBL-ALLOW: int64 加法饱和检查
            {
                return std::numeric_limits<std::int64_t>::lowest();
            }
            return InLeft + InRight;
        }

        [[nodiscard]] std::int64_t QuantizeSample(double InValue, double InScale) noexcept
        {
            const double clamped{std::clamp(InValue, -AxisSampleLimit, AxisSampleLimit)};
            return Math::QuantizeToRawBits(clamped,
                                           InScale,
                                           std::numeric_limits<std::int64_t>::lowest(),
                                           std::numeric_limits<std::int64_t>::max());
        }

        /**
         * @brief 二维模长。
         *
         * 不用 @c std::hypot：标准只要求它「近似正确」，不同 C 库可以差 1 ulp，于是同一份输入
         * 会在平台之间落进不同的量化格，把上面整数累加换来的「排列无关」重新变成「平台相关」。
         * @c std::sqrt 由 IEEE-754 规定为正确舍入，是这里唯一可用的选择。
         *
         * @note 调用点的分量上界是 2^23（int64 累加器除以 2^40），平方和远不到溢出。
         */
        [[nodiscard]] double Magnitude2D(double InX, double InY) noexcept
        {
            return std::sqrt((InX * InX) + (InY * InY));
        }
    }  // namespace

    InputMergeResult MergeInputSnapshot(const RawInputSample* InSamples,
                                        std::size_t InCount,
                                        const InputMergeConfig& InConfig) noexcept
    {
        InputMergeResult result{};
        result.Flags = static_cast<std::uint32_t>(InputMergeFlag::EmptyWindow);
        if ((InSamples == nullptr) || (InCount == 0U))
        {
            return result;
        }

        result.SampleCount =
            InCount > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max())  // CBL-ALLOW: 饱和转换
                ? std::numeric_limits<std::uint32_t>::max()
                : static_cast<std::uint32_t>(InCount);
        result.Flags = 0U;

        // 死区非法（NaN / 负值）时按 0 处理：把「未配置」与「配置了 0」分开报告，行为都是不过滤。
        double deadZone{InConfig.RadialDeadZone};
        if (!IsFinite(deadZone))
        {
            deadZone = 0.0;
            result.Flags |= static_cast<std::uint32_t>(InputMergeFlag::InvalidDeadZone);
        }
        else if (deadZone < 0.0)
        {
            // 负值按「关闭死区」处理：0 恰好会吃掉静止输入，负号只能理解成「不要死区」。
            deadZone = 0.0;
            result.Flags |= static_cast<std::uint32_t>(InputMergeFlag::InvalidDeadZone);
        }

        // 输入只读一遍：求和、按键或、偏航求和、蓄力取最大值。轴与偏航先在固定点整数域累加，
        // 因此结果与输入排列无关；浮点加法不满足结合律，直接累加会在量化边界差 1 个 LSB。
        std::int64_t moveXRaw{0};
        std::int64_t moveYRaw{0};
        std::int64_t lookYawRaw{0};
        double charge{0.0};
        std::uint16_t buttons{0U};
        bool magnitudeClamped{false};
        bool chargeClamped{false};
        bool lookSaturated{false};
        double minMagnitude{std::numeric_limits<double>::infinity()};
        double maxMagnitude{0.0};

        for (std::size_t index = 0U; index < InCount; ++index)
        {
            const RawInputSample& sample{InSamples[index]};

            const double sampleX{IsFinite(sample.MoveX) ? sample.MoveX : 0.0};
            const double sampleY{IsFinite(sample.MoveY) ? sample.MoveY : 0.0};
            moveXRaw = SaturatingAdd(moveXRaw, QuantizeSample(sampleX, AxisAccumulatorScale));
            moveYRaw = SaturatingAdd(moveYRaw, QuantizeSample(sampleY, AxisAccumulatorScale));

            const double magnitude{Magnitude2D(sampleX, sampleY)};
            if (magnitude < minMagnitude)
            {
                minMagnitude = magnitude;
            }
            if (magnitude > maxMagnitude)
            {
                maxMagnitude = magnitude;
            }
            if (magnitude > 1.0)
            {
                magnitudeClamped = true;
            }

            if (IsFinite(sample.LookYaw))
            {
                lookYawRaw = SaturatingAdd(lookYawRaw,
                                           Math::QuantizeToRawBits(sample.LookYaw,
                                                                   1.0 / LookAccumulatorQuantum,
                                                                   std::numeric_limits<std::int64_t>::lowest(),
                                                                   std::numeric_limits<std::int64_t>::max()));
            }

            if (IsFinite(sample.Charge))
            {
                if (sample.Charge > charge)
                {
                    charge = sample.Charge;
                }
            }

            buttons = static_cast<std::uint16_t>(buttons | sample.Buttons);
        }

        // 固定点整数和 → 实数域；之后才做死区、模长归一与最终量化。
        double moveX{static_cast<double>(moveXRaw) / AxisAccumulatorScale};
        double moveY{static_cast<double>(moveYRaw) / AxisAccumulatorScale};

        // 死区先于模长归一判定：否则「斜向小推杆」会被死区吃掉、而「同方向大推杆」又被缩放到 1，
        // 同一意图因设备刻度不同得到两种结果。
        double magnitude{Magnitude2D(moveX, moveY)};

        // 累加器刻度带来的极小误差不应把“恰好落在阈值上”的输入吃掉：阈值比较带两个累加量子的容差。
        constexpr double DeadZoneTolerance{2.0 / AxisAccumulatorScale};
        if (magnitude < (deadZone - DeadZoneTolerance))
        {
            if ((moveX != 0.0) || (moveY != 0.0))
            {
                result.Flags |= static_cast<std::uint32_t>(InputMergeFlag::DeadZoneApplied);
            }
            moveX = 0.0;
            moveY = 0.0;
            magnitude = 0.0;
        }
        else if (magnitude > 1.0)
        {
            // 模长归一：> 1 缩放到 1。量化到 [-127, 127] 时 1.0 恰好落上界，不会溢出。
            moveX /= magnitude;
            moveY /= magnitude;
            magnitudeClamped = true;
        }

        if (magnitudeClamped)
        {
            result.Flags |= static_cast<std::uint32_t>(InputMergeFlag::MagnitudeClamped);
        }
        // 视角偏航累加器是 1/2^20 的定标整数；转回实数后只做一次 int16 饱和量化。
        const double lookYaw{static_cast<double>(lookYawRaw) * LookAccumulatorQuantum};
        const std::int16_t quantizedLookYaw{
            static_cast<std::int16_t>(Math::QuantizeToRawBits(lookYaw, 1.0, LookYawMinRaw, LookYawMaxRaw))};
        if ((static_cast<std::int64_t>(quantizedLookYaw) >= LookYawMaxRaw) ||
            (static_cast<std::int64_t>(quantizedLookYaw) <= LookYawMinRaw))
        {
            lookSaturated = true;
        }
        if (lookSaturated)
        {
            result.Flags |= static_cast<std::uint32_t>(InputMergeFlag::LookSaturated);
        }

        // 蓄力：先按 MaxCharge 归一，再量化到 [0, 255]。
        const double maxCharge{(IsFinite(InConfig.MaxCharge) && (InConfig.MaxCharge > 0.0)) ? InConfig.MaxCharge : 1.0};
        double normalizedCharge{charge / maxCharge};
        if (normalizedCharge > 1.0)
        {
            normalizedCharge = 1.0;
            chargeClamped = true;
        }
        if (normalizedCharge < 0.0)
        {
            normalizedCharge = 0.0;
        }
        if (chargeClamped)
        {
            result.Flags |= static_cast<std::uint32_t>(InputMergeFlag::ChargeClamped);
        }

        // 刻度即目标整数域：单轴 [-1, 1] → [-127, 127]（×127），蓄力 [0, 1] → [0, 255]（×255）。
        result.Snapshot.MoveX =
            static_cast<std::int8_t>(Math::QuantizeToRawBits(moveX, MoveAxisScale, MoveAxisMinRaw, MoveAxisMaxRaw));
        result.Snapshot.MoveY =
            static_cast<std::int8_t>(Math::QuantizeToRawBits(moveY, MoveAxisScale, MoveAxisMinRaw, MoveAxisMaxRaw));
        result.Snapshot.LookYaw = quantizedLookYaw;
        result.Snapshot.Charge = static_cast<std::uint8_t>(
            Math::QuantizeToRawBits(normalizedCharge, ChargeScale, ChargeMinRaw, ChargeMaxRaw));
        result.Snapshot.Buttons = buttons;

        result.MinMagnitude = (minMagnitude == std::numeric_limits<double>::infinity()) ? 0.0 : minMagnitude;
        result.MaxMagnitude = maxMagnitude;
        return result;
    }

    double SnapshotMoveX(const InputSnapshot& InSnapshot) noexcept
    {
        return static_cast<double>(InSnapshot.MoveX) / 127.0;
    }

    double SnapshotMoveY(const InputSnapshot& InSnapshot) noexcept
    {
        return static_cast<double>(InSnapshot.MoveY) / 127.0;
    }

    double SnapshotCharge(const InputSnapshot& InSnapshot) noexcept
    {
        return static_cast<double>(InSnapshot.Charge) / 255.0;
    }
}  // namespace Cbl::Kernel::Locomotion
