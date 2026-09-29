// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file InputMerge.cpp
 * @brief 输入归并的实现：窗口求和、径向死区、一次量化与饱和。
 */

#include <Cbl/Core/Locomotion/InputMerge.h>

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

        /** @return 截断到 int32（向零），并饱和；NaN 取 0。 */
        [[nodiscard]] std::int32_t SaturateToInt32(double InValue) noexcept
        {
            if (!IsFinite(InValue))
            {
                return 0;
            }
            if (InValue > 2147483647.0)
            {
                return 2147483647;
            }
            if (InValue < -2147483648.0)
            {
                return -2147483647 - 1;
            }
            return static_cast<std::int32_t>(InValue);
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

        result.SampleCount = static_cast<std::uint32_t>(InCount);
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

        // 输入只读一遍：求和、按键或、偏航求和、蓄力取最大值。顺序不影响结果（浮点加法在同一
        // 量化步长下可交换到逐位相同，因为最终都被舍入到整数刻度）。
        double moveX{0.0};
        double moveY{0.0};
        double lookYaw{0.0};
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
            moveX += sampleX;
            moveY += sampleY;

            const double magnitude{std::sqrt((sampleX * sampleX) + (sampleY * sampleY))};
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
                const double candidateLook{lookYaw + sample.LookYaw};
                if (candidateLook > 2147483647.0)
                {
                    lookSaturated = true;
                    lookYaw = 2147483647.0;
                }
                else if (candidateLook < -2147483648.0)
                {
                    lookSaturated = true;
                    lookYaw = -2147483648.0;
                }
                else
                {
                    lookYaw = candidateLook;
                }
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

        // 死区先于模长归一判定：否则「斜向小推杆」会被死区吃掉、而「同方向大推杆」又被缩放到 1，
        // 同一意图因设备刻度不同得到两种结果。
        double magnitude{std::sqrt((moveX * moveX) + (moveY * moveY))};

        if (magnitude < deadZone)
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
        // 视角偏航先量化再写诊断位：量化到 int16 量程本身也是饱和（直接窄化会回绕成反号）。
        const std::int16_t quantizedLookYaw{static_cast<std::int16_t>(
            Math::QuantizeToRawBits(lookYaw, 1.0, LookYawMinRaw, LookYawMaxRaw))};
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
        const double maxCharge{(IsFinite(InConfig.MaxCharge) && (InConfig.MaxCharge > 0.0)) ? InConfig.MaxCharge
                                                                                            : 1.0};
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
        result.Snapshot.MoveX = static_cast<std::int8_t>(
            Math::QuantizeToRawBits(moveX, MoveAxisScale, MoveAxisMinRaw, MoveAxisMaxRaw));
        result.Snapshot.MoveY = static_cast<std::int8_t>(
            Math::QuantizeToRawBits(moveY, MoveAxisScale, MoveAxisMinRaw, MoveAxisMaxRaw));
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
