// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Intent.h
 * @brief 每 tick 一个不可变的运动意图（规范 §11.1 L2 的 `MotionIntent`）。
 *
 * 意图是**归一化之后、仲裁之前**的数据：宿主完成采集、去噪、设备归一化与参照系变换，
 * 把结果写成这里的定长结构；量化在归并阶段一次完成（见 @ref InputMerge.h）。
 *
 * @note 本结构是值语义 POD、无指针、无隐式填充：可以被整块拷贝进回放与报文。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Locomotion
{
    /** 意图来源；与规范 §3 的 `MotionIntentSource` 一一对应。 */
    enum class IntentSource : std::uint8_t
    {
        Player = 0,

        AI = 1,

        Scripted = 2,

        Network = 3,

        /** 枚举上界，仅用于越界校验。 */
        Count = 4,
    };

    /** 意图携带的数字按键位掩码。 */
    enum class IntentButton : std::uint16_t
    {
        None = 0U,

        /** 跳跃（走 §8.2 的蓄力通道）。 */
        Jump = 1U,

        /** 冲刺 / 加速。 */
        Sprint = 2U,

        /** 瞬发冲刺 act。 */
        Dash = 4U,

        /** 强制位移通道（§10.5 的击飞 / 技能）。 */
        Forced = 8U,
    };

    [[nodiscard]] constexpr bool HasIntentButton(std::uint16_t InButtons, IntentButton InButton) noexcept
    {
        return (InButtons & static_cast<std::uint16_t>(InButton)) != 0U;
    }

    [[nodiscard]] constexpr std::uint16_t WithIntentButton(std::uint16_t InButtons, IntentButton InButton) noexcept
    {
        return static_cast<std::uint16_t>(InButtons | static_cast<std::uint16_t>(InButton));
    }

    /** 意图默认优先级；档位常量（LOW / NORMAL / HIGH）的唯一出处是 @ref Authority.h。 */
    inline constexpr std::int32_t IntentPriorityNormal{0};

    /**
     * @brief 运动意图（规范名 `MotionIntent`）。
     *
     * 字段顺序与显式 @c Reserved 一起把尺寸钉在 64 字节、无隐式填充，因此可以整块比较与序列化。
     */
    struct MotionIntent
    {
        /** 期望方向 X（内核系，Z 上），宿主已完成参照系变换；零向量表示无方向意图。 */
        double DesiredDirX{0.0};

        /** 期望方向 Y。 */
        double DesiredDirY{0.0};

        /** 期望方向 Z。 */
        double DesiredDirZ{0.0};

        /** 期望速率，单位 m/s；负值无意义，按 0 参与计算。 */
        double DesiredSpeedMps{0.0};

        /** 期望偏航角速度，单位 rad/s，有符号；0 表示不请求转向。 */
        double TurnRateRadPerSec{0.0};

        /** 提交 tick 序号；同优先级时的第二排序键。 */
        std::uint64_t TimestampTicks{0U};

        /** 蓄力量，0–255 映射到 [0, 1]；与 @ref InputSnapshot::Charge 同刻度。 */
        std::uint8_t Charge{0U};

        /** 来源，取值见 @ref IntentSource。 */
        std::uint8_t Source{static_cast<std::uint8_t>(IntentSource::Player)};

        /** @ref IntentButton 位掩码。 */
        std::uint16_t Buttons{0U};

        /** 优先级，越高越先；全 int32 有效（与 @ref AuthorityGrant::Priority 同刻度）。 */
        std::int32_t Priority{IntentPriorityNormal};

        /** 显式保留字段：把尺寸补到 64 字节，避免隐式尾填充。 */
        std::int32_t Reserved0{0};

        std::int32_t Reserved1{0};
    };

    static_assert(Math::HasSizeAndAlign<MotionIntent, 64U, 8U>(),
                  "运动意图必须是 64 字节，按 8 字节对齐，便于回放与报文");
    static_assert(offsetof(MotionIntent, DesiredDirX) == 0U, "字段偏移被冻结");
    static_assert(offsetof(MotionIntent, DesiredSpeedMps) == 24U, "字段偏移被冻结");
    static_assert(offsetof(MotionIntent, TurnRateRadPerSec) == 32U, "字段偏移被冻结");
    static_assert(offsetof(MotionIntent, TimestampTicks) == 40U, "字段偏移被冻结");
    static_assert(offsetof(MotionIntent, Charge) == 48U, "字段偏移被冻结");
    static_assert(offsetof(MotionIntent, Source) == 49U, "字段偏移被冻结");
    static_assert(offsetof(MotionIntent, Buttons) == 50U, "字段偏移被冻结");
    static_assert(offsetof(MotionIntent, Priority) == 52U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<MotionIntent>(), "运动意图必须可平凡复制且标准布局");

    /** @return 按规范化顺序（priority 降序、timestamp 升序、source 升序）的比较结果：左是否应排在右之前。 */
    [[nodiscard]] constexpr bool IntentSortsBefore(const MotionIntent& InLeft, const MotionIntent& InRight) noexcept
    {
        if (InLeft.Priority != InRight.Priority)
        {
            return InLeft.Priority > InRight.Priority;
        }
        if (InLeft.TimestampTicks != InRight.TimestampTicks)
        {
            return InLeft.TimestampTicks < InRight.TimestampTicks;
        }
        return static_cast<std::uint8_t>(InLeft.Source) < static_cast<std::uint8_t>(InRight.Source);
    }
}  // namespace Cbl::Kernel::Locomotion
