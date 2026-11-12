// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Scalars.h
 * @brief CNL（Compositional Numeric Library，Boost 1.0 许可）的封装与内核标量别名。
 *
 * 第三方头在关闭异常的构建里会报 /W4 警告，因此用诊断抑制包住包含。
 */

#pragma once

#if defined(_MSC_VER)
#pragma warning(push, 0)
#else
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#pragma GCC diagnostic ignored "-Wpedantic"
#endif

#include <cnl/num_traits.h>
#include <cnl/overflow_integer.h>
#include <cnl/rounding_integer.h>
#include <cnl/scaled_integer.h>

#if defined(_MSC_VER)
#pragma warning(pop)
#else
#pragma GCC diagnostic pop
#endif

#include <cstdint>

namespace Cbl::Kernel::Math
{
    /** 位置：1/4096 m 量子；全域恒定分辨率。 */
    using PositionScalar = cnl::scaled_integer<std::int64_t, cnl::power<-12>>;

    /** 速率：1/65536 m/s。 */
    using SpeedScalar = cnl::scaled_integer<std::int32_t, cnl::power<-16>>;

    /** 方向单轴：Q0.15。 */
    using DirectionAxisScalar = cnl::scaled_integer<std::int16_t, cnl::power<-15>>;

    /** 角速度：1/65536 rad/s。 */
    using YawRateScalar = cnl::scaled_integer<std::int32_t, cnl::power<-16>>;

    /** 角度：1/65536 rad；与角速度同刻度，积分与差值不需要再换算。 */
    using AngleScalar = cnl::scaled_integer<std::int32_t, cnl::power<-16>>;

    /** 质量：1 g。 */
    using MassScalar = cnl::scaled_integer<std::uint32_t, cnl::power<0>>;

    /** 冲量：1/65536 kg·m/s。 */
    using ImpulseScalar = cnl::scaled_integer<std::int32_t, cnl::power<-16>>;

    /** 功率：1/1024 W。 */
    using PowerScalar = cnl::scaled_integer<std::int32_t, cnl::power<-10>>;

    // 工位层（物理步内的中间计算）不用 CNL 的弹性类型：elastic_scaled_integer 在把状态量子
    // 放大到更细刻度时会自动扩位，「63 位工位 + 12 位刻度放大」得到 75 位需求，超出 64 位承载
    // 上限并触发 set_digits 静态断言。保护位因此来自状态刻度与工位刻度的差，而不是弹性位数。

    /** 工位层位置：1/2^24 m，比状态层多 12 位小数保护位。 */
    using WorkingPositionScalar = cnl::scaled_integer<std::int64_t, cnl::power<-24>>;

    static_assert(sizeof(PositionScalar) == 8U, "位置必须由 64 位承载，才能在全域保持 1/4096 m 分辨率");
    static_assert(sizeof(SpeedScalar) == 4U, "速率必须由 32 位承载");
    static_assert(sizeof(DirectionAxisScalar) == 2U, "方向单轴必须由 16 位承载");
    static_assert(sizeof(AngleScalar) == 4U, "角度必须由 32 位承载");
    static_assert(sizeof(WorkingPositionScalar) == 8U, "工位层位置必须保持 64 位承载");
}  // namespace Cbl::Kernel::Math
