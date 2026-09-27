// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Cnl.h
 * @brief CNL（Compositional Numeric Library，Boost 1.0 许可）的封装与内核标量别名。
 *
 * 手册的「第三方库封装」要求：第三方头文件只在包装层出现，其余内核代码只使用本文件的
 * 别名，不直接依赖 CNL 的拼写。第三方头在关闭异常的构建里会报 /W4 警告，因此这里用
 * 诊断抑制包住包含。
 *
 * 量子全部取 2 的幂（规范附录 A）：位置 1/4096 m、速率 1/65536 m/s、方向 Q0.15、
 * 角速度 1/65536 rad/s。2 的幂使定点与浮点之间的换算在反量化方向逐位无损。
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

namespace Cbl::Kernel::Numeric
{
    /** 位置：1/4096 m 量子，64 位承载，全域恒定分辨率。 */
    using PositionScalar = cnl::scaled_integer<std::int64_t, cnl::power<-12>>;

    /** 速率：1/65536 m/s 量子，32 位承载。 */
    using SpeedScalar = cnl::scaled_integer<std::int32_t, cnl::power<-16>>;

    /** 方向单轴：Q0.15，16 位承载。 */
    using DirectionAxisScalar = cnl::scaled_integer<std::int16_t, cnl::power<-15>>;

    /** 角速度：1/65536 rad/s 量子，32 位承载。 */
    using YawRateScalar = cnl::scaled_integer<std::int32_t, cnl::power<-16>>;

    /** 质量：1 g 量子，32 位无符号承载。 */
    using MassScalar = cnl::scaled_integer<std::uint32_t, cnl::power<0>>;

    /** 冲量：1/65536 kg·m/s 量子，32 位承载。 */
    using ImpulseScalar = cnl::scaled_integer<std::int32_t, cnl::power<-16>>;

    /** 功率：1/1024 W 量子，32 位承载。 */
    using PowerScalar = cnl::scaled_integer<std::int32_t, cnl::power<-10>>;

    // 工位层（tick 内的中间计算）不使用 CNL 的弹性类型。
    //
    // 实测：elastic_scaled_integer 在从状态量子放大到更细刻度时会自动扩位，
    // 「63 位工位 + 12 位刻度放大」得到 75 位需求，超出 64 位承载上限（CNL 会触发
    // set_digits 静态断言）。因此工位层改用显式更细刻度的定标整数：
    // 保护位来自状态刻度与工位刻度的差，而不是来自弹性位数。

    /** 工位层位置：1/2^24 m，比状态层多 12 位小数保护位。 */
    using WorkingPositionScalar = cnl::scaled_integer<std::int64_t, cnl::power<-24>>;

    static_assert(sizeof(PositionScalar) == 8U, "位置必须由 64 位承载，才能在全域保持 1/4096 m 分辨率");
    static_assert(sizeof(SpeedScalar) == 4U, "速率必须由 32 位承载");
    static_assert(sizeof(DirectionAxisScalar) == 2U, "方向单轴必须由 16 位承载");
    static_assert(sizeof(WorkingPositionScalar) == 8U, "工位层位置必须保持 64 位承载");
}  // namespace Cbl::Kernel::Numeric
