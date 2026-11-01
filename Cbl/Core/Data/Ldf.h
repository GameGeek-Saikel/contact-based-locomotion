// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Ldf.h
 * @brief **LDF（Locomotion Description Format，规范 §15.4）**：schema、加载期校验与**二进制烘焙**。
 *
 * 规范把 LDF 分成三层：编辑阶段（JSON，可 diff）、烘焙阶段（宿主原生表）、运行阶段（只读表）。
 * 内核只承担其中**与宿主无关**的部分：
 *
 *   * @ref LdfDocument —— **数据模型**（模式 / 转向约束 / 冲量档 / 介质），全部是 §3 命名契约里的
 *     结构体本身，不新造一套"文档专用"类型；
 *   * @ref ValidateLdfDocument —— **加载期校验**（§15.4 保证 4）：版本、容量、逐条取值范围，
 *     以及 §9.6 的四条牵引校验（复用 @ref Locomotion::ValidateLocomotionPattern）；
 *   * @ref WriteLdfDocument / @ref ReadLdfDocument —— **二进制烘焙**：带魔数 / 版本 / 长度 / XXH64
 *     校验的定长块，**刻意不引入 JSON 依赖**（JSON 属编辑阶段，由宿主工具负责）。
 *
 * 单位统一 SI、字段名沿用 §3（保证 1、2）；可选字段显式声明（保证 3）。
 */

#pragma once

#include <Cbl/Core/Locomotion/ImpulseProfile.h>
#include <Cbl/Core/Locomotion/LocomotionPattern.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Math/Detail/PodTraits.h>

#include <cstddef>
#include <cstdint>

namespace Cbl::Kernel::Data
{
    /** LDF schema 版本（规范 §15.4 的 @c schemaVersion）。 */
    inline constexpr std::uint16_t LdfSchemaVersion{1U};

    inline constexpr std::uint32_t MaxLdfPatterns{8U};

    inline constexpr std::uint32_t MaxLdfTurns{8U};

    inline constexpr std::uint32_t MaxLdfProfiles{16U};

    inline constexpr std::uint32_t MaxLdfMedia{8U};

    /** @ref LdfValidation::Flags 的位。 */
    enum class LdfFlag : std::uint32_t
    {
        None = 0U,

        /** @c SchemaVersion 不是本实现认识的版本（**必须拒绝**，规范 §15.4 版本字段）。 */
        VersionMismatch = 1U << 0U,

        PatternCountOutOfRange = 1U << 1U,

        TurnCountOutOfRange = 1U << 2U,

        ProfileCountOutOfRange = 1U << 3U,

        MediumCountOutOfRange = 1U << 4U,

        /** 第 @ref LdfValidation::Index 条模式未通过 §9.6 的四条牵引校验。 */
        PatternInvalid = 1U << 5U,

        /** 第 @ref LdfValidation::Index 条介质的参数非法（NaN / 负密度 / 负阻尼）。 */
        MediumInvalid = 1U << 6U,

        /** 第 @ref LdfValidation::Index 条冲量档的参数非法（NaN / 负力 / 负时间）。 */
        ProfileInvalid = 1U << 7U,
    };

    [[nodiscard]] constexpr bool HasLdfFlag(std::uint32_t InFlags, LdfFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 一份 LDF 文档（规范 §15.4 的 @c LdfDocument）。
     *
     * 数组容量是**加载期上限**：超过即 @c *CountOutOfRange，不静默截断。
     */
    struct LdfDocument
    {
        std::uint16_t SchemaVersion{LdfSchemaVersion};

        std::uint16_t Reserved0{0U};

        std::uint32_t PatternCount{0U};

        std::uint32_t TurnCount{0U};

        std::uint32_t ProfileCount{0U};

        std::uint32_t MediumCount{0U};

        /** 该文档描述的角色质量，单位 kg；§9.6 校验 1–3 用。 */
        double MassKilograms{80.0};

        /**
         * 全部发力点的 @c ΣF_max，单位 N；§9.6 校验 4 用。
         *
         * @c 0 表示"由各模式的 @c FMaxNewtons 之和推出"（见 @ref ValidateLdfDocument）。
         */
        double ThrustSumNewtons{0.0};

        Locomotion::TurnConstraint Turns[MaxLdfTurns]{};

        Locomotion::ImpulseProfile Profiles[MaxLdfProfiles]{};

        Locomotion::LocomotionPattern Patterns[MaxLdfPatterns]{};

        Physics::MediumResponse Media[MaxLdfMedia]{};

        std::uint32_t Reserved1{0U};
    };

    static_assert(Math::IsPodContract<LdfDocument>(), "LDF 文档必须可平凡复制且标准布局");

    /** @ref ValidateLdfDocument 的结果：首个失败项的位与下标。 */
    struct LdfValidation
    {
        /** @ref LdfFlag 的位或；0 = 全部通过。 */
        std::uint32_t Flags{0U};

        /** 首个失败条目的下标（计数越界时为越界后的第一个下标）。 */
        std::uint32_t Index{0U};
    };

    /**
     * @brief 加载期校验（规范 §15.4 保证 4）。
     *
     * 顺序：版本 → 四个容量 → 逐条模式（§9.6）→ 逐条介质 → 逐条冲量档。首个失败即返回。
     */
    [[nodiscard]] LdfValidation ValidateLdfDocument(const LdfDocument& InDocument) noexcept;

    /** 二进制块头部字节数（魔数 8 + 版本 2 + 保留 2 + 载荷长度 4 + 载荷 XXH64 8 + 保留 8）。 */
    inline constexpr std::size_t LdfHeaderBytes{32U};

    /** @return 烘焙 @p InDocument 所需的字节数。 */
    [[nodiscard]] std::size_t MeasureLdfDocument(const LdfDocument& InDocument) noexcept;

    /** @brief 烘焙为字节块；@p InCapacity 不足或校验未通过时返回 false 且不写。 */
    [[nodiscard]] bool WriteLdfDocument(const LdfDocument& InDocument,
                                        std::uint8_t* OutBytes,
                                        std::size_t InCapacity) noexcept;

    /** @brief 从字节块读回并校验；魔数 / 版本 / 长度 / XXH64 任一不符即失败。 */
    [[nodiscard]] bool ReadLdfDocument(const std::uint8_t* InBytes,
                                       std::size_t InSize,
                                       LdfDocument& OutDocument) noexcept;
}  // namespace Cbl::Kernel::Data
