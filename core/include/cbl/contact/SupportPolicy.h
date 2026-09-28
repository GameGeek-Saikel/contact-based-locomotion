// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SupportPolicy.h
 * @brief 支撑判定策略：反作用形式、坡度余弦、台阶高、皮肤厚度、去抖与去穿透（规范附录 A）。
 *
 * 内核不做三角：坡度阈值以**设计期给定的余弦** @c MaxSlopeCosRaw（Q0.15）表达，宿主或
 * 离线烘焙工具负责把角度换成余弦。所有长度都是 1/2^24 m 的定标整数，与接触契约同刻度；
 * 速率是 1/2^24 m/s。
 *
 * 默认值对齐规范附录 A：去抖 2 帧、迟滞 2 cm。设计期没有给出台阶高、皮肤厚度、坡度与
 * 去穿透速率的规范值，本文件给出工程默认并在注释中标明来源，宿主可整体覆盖。
 *
 * @warning **与原始说明的偏离（已获批准）**：@c MaxStepHeight 由 @c std::uint16_t 改为
 *          @c std::uint32_t。uint16 在 1/2^24 m 刻度下量程只有 65535/2^24 ≈ 3.9 mm，
 *          连一个脚趾台阶都表达不了（0.3 m ⇒ raw = 5,033,165；1.0 m ⇒ raw = 16,777,216）；
 *          改为 uint32 后量程 256 m，且与 @c SkinWidth / @c HysteresisDepth 同刻度。
 */

#pragma once

#include <cbl/contact/ContactTypes.h>

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace Cbl::Kernel::Contact
{
    /** 支撑判定策略；逐角色配置。 */
    struct SupportPolicy
    {
        /** 支撑反作用形式。 */
        ESupportReaction Reaction{ESupportReaction::Impulse};

        /**
         * 显式保留字段：占据 @c Reaction（1 字节）与 @c MaxSlopeCosRaw（2 字节对齐）之间的对齐空洞。
         *
         * 该空洞原为编译器的隐式填充，使 @c SupportPolicy 在垃圾背景下不逐位确定；由 B5 的
         * @c PodPadding 守卫发现。补上显式字段后**布局与尺寸完全不变**（仍 24 字节、偏移不变）。
         */
        std::uint8_t Reserved0{0U};

        /**
         * 可站立坡度的最大余弦，Q0.15（设计期给定）。
         * 0.7071（45°）⇒ raw = 23170；1.0 无法精确表示，实际最大 32767（≈0.99997）。
         */
        std::int16_t MaxSlopeCosRaw{23170};

        /**
         * 最大台阶高，1/2^24 m。
         *
         * 样例：0.3 m ⇒ raw = 5,033,165；1.0 m ⇒ raw = 16,777,216。
         * 原始说明为 @c std::uint16_t，量程只有 ≈3.9 mm，已按批准改为 @c std::uint32_t。
         */
        std::uint32_t MaxStepHeight{5033165U};

        /** 皮肤厚度，1/2^24 m；默认取探针半径的 10%（见 @ref MakeSkinWidthForRadius）。 */
        std::int32_t SkinWidth{503316};

        /** 接触去抖帧数；默认 2（规范附录 A）。 */
        std::uint32_t HysteresisSteps{2U};

        /** 迟滞深度，1/2^24 m；默认 2 cm（规范附录 A）。 */
        std::int32_t HysteresisDepth{335544};

        /** 去穿透速率上限，1/2^24 m/s；默认 4 m/s（工程默认，规范未给）。 */
        std::int32_t MaxRecoverySpeed{67108864};
    };

    /** @note 实测 24 字节、4 字节对齐。 */
    static_assert(sizeof(SupportPolicy) == 24U, "支撑策略必须是 24 字节");
    static_assert(alignof(SupportPolicy) == 4U, "支撑策略按 4 字节对齐");
    static_assert(offsetof(SupportPolicy, Reaction) == 0U, "字段序被冻结：Reaction 位于第 0 字节");
    static_assert(offsetof(SupportPolicy, Reserved0) == 1U, "字段序被冻结：Reserved0 位于第 1 字节");
    static_assert(offsetof(SupportPolicy, MaxSlopeCosRaw) == 2U, "字段序被冻结：MaxSlopeCosRaw 位于第 2 字节");
    static_assert(offsetof(SupportPolicy, MaxStepHeight) == 4U, "字段序被冻结：MaxStepHeight 位于第 4 字节");
    static_assert(offsetof(SupportPolicy, SkinWidth) == 8U, "字段序被冻结：SkinWidth 位于第 8 字节");
    static_assert(offsetof(SupportPolicy, HysteresisSteps) == 12U, "字段序被冻结：HysteresisSteps 位于第 12 字节");
    static_assert(offsetof(SupportPolicy, HysteresisDepth) == 16U, "字段序被冻结：HysteresisDepth 位于第 16 字节");
    static_assert(offsetof(SupportPolicy, MaxRecoverySpeed) == 20U, "字段序被冻结：MaxRecoverySpeed 位于第 20 字节");
    static_assert(std::is_trivially_copyable_v<SupportPolicy>, "支撑策略必须可平凡复制");
    static_assert(std::is_standard_layout_v<SupportPolicy>, "支撑策略必须是标准布局");
    // 量程说明（**不要**写成 static_assert 比较）：0.3 m ⇒ raw = 5,033,165；1.0 m ⇒ raw = 16,777,216，
    // 二者都远超 uint16 上限 65,535。这类"因类型范围恒真"的比较会被 GCC 的 -Werror=type-limits 直接
    // 拒绝编译（MSVC 不报，属于"本地过、CI 炸"），因此类型守卫改成 sizeof 断言 + 运行期读回：
    static_assert(sizeof(SupportPolicy::MaxStepHeight) == sizeof(std::uint32_t),
                  "MaxStepHeight 必须是 uint32：uint16 在 1/2^24 m 刻度下量程只有 ≈3.9 mm");
    // 运行期回归守卫见 ContactContract.SupportPolicyStepHeightRejectsUint16（量化 0.3/1.0 m → 写入 → 读回）。

    /** @return 探针半径对应的皮肤厚度（半径的 10%，整数除法）。 */
    [[nodiscard]] constexpr std::int32_t MakeSkinWidthForRadius(std::int32_t InRadiusRaw) noexcept
    {
        return InRadiusRaw / 10;
    }

    /**
     * @brief 默认支撑策略：反作用冲量、2 帧去抖、2 cm 迟滞。
     *
     * 皮肤厚度按名义探针半径 0.3 m（raw = 5,033,165）取 10% ⇒ 503,316（≈3 cm）；
     * 实际使用时请用 @ref MakeSkinWidthForRadius 按真实半径覆盖。
     */
    [[nodiscard]] constexpr SupportPolicy MakeDefaultSupportPolicy() noexcept
    {
        SupportPolicy policy{};
        policy.Reaction = ESupportReaction::Impulse;
        policy.MaxSlopeCosRaw = 23170;
        policy.MaxStepHeight = 5033165U;
        policy.SkinWidth = MakeSkinWidthForRadius(5033165);
        policy.HysteresisSteps = 2U;
        policy.HysteresisDepth = 335544;
        policy.MaxRecoverySpeed = 67108864;
        return policy;
    }
}  // namespace Cbl::Kernel::Contact
