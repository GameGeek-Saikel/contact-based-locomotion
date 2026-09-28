// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReplayLog.h
 * @brief 回放帧：每 tick 一条输入 + 状态哈希，供回放校验与黄金向量使用。
 *
 * 帧的序列化同样是显式字段序 + 小端（24 字节），可以在不同平台之间比较。
 * 内核不做文件 IO：读写由宿主或测试工具负责。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <Cbl/Core/Locomotion/Input.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Replay
{
    /** 一条回放帧。 */
    struct ReplayFrame
    {
        /** tick 序号。 */
        std::uint64_t TickIndex{0};

        /** 该 tick 的量化输入快照。 */
        Locomotion::InputSnapshot Input{};

        /** 该 tick 结束时规范化状态的折叠哈希。 */
        std::uint64_t StateHash{0};
    };

    /** 回放帧的序列化字节数。 */
    inline constexpr std::size_t ReplayFrameSerializedSize{24U};

    /**
     * @note 序列化尺寸必须与内存尺寸相等：帧按定长 ReplayFrameSerializedSize 写出，
     *       宿主才能按固定跨度定位。下面第一条断言把两个常量绑在一起，
     *       第二条锁定帧长本身，改任何一个都会先在这两条上失败。
     */
    static_assert(ReplayFrameSerializedSize == sizeof(ReplayFrame),
                  "序列化字节数必须等于回放帧的尺寸，否则定长跨度会错位");
    static_assert(sizeof(ReplayFrame) == 24U, "回放帧必须是 24 字节，保证帧长固定");
    static_assert(Math::IsPodContract<ReplayFrame>(), "回放帧必须可平凡复制且标准布局");

    /**
     * @brief 把回放帧写成小端字节。
     *
     * @param InFrame 回放帧。
     * @param OutBytes 输出缓冲区。
     * @param InCapacity 输出缓冲区容量，必须不小于 ReplayFrameSerializedSize。
     * @return 容量足够时返回 true。
     */
    [[nodiscard]] bool SerializeReplayFrame(const ReplayFrame& InFrame,
                                            std::uint8_t* OutBytes,
                                            std::size_t InCapacity) noexcept;

    /**
     * @brief 从小端字节读出一条回放帧。
     *
     * @param InBytes 输入缓冲区。
     * @param InSize 输入字节数，必须不小于 ReplayFrameSerializedSize。
     * @param OutFrame 读出的帧；失败时保持不变。
     * @return 成功时返回 true。
     */
    [[nodiscard]] bool DeserializeReplayFrame(const std::uint8_t* InBytes,
                                              std::size_t InSize,
                                              ReplayFrame& OutFrame) noexcept;
}  // namespace Cbl::Kernel::Replay
