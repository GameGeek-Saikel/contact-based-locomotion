// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReplayFrame.h
 * @brief 回放帧：每 tick 一条输入 + 状态哈希。
 *
 * 内核不做文件 IO：读写由宿主或测试工具负责。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <Cbl/Core/Locomotion/InputSnapshot.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Replay
{
    struct ReplayFrame
    {
        std::uint64_t TickIndex{0};

        Locomotion::InputSnapshot Input{};

        /** 该 tick 结束时规范化状态的折叠哈希。 */
        std::uint64_t StateHash{0};
    };

    inline constexpr std::size_t ReplayFrameSerializedSize{24U};

    /**
     * @note 帧按定长写出，宿主才能按固定跨度定位；下面两条断言把序列化尺寸、内存尺寸与帧长绑在一起。
     */
    static_assert(ReplayFrameSerializedSize == sizeof(ReplayFrame),
                  "序列化字节数必须等于回放帧的尺寸，否则定长跨度会错位");
    static_assert(sizeof(ReplayFrame) == 24U, "回放帧必须是 24 字节，保证帧长固定");
    static_assert(Math::IsPodContract<ReplayFrame>(), "回放帧必须可平凡复制且标准布局");

    /** @param InCapacity 必须不小于 @ref ReplayFrameSerializedSize。 */
    [[nodiscard]] bool SerializeReplayFrame(const ReplayFrame& InFrame,
                                            std::uint8_t* OutBytes,
                                            std::size_t InCapacity) noexcept;

    /**
     * @param InSize 必须不小于 @ref ReplayFrameSerializedSize。
     * @param OutFrame 读出的帧；失败时保持不变。
     */
    [[nodiscard]] bool DeserializeReplayFrame(const std::uint8_t* InBytes,
                                              std::size_t InSize,
                                              ReplayFrame& OutFrame) noexcept;
}  // namespace Cbl::Kernel::Replay
