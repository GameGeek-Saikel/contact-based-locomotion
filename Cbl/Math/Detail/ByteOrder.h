// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ByteOrder.h
 * @brief 显式小端读写：交换格式与内存布局、主机字节序解耦。
 *
 * 不用 @c memcpy 直接搬结构体生成字节流：隐式填充会被写进哈希，同一逻辑内容在不同编译器下就不再逐位相同。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace Cbl::Kernel::Math::Detail
{
    /** @return 同宽位模式；统一用 64 位承载，便于后续移位。 */
    template<class T> [[nodiscard]] constexpr std::uint64_t ToUnsignedBits(T InValue) noexcept
    {
        return static_cast<std::uint64_t>(static_cast<std::make_unsigned_t<T>>(InValue));
    }

    /**
     * @param OutBytes 自 @p InOutOffset 起至少 @p InWidth 字节可写。
     * @param InOutOffset 写入起点，写出后前移 @p InWidth。
     */
    inline void WriteLittleEndian(std::uint64_t InValue,
                                  std::uint32_t InWidth,
                                  std::uint8_t* OutBytes,
                                  std::size_t& InOutOffset) noexcept
    {
        for (std::uint32_t index = 0U; index < InWidth; ++index)
        {
            OutBytes[InOutOffset] = static_cast<std::uint8_t>((InValue >> (8U * index)) & 0xFFU);
            ++InOutOffset;
        }
    }

    /**
     * @param InBytes 自 @p InOutOffset 起至少 @p InWidth 字节可读。
     * @param InOutOffset 读取起点，读出后前移 @p InWidth。
     * @return 读到的值，高位补 0。
     */
    [[nodiscard]] inline std::uint64_t ReadLittleEndian(const std::uint8_t* InBytes,
                                                        std::uint32_t InWidth,
                                                        std::size_t& InOutOffset) noexcept
    {
        std::uint64_t value{0U};
        for (std::uint32_t index = 0U; index < InWidth; ++index)
        {
            value |= static_cast<std::uint64_t>(InBytes[InOutOffset]) << (8U * index);
            ++InOutOffset;
        }
        return value;
    }
}  // namespace Cbl::Kernel::Math::Detail
