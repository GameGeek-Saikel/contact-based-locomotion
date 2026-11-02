// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Serialization.h
 * @brief 动画运行时状态的小端二进制读写工具。
 *
 * 只用于本机回放/回滚快照；跨平台字节序固定为 little-endian，写入 float 的位模式。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace Cbl::Anim
{
    class ByteWriter
    {
    public:
        explicit ByteWriter(std::vector<std::uint8_t>& InOutBuffer) noexcept
            : Buffer(InOutBuffer)
        {
        }

        void U8(std::uint8_t InValue) { Buffer.push_back(InValue); }

        void Bool(bool InValue) { Buffer.push_back(InValue ? 1U : 0U); }

        void U32(std::uint32_t InValue)
        {
            Buffer.push_back(static_cast<std::uint8_t>(InValue & 0xFFU));
            Buffer.push_back(static_cast<std::uint8_t>((InValue >> 8U) & 0xFFU));
            Buffer.push_back(static_cast<std::uint8_t>((InValue >> 16U) & 0xFFU));
            Buffer.push_back(static_cast<std::uint8_t>((InValue >> 24U) & 0xFFU));
        }

        void I32(std::int32_t InValue) { U32(static_cast<std::uint32_t>(InValue)); }

        void F32(float InValue)
        {
            std::uint32_t bits{0U};
            static_assert(sizeof(bits) == sizeof(InValue), "float 必须为 32 位");
            std::memcpy(&bits, &InValue, sizeof(bits));
            U32(bits);
        }

        void Bytes(const void* InData, std::size_t InSize)
        {
            if ((InData == nullptr) || (InSize == 0U))
            {
                return;
            }
            const auto* bytes{static_cast<const std::uint8_t*>(InData)};
            Buffer.insert(Buffer.end(), bytes, bytes + InSize);
        }

    private:
        std::vector<std::uint8_t>& Buffer;
    };

    class ByteReader
    {
    public:
        ByteReader(const std::uint8_t* InData, std::size_t InSize) noexcept
            : Data(InData),
              Size(InSize)
        {
        }

        [[nodiscard]] bool Ok() const noexcept { return Valid; }

        [[nodiscard]] bool U8(std::uint8_t& OutValue) noexcept
        {
            if (!Has(1U))
            {
                return false;
            }
            OutValue = Data[Offset++];
            return true;
        }

        [[nodiscard]] bool Bool(bool& OutValue) noexcept
        {
            std::uint8_t value{0U};
            if (!U8(value))
            {
                return false;
            }
            OutValue = value != 0U;
            return true;
        }

        [[nodiscard]] bool U32(std::uint32_t& OutValue) noexcept
        {
            if (!Has(4U))
            {
                return false;
            }
            OutValue = static_cast<std::uint32_t>(Data[Offset]) |
                       (static_cast<std::uint32_t>(Data[Offset + 1U]) << 8U) |
                       (static_cast<std::uint32_t>(Data[Offset + 2U]) << 16U) |
                       (static_cast<std::uint32_t>(Data[Offset + 3U]) << 24U);
            Offset += 4U;
            return true;
        }

        [[nodiscard]] bool I32(std::int32_t& OutValue) noexcept
        {
            std::uint32_t value{0U};
            if (!U32(value))
            {
                return false;
            }
            OutValue = static_cast<std::int32_t>(value);
            return true;
        }

        [[nodiscard]] bool F32(float& OutValue) noexcept
        {
            std::uint32_t bits{0U};
            if (!U32(bits))
            {
                return false;
            }
            std::memcpy(&OutValue, &bits, sizeof(bits));
            return true;
        }

        [[nodiscard]] bool Bytes(void* OutData, std::size_t InSize) noexcept
        {
            if (!Has(InSize))
            {
                return false;
            }
            if ((OutData != nullptr) && (InSize > 0U))
            {
                std::memcpy(OutData, Data + Offset, InSize);
            }
            Offset += InSize;
            return true;
        }

        [[nodiscard]] std::size_t Remaining() const noexcept { return (Offset <= Size) ? (Size - Offset) : 0U; }

    private:
        [[nodiscard]] bool Has(std::size_t InSize) noexcept
        {
            if (!Valid || (Offset > Size) || (InSize > (Size - Offset)))
            {
                Valid = false;
                return false;
            }
            return true;
        }

        const std::uint8_t* Data{nullptr};
        std::size_t Size{0U};
        std::size_t Offset{0U};
        bool Valid{true};
    };
}  // namespace Cbl::Anim
