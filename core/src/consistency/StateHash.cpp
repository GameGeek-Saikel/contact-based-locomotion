// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file StateHash.cpp
 * @brief 状态序列化与哈希的实现。
 */

#include <cbl/consistency/StateHash.h>

#include <cbl/consistency/HashBytes.h>
#include <cbl/consistency/ReplayLog.h>
#include <cbl/numeric/Cnl.h>

#include <cstddef>
#include <cstdint>

namespace
{
    /** @return 有符号值的小端字节，按补码写出。 */
    template<class TValue> [[nodiscard]] std::uint64_t ToUnsignedBits(TValue InValue) noexcept
    {
        return static_cast<std::uint64_t>(static_cast<std::make_unsigned_t<TValue>>(InValue));
    }

    /** 把低 InWidth 字节以小端写入。 */
    void WriteLittleEndian(std::uint64_t InValue,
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

    /** 以小端读回 InWidth 字节。 */
    [[nodiscard]] std::uint64_t ReadLittleEndian(const std::uint8_t* InBytes,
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
}  // namespace

namespace Cbl::Kernel::Consistency
{
    bool SerializeState(const State::CanonicalState& InState, std::uint8_t* OutBytes, std::size_t InCapacity) noexcept
    {
        if ((OutBytes == nullptr) || (InCapacity < StateSerializedSize))
        {
            return false;
        }

        std::size_t offset{0U};
        WriteLittleEndian(
            ToUnsignedBits(cnl::to_rep<Numeric::PositionScalar>{}(InState.PositionX)), 8U, OutBytes, offset);
        WriteLittleEndian(
            ToUnsignedBits(cnl::to_rep<Numeric::PositionScalar>{}(InState.PositionY)), 8U, OutBytes, offset);
        WriteLittleEndian(
            ToUnsignedBits(cnl::to_rep<Numeric::PositionScalar>{}(InState.PositionZ)), 8U, OutBytes, offset);
        WriteLittleEndian(ToUnsignedBits(cnl::to_rep<Numeric::SpeedScalar>{}(InState.Speed)), 4U, OutBytes, offset);
        WriteLittleEndian(ToUnsignedBits(cnl::to_rep<Numeric::YawRateScalar>{}(InState.YawRate)), 4U, OutBytes, offset);
        WriteLittleEndian(
            static_cast<std::uint64_t>(cnl::to_rep<Numeric::MassScalar>{}(InState.MassGram)), 4U, OutBytes, offset);
        WriteLittleEndian(static_cast<std::uint64_t>(InState.Flags), 4U, OutBytes, offset);
        WriteLittleEndian(
            ToUnsignedBits(cnl::to_rep<Numeric::DirectionAxisScalar>{}(InState.DirectionX)), 2U, OutBytes, offset);
        WriteLittleEndian(
            ToUnsignedBits(cnl::to_rep<Numeric::DirectionAxisScalar>{}(InState.DirectionY)), 2U, OutBytes, offset);
        WriteLittleEndian(
            ToUnsignedBits(cnl::to_rep<Numeric::DirectionAxisScalar>{}(InState.DirectionZ)), 2U, OutBytes, offset);
        WriteLittleEndian(ToUnsignedBits(InState.Reserved), 2U, OutBytes, offset);
        return offset == StateSerializedSize;
    }

    std::uint64_t HashState(const State::CanonicalState& InState, std::uint64_t InSeed) noexcept
    {
        std::uint8_t bytes[StateSerializedSize]{};
        if (!SerializeState(InState, bytes, sizeof(bytes)))
        {
            return InSeed;
        }
        return HashBytes(bytes, sizeof(bytes), InSeed);
    }

    bool SerializeReplayFrame(const ReplayFrame& InFrame, std::uint8_t* OutBytes, std::size_t InCapacity) noexcept
    {
        if ((OutBytes == nullptr) || (InCapacity < ReplayFrameSerializedSize))
        {
            return false;
        }

        std::size_t offset{0U};
        WriteLittleEndian(InFrame.TickIndex, 8U, OutBytes, offset);

        const std::uint16_t buttons{InFrame.Input.Buttons};
        OutBytes[offset++] = static_cast<std::uint8_t>(InFrame.Input.MoveX);
        OutBytes[offset++] = static_cast<std::uint8_t>(InFrame.Input.MoveY);
        WriteLittleEndian(ToUnsignedBits(InFrame.Input.LookYaw), 2U, OutBytes, offset);
        OutBytes[offset++] = InFrame.Input.Charge;
        OutBytes[offset++] = InFrame.Input.Reserved;
        WriteLittleEndian(buttons, 2U, OutBytes, offset);

        WriteLittleEndian(InFrame.StateHash, 8U, OutBytes, offset);
        return offset == ReplayFrameSerializedSize;
    }

    bool DeserializeReplayFrame(const std::uint8_t* InBytes, std::size_t InSize, ReplayFrame& OutFrame) noexcept
    {
        if ((InBytes == nullptr) || (InSize < ReplayFrameSerializedSize))
        {
            return false;
        }

        std::size_t offset{0U};
        ReplayFrame frame{};
        frame.TickIndex = ReadLittleEndian(InBytes, 8U, offset);
        frame.Input.MoveX = static_cast<std::int8_t>(InBytes[offset++]);
        frame.Input.MoveY = static_cast<std::int8_t>(InBytes[offset++]);
        frame.Input.LookYaw = static_cast<std::int16_t>(ReadLittleEndian(InBytes, 2U, offset));
        frame.Input.Charge = InBytes[offset++];
        frame.Input.Reserved = InBytes[offset++];
        frame.Input.Buttons = static_cast<std::uint16_t>(ReadLittleEndian(InBytes, 2U, offset));
        frame.StateHash = ReadLittleEndian(InBytes, 8U, offset);

        OutFrame = frame;
        return offset == ReplayFrameSerializedSize;
    }
}  // namespace Cbl::Kernel::Consistency
