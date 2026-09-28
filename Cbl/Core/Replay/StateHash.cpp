// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file StateHash.cpp
 * @brief 状态与回放帧的序列化、反序列化与哈希实现。
 */

#include <Cbl/Core/Replay/StateHash.h>

#include <cstddef>
#include <cstdint>

#include <Cbl/Math/Detail/ByteOrder.h>
#include <Cbl/Math/Scalars.h>
#include <Cbl/Core/Replay/HashBytes.h>
#include <Cbl/Core/Replay/ReplayFrame.h>

namespace Cbl::Kernel::Replay
{
    using Math::Detail::ReadLittleEndian;
    using Math::Detail::ToUnsignedBits;
    using Math::Detail::WriteLittleEndian;

    bool SerializeState(const Physics::CanonicalState& InState, std::uint8_t* OutBytes, std::size_t InCapacity) noexcept
    {
        if ((OutBytes == nullptr) || (InCapacity < StateSerializedSize))
        {
            return false;
        }

        std::size_t offset{0U};
        WriteLittleEndian(ToUnsignedBits(cnl::to_rep<Math::PositionScalar>{}(InState.PositionX)), 8U, OutBytes, offset);
        WriteLittleEndian(ToUnsignedBits(cnl::to_rep<Math::PositionScalar>{}(InState.PositionY)), 8U, OutBytes, offset);
        WriteLittleEndian(ToUnsignedBits(cnl::to_rep<Math::PositionScalar>{}(InState.PositionZ)), 8U, OutBytes, offset);
        WriteLittleEndian(ToUnsignedBits(cnl::to_rep<Math::SpeedScalar>{}(InState.Speed)), 4U, OutBytes, offset);
        WriteLittleEndian(ToUnsignedBits(cnl::to_rep<Math::YawRateScalar>{}(InState.YawRate)), 4U, OutBytes, offset);
        WriteLittleEndian(
            static_cast<std::uint64_t>(cnl::to_rep<Math::MassScalar>{}(InState.MassGram)), 4U, OutBytes, offset);
        WriteLittleEndian(static_cast<std::uint64_t>(InState.Flags), 4U, OutBytes, offset);
        WriteLittleEndian(
            ToUnsignedBits(cnl::to_rep<Math::DirectionAxisScalar>{}(InState.DirectionX)), 2U, OutBytes, offset);
        WriteLittleEndian(
            ToUnsignedBits(cnl::to_rep<Math::DirectionAxisScalar>{}(InState.DirectionY)), 2U, OutBytes, offset);
        WriteLittleEndian(
            ToUnsignedBits(cnl::to_rep<Math::DirectionAxisScalar>{}(InState.DirectionZ)), 2U, OutBytes, offset);
        // 保留字段只用于吸收对齐空洞，不是状态。恒写 0，宿主留下的填充垃圾就无法改变哈希。
        WriteLittleEndian(0U, 2U, OutBytes, offset);
        return offset == StateSerializedSize;
    }

    std::uint64_t HashState(const Physics::CanonicalState& InState, std::uint64_t InSeed) noexcept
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
}  // namespace Cbl::Kernel::Replay
