// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TestWorlds.h
 * @brief 三种宿主 ECS 存储形状的测试替身，用于验证内核系统与存储无关。
 *
 * 三种世界都只暴露 Load / Store / GetCount，同一批系统在三种存储形状下必须产出相同结果。
 */

#pragma once

#include <Cbl/Tests/KernelAliases.h>

#include <Cbl/Core/Physics/CanonicalState.h>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace Cbl::Tests
{
    class TAosWorld
    {
    public:
        explicit TAosWorld(std::size_t InCount)
            : States(InCount)
        {
        }

        [[nodiscard]] std::size_t GetCount() const noexcept { return States.size(); }

        [[nodiscard]] Physics::CanonicalState Load(std::size_t InIndex) const noexcept { return States[InIndex]; }

        void Store(std::size_t InIndex, const Physics::CanonicalState& InState) noexcept { States[InIndex] = InState; }

    private:
        std::vector<Physics::CanonicalState> States;
    };

    class TPackedWorld
    {
    public:
        explicit TPackedWorld(std::size_t InCount)
            : Count(InCount),
              Bytes(InCount * sizeof(Physics::CanonicalState))
        {
        }

        [[nodiscard]] std::size_t GetCount() const noexcept { return Count; }

        [[nodiscard]] Physics::CanonicalState Load(std::size_t InIndex) const noexcept
        {
            // bit_cast 而非 memcpy 到类类型：CanonicalState 默认构造非平凡，GCC -Wclass-memaccess 会拒绝。
            std::array<std::uint8_t, sizeof(Physics::CanonicalState)> bytes{};
            std::memcpy(bytes.data(), Bytes.data() + (InIndex * sizeof(Physics::CanonicalState)), sizeof(bytes));
            return std::bit_cast<Physics::CanonicalState>(bytes);
        }

        void Store(std::size_t InIndex, const Physics::CanonicalState& InState) noexcept
        {
            // bit_cast 而非 memcpy 读取类类型：内核 POD 默认构造非平凡，统一走 bit_cast。
            using StateBytes = std::array<std::uint8_t, sizeof(Physics::CanonicalState)>;
            const StateBytes bytes{std::bit_cast<StateBytes>(InState)};
            std::memcpy(Bytes.data() + (InIndex * sizeof(Physics::CanonicalState)), bytes.data(), sizeof(bytes));
        }

    private:
        std::size_t Count;
        std::vector<std::uint8_t> Bytes;
    };

    class TChunkedWorld
    {
    public:
        static constexpr std::size_t ChunkSize{8U};

        explicit TChunkedWorld(std::size_t InCount)
            : Count(InCount),
              Chunks((InCount + ChunkSize - 1U) / ChunkSize)
        {
        }

        [[nodiscard]] std::size_t GetCount() const noexcept { return Count; }

        [[nodiscard]] Physics::CanonicalState Load(std::size_t InIndex) const noexcept
        {
            return Chunks[InIndex / ChunkSize][InIndex % ChunkSize];
        }

        void Store(std::size_t InIndex, const Physics::CanonicalState& InState) noexcept
        {
            Chunks[InIndex / ChunkSize][InIndex % ChunkSize] = InState;
        }

    private:
        std::size_t Count;
        std::vector<std::array<Physics::CanonicalState, ChunkSize>> Chunks;
    };
}  // namespace Cbl::Tests
