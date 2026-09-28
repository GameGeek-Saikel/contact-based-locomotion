// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TestWorlds.h
 * @brief 三种「宿主 ECS 存储形状」的测试替身，用于验证内核系统与存储无关。
 *
 * 内核不实现 ECS：实体存储由各引擎自己实现。这里用三种形状的替身世界证明
 * 同一批系统与同一批输入在不同存储形状下产出完全相同的结果：
 *   - TAosWorld     每个实体一块连续结构
 *   - TPackedWorld  按冻结的 48 字节布局紧凑打包
 *   - TChunkedWorld 每 8 个实体一块连续存储
 *
 * 三种世界都只暴露 Load / Store / GetCount，与真实 ECS 的查询读写一一对应。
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
    /** AoS：每个实体一个规范化状态。 */
    class TAosWorld
    {
    public:
        explicit TAosWorld(std::size_t InCount)
            : States(InCount)
        {
        }

        /** @return 实体数量。 */
        [[nodiscard]] std::size_t GetCount() const noexcept { return States.size(); }

        /** @return 指定实体的状态副本。 */
        [[nodiscard]] Physics::CanonicalState Load(std::size_t InIndex) const noexcept { return States[InIndex]; }

        /** 写回指定实体的状态。 */
        void Store(std::size_t InIndex, const Physics::CanonicalState& InState) noexcept { States[InIndex] = InState; }

    private:
        std::vector<Physics::CanonicalState> States;
    };

    /** 紧凑字节存储：每个实体占 sizeof(CanonicalState) 字节。 */
    class TPackedWorld
    {
    public:
        explicit TPackedWorld(std::size_t InCount)
            : Count(InCount),
              Bytes(InCount * sizeof(Physics::CanonicalState))
        {
        }

        /** @return 实体数量。 */
        [[nodiscard]] std::size_t GetCount() const noexcept { return Count; }

        /** @return 指定实体的状态副本（按冻结布局直接取整块字节）。 */
        [[nodiscard]] Physics::CanonicalState Load(std::size_t InIndex) const noexcept
        {
            // bit_cast 而非 memcpy 到类类型：CanonicalState 默认构造非平凡，GCC -Wclass-memaccess 会拒绝。
            std::array<std::uint8_t, sizeof(Physics::CanonicalState)> bytes{};
            std::memcpy(bytes.data(), Bytes.data() + (InIndex * sizeof(Physics::CanonicalState)), sizeof(bytes));
            return std::bit_cast<Physics::CanonicalState>(bytes);
        }

        /** 写回指定实体的状态。 */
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

    /** 分块存储：每 8 个实体一块连续存储。 */
    class TChunkedWorld
    {
    public:
        /** 块大小。 */
        static constexpr std::size_t ChunkSize{8U};

        explicit TChunkedWorld(std::size_t InCount)
            : Count(InCount),
              Chunks((InCount + ChunkSize - 1U) / ChunkSize)
        {
        }

        /** @return 实体数量。 */
        [[nodiscard]] std::size_t GetCount() const noexcept { return Count; }

        /** @return 指定实体的状态副本。 */
        [[nodiscard]] Physics::CanonicalState Load(std::size_t InIndex) const noexcept
        {
            return Chunks[InIndex / ChunkSize][InIndex % ChunkSize];
        }

        /** 写回指定实体的状态。 */
        void Store(std::size_t InIndex, const Physics::CanonicalState& InState) noexcept
        {
            Chunks[InIndex / ChunkSize][InIndex % ChunkSize] = InState;
        }

    private:
        std::size_t Count;
        std::vector<std::array<Physics::CanonicalState, ChunkSize>> Chunks;
    };
}  // namespace Cbl::Tests
