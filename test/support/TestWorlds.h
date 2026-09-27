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

#include <cbl/state/CanonicalState.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace Cbl::Kernel::Tests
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
        [[nodiscard]] State::CanonicalState Load(std::size_t InIndex) const noexcept { return States[InIndex]; }

        /** 写回指定实体的状态。 */
        void Store(std::size_t InIndex, const State::CanonicalState& InState) noexcept { States[InIndex] = InState; }

    private:
        std::vector<State::CanonicalState> States;
    };

    /** 紧凑字节存储：每个实体占 sizeof(CanonicalState) 字节。 */
    class TPackedWorld
    {
    public:
        explicit TPackedWorld(std::size_t InCount)
            : Count(InCount),
              Bytes(InCount * sizeof(State::CanonicalState))
        {
        }

        /** @return 实体数量。 */
        [[nodiscard]] std::size_t GetCount() const noexcept { return Count; }

        /** @return 指定实体的状态副本（按冻结布局直接取整块字节）。 */
        [[nodiscard]] State::CanonicalState Load(std::size_t InIndex) const noexcept
        {
            State::CanonicalState state{};
            std::memcpy(&state, Bytes.data() + (InIndex * sizeof(State::CanonicalState)), sizeof(state));
            return state;
        }

        /** 写回指定实体的状态。 */
        void Store(std::size_t InIndex, const State::CanonicalState& InState) noexcept
        {
            std::memcpy(Bytes.data() + (InIndex * sizeof(State::CanonicalState)), &InState, sizeof(InState));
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
        [[nodiscard]] State::CanonicalState Load(std::size_t InIndex) const noexcept
        {
            return Chunks[InIndex / ChunkSize][InIndex % ChunkSize];
        }

        /** 写回指定实体的状态。 */
        void Store(std::size_t InIndex, const State::CanonicalState& InState) noexcept
        {
            Chunks[InIndex / ChunkSize][InIndex % ChunkSize] = InState;
        }

    private:
        std::size_t Count;
        std::vector<std::array<State::CanonicalState, ChunkSize>> Chunks;
    };
}  // namespace Cbl::Kernel::Tests
