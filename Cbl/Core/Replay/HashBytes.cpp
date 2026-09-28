// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HashBytes.cpp
 * @brief 字节序列的 XXH64 实现。
 */

#include <Cbl/Core/Replay/HashBytes.h>

#if defined(_MSC_VER)
#pragma warning(push, 0)
#else
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#pragma GCC diagnostic ignored "-Wpedantic"
#endif

// XXH_INLINE_ALL 让实现以 static inline 形式进入本编译单元，内核因此不必单独链接 xxHash 目标文件。
#define XXH_INLINE_ALL 1
#include <xxhash.h>
#undef XXH_INLINE_ALL

#if defined(_MSC_VER)
#pragma warning(pop)
#else
#pragma GCC diagnostic pop
#endif

#include <cstddef>
#include <cstdint>

namespace Cbl::Kernel::Replay
{
    std::uint64_t HashBytes(const void* InData, std::size_t InSize, std::uint64_t InSeed) noexcept
    {
        return static_cast<std::uint64_t>(XXH64(InData, InSize, static_cast<XXH64_hash_t>(InSeed)));
    }
}  // namespace Cbl::Kernel::Replay
