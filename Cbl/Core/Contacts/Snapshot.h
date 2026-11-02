// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Snapshot.h
 * @brief 扁平接触池 + 每 actor 索引的定容碰撞快照；宿主查询的产物，内核只读。
 *
 * 池段恒按 actorId 升序：同一逻辑内容下快照的每个字节都与写入顺序无关（分块、多线程、乱序提交均可）。
 * 溢出分两级：actor 段满时按「穿透降序、同深度 @ref ContactKey 升序」丢弃段尾最浅的一条；
 * 全局池满时确定性拒绝，不覆盖已写入的接触、不越界。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <Cbl/Core/Contacts/Detail/ContactMath.h>
#include <Cbl/Core/Contacts/Types.h>
#include <Cbl/Math/Detail/ByteOrder.h>
#include <Cbl/Core/Replay/HashBytes.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Contacts
{
    inline constexpr std::uint32_t MaxProbesPerActor{8U};

    /** 单个探针每帧的最大接触数。 */
    inline constexpr std::uint32_t MaxContactsPerProbe{8U};  // CBL-ALLOW: 接触容量契约常量（说明要求保留）

    /** 单个角色每帧的最大接触数（actor 内溢出的保留上限）。 */
    inline constexpr std::uint32_t MaxContactsPerActor{32U};

    inline constexpr std::uint32_t DefaultMaxActors{64U};

    /** 默认容量承载的接触池总大小。 */
    inline constexpr std::uint32_t DefaultMaxContacts{512U};

    /** 快照 schema 版本；版本不匹配时 @ref ValidateSnapshot 返回错误码。 */
    inline constexpr std::uint32_t CollisionSnapshotSchemaVersion{1U};

    /** 快照标志位掩码（快照级与 per-actor 级共用同一组位）。 */
    enum class SnapshotFlag : std::uint32_t
    {
        None = 0U,

        /** 发生过容量截断（actor 内满或全局池满）。 */
        Truncated = 1U,

        /** 宿主给出了稳定的几何体编号；未置位时 @c PrimitiveId 为量化位置回退值。 */
        HasStableIds = 2U,

        /** actor 段索引不自洽（@c FirstContact + @c ContactCount 越界），已按空段修复。 */
        CorruptIndex = 4U,
    };

    /** 溢出策略：actor 内按穿透深度降序保留，同深度按 @ref ContactKey 升序。 */
    enum class OverflowPolicy : std::uint32_t
    {
        /** 保留最深的 @ref MaxContactsPerActor 条；全局池满则确定性拒绝。 */
        KeepDeepest = 0,
    };

    enum class ContactPushResult : std::uint32_t
    {
        /** 新接触已插入，未发生截断。 */
        Added = 0U,

        /** actor 段已满，新接触替换掉了段尾更浅的一条（段内截断）。 */
        Replaced = 1U,

        /** actor 段已满且新接触比段内全部更浅，被丢弃（段内截断）。 */
        Rejected = 2U,

        /** 全局池已满，新接触无法分配（快照级截断，不覆盖既有接触）。 */
        PoolFull = 3U,

        /** actor 下标越界，未写入。 */
        InvalidActor = 4U,
    };

    [[nodiscard]] constexpr bool HasFlag(std::uint32_t InFlags, SnapshotFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    [[nodiscard]] constexpr std::uint32_t WithFlag(std::uint32_t InFlags, SnapshotFlag InFlag) noexcept
    {
        return InFlags | static_cast<std::uint32_t>(InFlag);
    }

    /** 每 actor 的接触索引：指向两个池中的连续段。 */
    struct ActorContactIndex
    {
        /** 段起点（HotPool / ColdPool 的公共下标）。 */
        std::uint32_t FirstContact{0U};

        /** 段内接触数，取值 [0, 每 actor 上限]。 */
        std::uint32_t ContactCount{0U};

        /** per-actor 标志位，取值见 @ref SnapshotFlag。 */
        std::uint32_t Flags{0U};

        /** 显式保留字段：避免隐式尾填充，保证 16 字节。 */
        std::uint32_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<ActorContactIndex, 16U, 4U>(), "actor 接触索引必须是 16 字节，按 4 字节对齐");
    static_assert(offsetof(ActorContactIndex, FirstContact) == 0U, "字段偏移被冻结");
    static_assert(offsetof(ActorContactIndex, ContactCount) == 4U, "字段偏移被冻结");
    static_assert(offsetof(ActorContactIndex, Flags) == 8U, "字段偏移被冻结");
    static_assert(offsetof(ActorContactIndex, Reserved) == 12U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ActorContactIndex>(), "actor 接触索引必须可平凡复制且标准布局");

    struct SnapshotCapacity
    {
        std::uint32_t MaxActors;

        /** 接触池总大小（热/冷各一份）。 */
        std::uint32_t MaxContacts;
    };

    static_assert(sizeof(SnapshotCapacity) == 8U, "容量规格必须是 8 字节");
    static_assert(Math::IsPodContract<SnapshotCapacity>(), "容量规格必须可平凡复制且标准布局");

    inline constexpr SnapshotCapacity DefaultSnapshotCapacity{DefaultMaxActors, DefaultMaxContacts};

    [[nodiscard]] constexpr std::uint64_t AlignTo8(std::uint64_t InBytes) noexcept
    {
        return (InBytes + 7ULL) & ~7ULL;
    }

    /**
     * @brief 指定容量快照所占字节数。
     *
     * 与 @c sizeof(CollisionSnapshotT<A, C>) 完全一致（由 static_assert 保证），供宿主做双缓冲与内存预算。
     */
    [[nodiscard]] constexpr std::uint64_t GetSnapshotBytesFor(std::uint32_t InMaxActors,
                                                              std::uint32_t InMaxContacts) noexcept
    {
        const std::uint64_t headerBytes{40ULL};
        const std::uint64_t indexBytes{16ULL * InMaxActors};
        const std::uint64_t hotBytes{24ULL * InMaxContacts};
        const std::uint64_t coldBytes{48ULL * InMaxContacts};
        return AlignTo8(AlignTo8(headerBytes + indexBytes + hotBytes) + coldBytes);
    }

    /** @brief 指定容量规格的字节数。 */
    [[nodiscard]] constexpr std::uint64_t GetSnapshotBytesFor(const SnapshotCapacity& InCapacity) noexcept
    {
        return GetSnapshotBytesFor(InCapacity.MaxActors, InCapacity.MaxContacts);
    }

    [[nodiscard]] constexpr std::uint32_t GetActorContactCapacity(std::uint32_t InMaxContacts) noexcept
    {
        return MaxContactsPerActor < InMaxContacts ? MaxContactsPerActor : InMaxContacts;
    }

    template<std::uint32_t MaxActorsT, std::uint32_t MaxContactsT> struct CollisionSnapshotT
    {
        static_assert(MaxActorsT >= 1U, "快照容量至少要有 1 个 actor");
        static_assert(MaxContactsT >= 1U, "快照容量至少要有 1 条接触");

        /** 内容哈希；用 @ref ComputeContentHash 计算（与写入顺序无关），内核只透传不解释。 */
        std::uint64_t ContentHash{0U};

        std::uint64_t Tick{0U};

        /** schema 版本，恒等于 @ref CollisionSnapshotSchemaVersion。 */
        std::uint32_t SchemaVersion{CollisionSnapshotSchemaVersion};

        /** 有效角色索引数，取值 [0, MaxActorsT]。 */
        std::uint32_t ActorCount{0U};

        /** 快照标志位掩码，取值见 @ref SnapshotFlag。 */
        std::uint32_t Flags{0U};

        /** 两个池中已使用的接触数，取值 [0, MaxContactsT]。 */
        std::uint32_t ContactCount{0U};

        /** 显式保留字段：把头部补齐到 40 字节，消除 SchemaVersion 与 ContentHash 之间的隐式填充。 */
        std::uint64_t Reserved{0U};

        /** 每 actor 的接触段索引；只有前 @c ActorCount 个有效。 */
        ActorContactIndex ActorIndex[MaxActorsT]{};

        /** 热区连续池：聚合阶段只遍历它。 */
        ContactHot HotPool[MaxContactsT]{};

        /** 冷区连续池：按同一索引与热区配对。 */
        ContactCold ColdPool[MaxContactsT]{};
    };

    using CollisionSnapshot = CollisionSnapshotT<DefaultMaxActors, DefaultMaxContacts>;

    static_assert(GetSnapshotBytesFor(DefaultMaxActors, DefaultMaxContacts) == 37928ULL,
                  "默认容量（64 actor / 512 接触）必须是 37,928 字节");
    static_assert(Math::HasSizeAndAlign<CollisionSnapshot, 37928U, 8U>(),
                  "默认快照必须是 37,928 字节，快照按 8 字节对齐（冷区含 int64）");
    static_assert(offsetof(CollisionSnapshot, ContentHash) == 0U, "字段偏移被冻结");
    static_assert(offsetof(CollisionSnapshot, Tick) == 8U, "字段偏移被冻结");
    static_assert(offsetof(CollisionSnapshot, SchemaVersion) == 16U, "字段偏移被冻结");
    static_assert(offsetof(CollisionSnapshot, ActorCount) == 20U, "字段偏移被冻结");
    static_assert(offsetof(CollisionSnapshot, Flags) == 24U, "字段偏移被冻结");
    static_assert(offsetof(CollisionSnapshot, ContactCount) == 28U, "字段偏移被冻结");
    static_assert(offsetof(CollisionSnapshot, Reserved) == 32U, "字段偏移被冻结");
    static_assert(offsetof(CollisionSnapshot, Reserved) + sizeof(std::uint64_t) ==
                      offsetof(CollisionSnapshot, ActorIndex),
                  "头部无隐式填充：Reserved 之后立刻是 ActorIndex");
    static_assert(offsetof(CollisionSnapshot, ActorIndex) == 40U, "字段偏移被冻结");
    static_assert(offsetof(CollisionSnapshot, HotPool) == 1064U, "字段偏移被冻结");
    static_assert(offsetof(CollisionSnapshot, ColdPool) == 13352U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<CollisionSnapshot>(), "快照必须可平凡复制且标准布局");

    /** @return 快照是否没有任何 actor 索引；不触碰两个池。 */
    template<std::uint32_t MaxActorsT, std::uint32_t MaxContactsT>
    [[nodiscard]] inline bool IsEmpty(const CollisionSnapshotT<MaxActorsT, MaxContactsT>& InSnapshot) noexcept
    {
        return InSnapshot.ActorCount == 0U;
    }

    /**
     * @return 索引指针；下标越界时返回 nullptr。
     */
    template<std::uint32_t MaxActorsT, std::uint32_t MaxContactsT>
    [[nodiscard]] inline const ActorContactIndex* GetActorContactIndex(
        const CollisionSnapshotT<MaxActorsT, MaxContactsT>& InSnapshot, std::uint32_t InActorIndex) noexcept
    {
        if ((InActorIndex >= InSnapshot.ActorCount) || (InActorIndex >= MaxActorsT))
        {
            return nullptr;
        }
        return &InSnapshot.ActorIndex[InActorIndex];
    }

    struct ActorContacts
    {
        /** 热区段首；段长为 0 时为 nullptr。 */
        const ContactHot* Hot;

        /** 冷区段首；段长为 0 时为 nullptr。 */
        const ContactCold* Cold;

        std::uint32_t Count;
    };

    /**
     * @return 段视图；actor 越界或段长为 0 时返回 {nullptr, nullptr, 0}。
     */
    template<std::uint32_t MaxActorsT, std::uint32_t MaxContactsT>
    [[nodiscard]] inline ActorContacts GetActorContacts(const CollisionSnapshotT<MaxActorsT, MaxContactsT>& InSnapshot,
                                                        std::uint32_t InActorIndex) noexcept
    {
        const ActorContactIndex* index{GetActorContactIndex(InSnapshot, InActorIndex)};
        if ((index == nullptr) || (index->ContactCount == 0U))
        {
            return ActorContacts{nullptr, nullptr, 0U};
        }
        // 段尾校验必须先减后比：写成 FirstContact + ContactCount 在 32 位上会回绕，
        // 「起点极大 + 段长刚好补满」的索引能绕过校验，让下面的指针算术越出接触池。
        // 同时必须以**池容量**为界：只看快照头里的 ContactCount 时，一个被写坏的
        // 头部（ContactCount > MaxContactsT）会让「相对头部合法、相对池非法」的段
        // 通过校验。
        if ((InSnapshot.ContactCount > MaxContactsT) || (index->ContactCount > MaxContactsT) ||
            (index->ContactCount > InSnapshot.ContactCount) ||
            (index->FirstContact > (InSnapshot.ContactCount - index->ContactCount)) ||
            (index->FirstContact > (MaxContactsT - index->ContactCount)))
        {
            return ActorContacts{nullptr, nullptr, 0U};
        }
        return ActorContacts{
            &InSnapshot.HotPool[index->FirstContact], &InSnapshot.ColdPool[index->FirstContact], index->ContactCount};
    }

    /**
     * @return 热区指针；actor 或接触下标越界时返回 nullptr。
     */
    template<std::uint32_t MaxActorsT, std::uint32_t MaxContactsT>
    [[nodiscard]] inline const ContactHot* GetContactHot(const CollisionSnapshotT<MaxActorsT, MaxContactsT>& InSnapshot,
                                                         std::uint32_t InActorIndex,
                                                         std::uint32_t InContactIndex) noexcept
    {
        const ActorContacts contacts{GetActorContacts(InSnapshot, InActorIndex)};
        if (InContactIndex >= contacts.Count)
        {
            return nullptr;
        }
        return &contacts.Hot[InContactIndex];
    }

    /** @return 某 actor 第 @p InContactIndex 条冷区接触；越界返回 nullptr。 */
    template<std::uint32_t MaxActorsT, std::uint32_t MaxContactsT>
    [[nodiscard]] inline const ContactCold* GetContactCold(
        const CollisionSnapshotT<MaxActorsT, MaxContactsT>& InSnapshot,
        std::uint32_t InActorIndex,
        std::uint32_t InContactIndex) noexcept
    {
        const ActorContacts contacts{GetActorContacts(InSnapshot, InActorIndex)};
        if (InContactIndex >= contacts.Count)
        {
            return nullptr;
        }
        return &contacts.Cold[InContactIndex];
    }

    /** @brief 接触的全序比较：穿透深者在前，同深度按 @ref ContactKey 升序。 */
    [[nodiscard]] constexpr bool IsContactBefore(const ContactHot& InLeft, const ContactHot& InRight) noexcept
    {
        if (InLeft.Penetration != InRight.Penetration)
        {
            return InLeft.Penetration > InRight.Penetration;
        }
        return Detail::ContactKeyBefore(InLeft.Key, InRight.Key);
    }

    [[nodiscard]] constexpr bool IsContactKeyBefore(const ContactHot& InLeft, const ContactHot& InRight) noexcept
    {
        return Detail::ContactKeyBefore(InLeft.Key, InRight.Key);
    }

    /** 一条接触的规范化字节数；全部显式小端，不含对齐填充。 */
    inline constexpr std::size_t ContactSerializedSize{66U};

    /**
     * @brief 把一条接触按显式字段序 + 小端写入 66 字节缓冲区。
     *
     * 序列化不依赖内存布局与主机字节序，也不包含 @c ContactHot::Reserved / @c ContactCold::Reserved
     * 对齐填充；因此同一逻辑接触在任何平台给出同一字节序列。
     *
     * @param OutBytes 输出缓冲区；至少 @ref ContactSerializedSize 字节。
     */
    inline void SerializeContact(const ContactHot& InHot, const ContactCold& InCold, std::uint8_t* OutBytes) noexcept
    {
        std::size_t offset{0U};
        Math::Detail::WriteLittleEndian(InHot.Key.ProbeIndex, 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(InHot.Key.PrimitiveId, 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint16_t>(InHot.NormalX), 2U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint16_t>(InHot.NormalY), 2U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint16_t>(InHot.NormalZ), 2U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint32_t>(InHot.Penetration), 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(InHot.Tau, 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint64_t>(InCold.PointX), 8U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint64_t>(InCold.PointY), 8U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint64_t>(InCold.PointZ), 8U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint32_t>(InCold.SurfaceVelocityX), 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint32_t>(InCold.SurfaceVelocityY), 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint32_t>(InCold.SurfaceVelocityZ), 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(InCold.Material, 2U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(InCold.Flags, 2U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint32_t>(InCold.NormalImpulse), 4U, OutBytes, offset);
    }

    /**
     * @brief 计算快照的内容哈希；**与写入顺序无关**。
     *
     * 口径：
     *   - 前缀折叠 @c SchemaVersion / @c ActorCount / @c ContactCount / @c Tick（不含 @c ContentHash 自身）；
     *   - 按 actorId 升序遍历有效 actor，逐 actor 折叠 @c (actorId, count)；
     *   - 每个 actor 的接触按 @ref ContactKey 升序折叠其规范字节（@ref SerializeContact），
     *     与接触在池中的物理位置、写入先后无关；
     *   - **禁止**直接对整块池字节做哈希——那是布局哈希，会随写入顺序变化。
     *
     * @param InSeed 折叠种子；独立比较时传 0，接续上一帧时传上一帧哈希。
     * @pre 快照通过 @ref ValidateSnapshot（段区间合法）；非法段会被跳过而不越界。
     */
    template<std::uint32_t MaxActorsT, std::uint32_t MaxContactsT>
    [[nodiscard]] inline std::uint64_t ComputeContentHash(
        const CollisionSnapshotT<MaxActorsT, MaxContactsT>& InSnapshot, std::uint64_t InSeed = 0U) noexcept
    {
        static_assert(MaxContactsPerActor <= 32U, "键序选择遍历用 32 位访问掩码，每 actor 上限不得超过 32");

        std::uint8_t prefix[20]{};
        std::size_t prefixOffset{0U};
        Math::Detail::WriteLittleEndian(InSnapshot.SchemaVersion, 4U, prefix, prefixOffset);
        Math::Detail::WriteLittleEndian(InSnapshot.ActorCount, 4U, prefix, prefixOffset);
        Math::Detail::WriteLittleEndian(InSnapshot.ContactCount, 4U, prefix, prefixOffset);
        Math::Detail::WriteLittleEndian(InSnapshot.Tick, 8U, prefix, prefixOffset);
        std::uint64_t hash{Replay::HashBytes(prefix, prefixOffset, InSeed)};

        for (std::uint32_t actor = 0U; (actor < InSnapshot.ActorCount) && (actor < MaxActorsT); ++actor)
        {
            const ActorContactIndex& index{InSnapshot.ActorIndex[actor]};
            const std::uint32_t rawCount{index.ContactCount};
            const std::uint32_t count{rawCount < MaxContactsPerActor ? rawCount : MaxContactsPerActor};
            const std::uint32_t first{index.FirstContact};
            if ((count == 0U) || (first >= InSnapshot.ContactCount) || (count > (InSnapshot.ContactCount - first)) ||
                (first > (MaxContactsT - count)))
            {
                continue;
            }

            std::uint8_t actorHeader[8]{};
            std::size_t actorOffset{0U};
            Math::Detail::WriteLittleEndian(actor, 4U, actorHeader, actorOffset);
            Math::Detail::WriteLittleEndian(count, 4U, actorHeader, actorOffset);
            hash = Replay::HashBytes(actorHeader, actorOffset, hash);

            // 接触按 ContactKey 升序折叠；用 32 位访问掩码做无分配的 n² 选择（n ≤ 32）。
            std::uint32_t visited{0U};
            std::uint8_t contactBytes[ContactSerializedSize]{};
            for (std::uint32_t step = 0U; step < count; ++step)
            {
                std::uint32_t best{count};
                for (std::uint32_t slot = 0U; slot < count; ++slot)
                {
                    if ((visited & (1U << slot)) != 0U)
                    {
                        continue;
                    }
                    if ((best == count) ||
                        IsContactKeyBefore(InSnapshot.HotPool[first + slot], InSnapshot.HotPool[first + best]))
                    {
                        best = slot;
                    }
                }
                visited |= (1U << best);
                SerializeContact(InSnapshot.HotPool[first + best], InSnapshot.ColdPool[first + best], contactBytes);
                hash = Replay::HashBytes(contactBytes, sizeof(contactBytes), hash);
            }
        }
        return hash;
    }

    /**
     * @brief 按 KeepDeepest 策略把一条接触写入某 actor 的连续段。
     *
     * 段内始终维持全序；段满时就地替换段尾最浅的一条，全局池满时确定性拒绝且不写入任何字节。
     *
     * @param InActorIndex 角色下标；越界返回 @c ContactPushResult::InvalidActor。
     * @return 写入结果，见 @ref ContactPushResult。
     */
    template<std::uint32_t MaxActorsT, std::uint32_t MaxContactsT>
    [[nodiscard]] inline ContactPushResult PushActorContact(CollisionSnapshotT<MaxActorsT, MaxContactsT>& InOutSnapshot,
                                                            std::uint32_t InActorIndex,
                                                            const ContactHot& InHot,
                                                            const ContactCold& InCold) noexcept
    {
        if (InActorIndex >= MaxActorsT)
        {
            return ContactPushResult::InvalidActor;
        }

        const std::uint32_t capacity{GetActorContactCapacity(MaxContactsT)};
        ActorContactIndex& index{InOutSnapshot.ActorIndex[InActorIndex]};

        // 段索引必须先自证合法：FirstContact + ContactCount 的加法形式在 uint32 上会回绕，
        // 「起点极大 + 段长刚好补满」的索引会让下面的写入定位到池外约 40 亿项处。
        // 不可信的索引按空段处理，插入点会在下面重新推导并写回 FirstContact。
        if ((InOutSnapshot.ContactCount > MaxContactsT) || (index.ContactCount > MaxContactsT) ||
            (index.ContactCount > InOutSnapshot.ContactCount) ||
            (index.FirstContact > (InOutSnapshot.ContactCount - index.ContactCount)) ||
            (index.FirstContact > (MaxContactsT - index.ContactCount)))
        {
            // 按空段修复，但不静默：置诊断位，宿主才能发现自己的快照索引被破坏过。
            index.ContactCount = 0U;
            index.Flags = WithFlag(index.Flags, SnapshotFlag::CorruptIndex);
            InOutSnapshot.Flags = WithFlag(InOutSnapshot.Flags, SnapshotFlag::CorruptIndex);
        }

        const std::uint32_t count{index.ContactCount < capacity ? index.ContactCount : capacity};
        const bool NewSegment{count == 0U};

        // 插入位次：已有段取段内全序位置；新段取 actorId 序位置（保证布局与写入顺序无关）。
        std::uint32_t position{InOutSnapshot.ContactCount};
        if (NewSegment)
        {
            for (std::uint32_t other = 0U; other < MaxActorsT; ++other)
            {
                const ActorContactIndex& candidate{InOutSnapshot.ActorIndex[other]};
                if ((other > InActorIndex) && (candidate.ContactCount > 0U) && (candidate.FirstContact < position))
                {
                    position = candidate.FirstContact;
                }
            }
        }
        else
        {
            position = index.FirstContact;
            while ((position < (index.FirstContact + count)) &&
                   !IsContactBefore(InHot, InOutSnapshot.HotPool[position]))
            {
                ++position;
            }
        }

        if (count >= capacity)
        {
            // actor 段已满：就地替换，不占用新的池槽（全局池满时也能工作）。
            const std::uint32_t first{index.FirstContact};
            if (position >= (first + count))
            {
                index.Flags = WithFlag(index.Flags, SnapshotFlag::Truncated);
                InOutSnapshot.Flags = WithFlag(InOutSnapshot.Flags, SnapshotFlag::Truncated);
                return ContactPushResult::Rejected;
            }
            for (std::uint32_t slot = first + count - 1U; slot > position; --slot)
            {
                InOutSnapshot.HotPool[slot] = InOutSnapshot.HotPool[slot - 1U];
                InOutSnapshot.ColdPool[slot] = InOutSnapshot.ColdPool[slot - 1U];
            }
            InOutSnapshot.HotPool[position] = InHot;
            InOutSnapshot.ColdPool[position] = InCold;
            index.Flags = WithFlag(index.Flags, SnapshotFlag::Truncated);
            InOutSnapshot.Flags = WithFlag(InOutSnapshot.Flags, SnapshotFlag::Truncated);
            return ContactPushResult::Replaced;
        }

        if (InOutSnapshot.ContactCount >= MaxContactsT)
        {
            // 全局池满：确定性拒绝，不覆盖任何已写入接触，也不写任何字节。
            InOutSnapshot.Flags = WithFlag(InOutSnapshot.Flags, SnapshotFlag::Truncated);
            return ContactPushResult::PoolFull;
        }

        for (std::uint32_t slot = InOutSnapshot.ContactCount; slot > position; --slot)
        {
            InOutSnapshot.HotPool[slot] = InOutSnapshot.HotPool[slot - 1U];
            InOutSnapshot.ColdPool[slot] = InOutSnapshot.ColdPool[slot - 1U];
        }
        // 段起点在插入点之后的 actor 顺延一位。
        for (std::uint32_t other = 0U; other < MaxActorsT; ++other)
        {
            if (other == InActorIndex)
            {
                continue;
            }
            ActorContactIndex& candidate{InOutSnapshot.ActorIndex[other]};
            if ((candidate.ContactCount > 0U) && (candidate.FirstContact >= position))
            {
                ++candidate.FirstContact;
            }
        }

        InOutSnapshot.HotPool[position] = InHot;
        InOutSnapshot.ColdPool[position] = InCold;
        if (NewSegment)
        {
            index.FirstContact = position;
        }
        index.ContactCount = count + 1U;
        if (InActorIndex >= InOutSnapshot.ActorCount)
        {
            InOutSnapshot.ActorCount = InActorIndex + 1U;
        }
        ++InOutSnapshot.ContactCount;
        return ContactPushResult::Added;
    }

    /**
     * @brief 重置快照为可用的空快照。
     *
     * 只清「头 + 已用到的索引与池区间」，成本 O(已用 actor + 已用接触)，而不是 O(整个快照)。
     */
    template<std::uint32_t MaxActorsT, std::uint32_t MaxContactsT>
    inline void ResetSnapshot(CollisionSnapshotT<MaxActorsT, MaxContactsT>& InOutSnapshot) noexcept
    {
        const std::uint32_t actorCount{InOutSnapshot.ActorCount < MaxActorsT ? InOutSnapshot.ActorCount : MaxActorsT};
        const std::uint32_t contactCount{InOutSnapshot.ContactCount < MaxContactsT ? InOutSnapshot.ContactCount
                                                                                   : MaxContactsT};

        for (std::uint32_t actor = 0U; actor < actorCount; ++actor)
        {
            InOutSnapshot.ActorIndex[actor] = ActorContactIndex{};
        }
        for (std::uint32_t contact = 0U; contact < contactCount; ++contact)
        {
            InOutSnapshot.HotPool[contact] = ContactHot{};
            InOutSnapshot.ColdPool[contact] = ContactCold{};
        }

        InOutSnapshot.SchemaVersion = CollisionSnapshotSchemaVersion;
        InOutSnapshot.ContentHash = 0U;
        InOutSnapshot.Tick = 0U;
        InOutSnapshot.ActorCount = 0U;
        InOutSnapshot.Flags = 0U;
        InOutSnapshot.ContactCount = 0U;
        InOutSnapshot.Reserved = 0U;
    }

    enum class SnapshotError : std::uint32_t
    {
        None = 0U,

        /** schema 版本与内核不一致。 */
        UnsupportedVersion = 1U,

        /** @c ActorCount 超出容量。 */
        ActorCountOutOfRange = 2U,

        /** 全局 @c ContactCount 超出池容量。 */
        ContactCountOutOfRange = 3U,

        /** 某 actor 的段长超出每 actor 上限。 */
        ActorContactOutOfRange = 4U,

        /** 某 actor 的段区间越过已用池范围。 */
        InvalidContactRange = 5U,
    };

    /**
     * @brief 校验快照的版本、计数与段区间。
     *
     * 快照只承载定标整数，不存在 NaN，因此接触值不在本层校验。
     *
     * @return 首个不满足的规则；全部满足时返回 @c SnapshotError::None。
     */
    template<std::uint32_t MaxActorsT, std::uint32_t MaxContactsT>
    [[nodiscard]] inline SnapshotError ValidateSnapshot(
        const CollisionSnapshotT<MaxActorsT, MaxContactsT>& InSnapshot) noexcept
    {
        if (InSnapshot.SchemaVersion != CollisionSnapshotSchemaVersion)
        {
            return SnapshotError::UnsupportedVersion;
        }
        if (InSnapshot.ActorCount > MaxActorsT)
        {
            return SnapshotError::ActorCountOutOfRange;
        }
        if (InSnapshot.ContactCount > MaxContactsT)
        {
            return SnapshotError::ContactCountOutOfRange;
        }

        const std::uint32_t capacity{GetActorContactCapacity(MaxContactsT)};
        for (std::uint32_t actor = 0U; actor < InSnapshot.ActorCount; ++actor)
        {
            const ActorContactIndex& index{InSnapshot.ActorIndex[actor]};
            if (index.ContactCount > capacity)
            {
                return SnapshotError::ActorContactOutOfRange;
            }
            // 同样先减后比：加法形式在 uint32 上回绕，会让伪造索引通过校验，
            // 随后 PushActorContact 按越界下标写入接触池。
            if ((index.ContactCount > InSnapshot.ContactCount) ||
                (index.FirstContact > (InSnapshot.ContactCount - index.ContactCount)))
            {
                return SnapshotError::InvalidContactRange;
            }
        }
        return SnapshotError::None;
    }
}  // namespace Cbl::Kernel::Contacts
