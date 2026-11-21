// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReferenceCharacter.h
 * @brief 极简参考角色：把参考几何适配器与内核 @c StepWithContacts 接成一条可跑的闭环。
 *
 * 被动支撑通道不经过能量预算投影，因此无授权发力时角色也不会掉穿地面；主动通道完全由调用方
 * 提供的 @c InBaseImpulse 驱动，无授权时该通道为 0。
 */

#pragma once

#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/WorkingState.h>
#include <Cbl/Core/Physics/CanonicalState.h>

#include <cstdint>

namespace Cbl::Host::Geometry
{
    namespace Contacts = Cbl::Kernel::Contacts;

    namespace Locomotion = Cbl::Kernel::Locomotion;

    namespace Physics = Cbl::Kernel::Physics;

    namespace Math = Cbl::Kernel::Math;

    namespace Time = Cbl::Kernel::Time;

    /** 探针半径下限，1/2^24 m。 */
    inline constexpr std::int64_t MinProbeRadiusRaw{RawLength(1, 1024)};

    /** 探针半径上限：探测批的半径字段是 @c int32，更大的半径装不进去。 */
    inline constexpr std::int64_t MaxProbeRadiusRaw{2147483647LL};

    /**
     * @brief 把探针半径饱和到 [@ref MinProbeRadiusRaw, @ref MaxProbeRadiusRaw]。
     *
     * 内核把半径 ≤ 0 的探针当作「不产生接触」直接跳过，角色会静默穿过地面，因此这里换成
     * 可见且确定的饱和值。
     *
     * @param InRadiusRaw 探针半径，1/2^24 m。
     * @return 饱和之后的探针半径，1/2^24 m。
     */
    [[nodiscard]] constexpr std::int64_t ClampProbeRadius(std::int64_t InRadiusRaw) noexcept
    {
        if (InRadiusRaw < MinProbeRadiusRaw)
        {
            return MinProbeRadiusRaw;
        }
        return InRadiusRaw > MaxProbeRadiusRaw ? MaxProbeRadiusRaw : InRadiusRaw;
    }

    /**
     * 扫掠半径下限，1/2^24 m。
     *
     * @ref SweepSphere 把半径 ≤ 0 当作「未命中」，因此「物理半径 − 皮肤」归零或为负时扫掠会
     * 一路穿过世界；下限保证扫掠体始终是可命中的正体积。
     */
    inline constexpr std::int64_t MinSweepRadiusRaw{RawLength(1, 1024)};

    struct ReferenceCharacterConfig
    {
        Contacts::SupportPolicy Support{};

        Contacts::ContactSolveConfig Solve{};

        /** 恒定物理步长。 */
        Time::TickDelta Delta{};

        /** 球探针半径，1/2^24 m。 */
        std::int64_t ProbeRadius{0};

        /** 探针中心相对规范化状态位置的偏移，单位 m（内核系，Z 上）。 */
        Physics::VelocityVector ProbeOffset{};

        /** 表面标志位掩码，写入探测批产出的接触。 */
        std::uint16_t SurfaceFlags{0U};

        /** 已仲裁的授权列表；空表示无授权（主动通道为 0，只留被动支撑）。 */
        const Locomotion::AuthorityGrant* Grants{nullptr};

        std::uint32_t GrantCount{0U};
    };

    /** 快照双缓冲实现两帧迟滞。 */
    struct ReferenceCharacter
    {
        Physics::CanonicalState State{};

        Physics::WorkingState Working{};

        Contacts::SupportFrame Frame{};

        Contacts::CollisionSnapshot Snapshot{};

        Contacts::CollisionSnapshot PreviousSnapshot{};

        std::uint64_t StepIndex{0U};
    };

    /**
     * @brief 组装参考角色配置。
     *
     * @param InMassKilograms 质量，单位 kg。
     * @param InProbeRadiusRaw 球探针半径，1/2^24 m；越界值按 @ref ClampProbeRadius 饱和
     *        （负半径不再静默关闭探针，超大半径也不会在收窄到 @c int32 时被截断）。
     * @return 配置；支撑策略取内核默认，步长 1/60 s，功率预算 1e9 W。
     * @note 皮肤厚度按**饱和之后**的半径取 10%，因此 @c SkinWidth < @c ProbeRadius 恒成立。
     */
    [[nodiscard]] ReferenceCharacterConfig MakeReferenceCharacterConfig(double InMassKilograms,
                                                                        std::int64_t InProbeRadiusRaw) noexcept;

    /**
     * @brief 推进一个恒定物理步：探测 → 快照 → 支撑帧 → @c StepWithContacts。
     *
     * @param InBaseImpulse 已仲裁的主动冲量，kg·m/s；无授权时传零向量。
     * @param InMedium 介质（重力、阻尼）。
     * @param InPowerBudgetWatts 功率预算，单位 W。
     * @return 内核积分结果（新状态、工位层与有效速度）。
     * @note 手工组装的配置可能让半径退化：本函数把查询半径夹到 ≥ @ref MinProbeRadiusRaw、
     *       扫掠半径夹到 ≥ @ref MinSweepRadiusRaw，两者都不会静默失效（不会穿地）。
     */
    [[nodiscard]] Physics::StepResult StepReferenceCharacter(ReferenceCharacter& InOutCharacter,
                                                             const ReferenceWorld& InWorld,
                                                             const ReferenceCharacterConfig& InConfig,
                                                             const Physics::ImpulseVector& InBaseImpulse,
                                                             const Physics::MediumResponse& InMedium,
                                                             double InPowerBudgetWatts) noexcept;

    /** @return 角色当前速度，单位 m/s。 */
    [[nodiscard]] Physics::VelocityVector GetCharacterVelocity(const ReferenceCharacter& InCharacter) noexcept;

    /** @return 角色探针中心，1/2^24 m。 */
    [[nodiscard]] KernelRaw3 GetCharacterProbeCenter(const ReferenceCharacter& InCharacter,
                                                     const ReferenceCharacterConfig& InConfig) noexcept;

    /** @return 默认重力介质，重力 9.81 m/s²、无阻尼。 */
    [[nodiscard]] Physics::MediumResponse MakeStandardGravity() noexcept;
}  // namespace Cbl::Host::Geometry
