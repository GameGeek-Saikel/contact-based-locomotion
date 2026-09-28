// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReferenceCharacter.h
 * @brief 极简参考角色：把「适配器 + 内核 @c StepWithContacts」接成一条可跑的闭环（M0-B / B6b）。
 *
 * 这是 Docs/HostIntegration.md 的**最小端到端示例**：一个球探针的人形，每物理步做
 * 「探针 → 快照 → 支撑帧 → @c SolveContacts → 积分」，不需要窗口、GPU 或任何第三方。
 * 它证明「宿主接入内核」是一条可运行的事实，而不仅是接口承诺：
 *
 * @code
 * Cbl::Host::Geometry::ReferenceWorld world{};
 * Cbl::Host::Geometry::AddBox(world, {0,0,0}, {RawMeters(10), RawMeters(10), 0}, 1, 0, SupportCapable);
 * Cbl::Host::Geometry::ReferenceCharacter character{};
 * character.State = Physics::MakeCanonicalState(spec);
 * const auto config = Cbl::Host::Geometry::MakeReferenceCharacterConfig(80.0, RawLength(3, 10));
 * for (int step = 0; step < 600; ++step)
 * {
 *     Cbl::Host::Geometry::StepReferenceCharacter(character, world, config, {}, medium, 1.0e9);
 * }
 * @endcode
 *
 * **截面的稳定性**：被动支撑通道（法向 + 摩擦约束反力）不经过 §7.1 的能量预算投影，所以即使
 * 没有授权发力，角色也不会掉穿地面（见 @c ImpulseSolve.h 的两通道口径）。主动冲量由调用方的
 * @c InBaseImpulse 给出，没有授权时整条通道为 0（「无授权不加速」）。
 */

#pragma once

#include <Host/Geometry/ReferenceGeometry.h>

#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/WorkingState.h>
#include <Cbl/Core/Physics/CanonicalState.h>

#include <cstdint>

namespace Cbl::Host::Geometry
{
    /** 内核接触契约的命名空间别名。 */
    namespace Contacts = Cbl::Kernel::Contacts;

    /** 内核权威/门控契约的命名空间别名。 */
    namespace Locomotion = Cbl::Kernel::Locomotion;

    /** 内核状态与积分契约的命名空间别名。 */
    namespace Physics = Cbl::Kernel::Physics;

    /** 内核量子与换算的命名空间别名。 */
    namespace Math = Cbl::Kernel::Math;

    /** 内核时间契约的命名空间别名。 */
    namespace Time = Cbl::Kernel::Time;

    /** 探针半径下限，1/2^24 m（1/1024 m ≈ 0.98 mm）。 */
    inline constexpr std::int64_t MinProbeRadiusRaw{RawLength(1, 1024)};

    /** 探针半径上限：探测批的半径字段是 @c int32，更大的半径装不进去。 */
    inline constexpr std::int64_t MaxProbeRadiusRaw{2147483647LL};

    /**
     * @brief 把探针半径饱和到 [@ref MinProbeRadiusRaw, @ref MaxProbeRadiusRaw]。
     *
     * 半径非正是无意义的输入：内核把半径 ≤ 0 的探针当作「不产生接触」直接跳过，角色会**静默**
     * 穿过地面。这里把它换成可见且确定的饱和值，并把收窄到 @c int32 的量程上限一并管住。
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
     * 扫掠半径下限，1/2^24 m（1/1024 m）。
     *
     * @ref SweepSphere 把半径 ≤ 0 当作「未命中」，所以「物理半径 − 皮肤」一旦归零或为负，
     * 容纳扫掠（§4 5.7）就会一路穿过去。下限保证扫掠体始终是可命中的正体积。
     */
    inline constexpr std::int64_t MinSweepRadiusRaw{RawLength(1, 1024)};

    /** 参考角色的静态配置。 */
    struct ReferenceCharacterConfig
    {
        /** 支撑策略（坡度、去抖、皮肤、台阶）。 */
        Contacts::SupportPolicy Support{};

        /** 接触求解配置（质量、步长、功率预算、执行器上限）。 */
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

        /** 授权数量。 */
        std::uint32_t GrantCount{0U};
    };

    /** 参考角色：值成员、零指针；快照双缓冲实现两帧迟滞。 */
    struct ReferenceCharacter
    {
        /** 规范化状态。 */
        Physics::CanonicalState State{};

        /** 工位层与残差。 */
        Physics::WorkingState Working{};

        /** 最近一次支撑帧。 */
        Contacts::SupportFrame Frame{};

        /** 本步碰撞快照。 */
        Contacts::CollisionSnapshot Snapshot{};

        /** 上一步碰撞快照（两帧迟滞）。 */
        Contacts::CollisionSnapshot PreviousSnapshot{};

        /** 已推进的物理步数。 */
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
     * @param InOutCharacter 角色状态。
     * @param InWorld 参考几何世界。
     * @param InConfig 配置。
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
