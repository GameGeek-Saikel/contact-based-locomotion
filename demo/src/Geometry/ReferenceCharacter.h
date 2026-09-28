// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReferenceCharacter.h
 * @brief 极简参考角色：把「适配器 + 内核 @c StepWithContacts」接成一条可跑的闭环（M0-B / B6b）。
 *
 * 这是 docs/HostIntegration.md 的**最小端到端示例**：一个球探针的人形，每物理步做
 * 「探针 → 快照 → 支撑帧 → @c SolveContacts → 积分」，不需要窗口、GPU 或任何第三方。
 * 它证明「宿主接入内核」是一条可运行的事实，而不仅是接口承诺：
 *
 * @code
 * Cbl::Demo::Geometry::ReferenceWorld world{};
 * Cbl::Demo::Geometry::AddBox(world, {0,0,0}, {RawMeters(10), RawMeters(10), 0}, 1, 0, SupportCapable);
 * Cbl::Demo::Geometry::ReferenceCharacter character{};
 * character.State = State::MakeCanonicalState(spec);
 * const auto config = Cbl::Demo::Geometry::MakeReferenceCharacterConfig(80.0, RawLength(3, 10));
 * for (int step = 0; step < 600; ++step)
 * {
 *     Cbl::Demo::Geometry::StepReferenceCharacter(character, world, config, {}, medium, 1.0e9);
 * }
 * @endcode
 *
 * **截面的稳定性**：被动支撑通道（法向 + 摩擦约束反力）不经过 §7.1 的能量预算投影，所以即使
 * 没有授权发力，角色也不会掉穿地面（见 @c ImpulseSolve.h 的两通道口径）。主动冲量由调用方的
 * @c InBaseImpulse 给出，没有授权时整条通道为 0（「无授权不加速」）。
 */

#pragma once

#include <Geometry/ReferenceGeometry.h>

#include <cbl/authority/AuthorityGrant.h>
#include <cbl/contact/ImpulseSolve.h>
#include <cbl/impulse/Integrator.h>
#include <cbl/impulse/MediumResponse.h>
#include <cbl/numeric/WorkingState.h>
#include <cbl/state/CanonicalState.h>

#include <cstdint>

namespace Cbl::Demo::Geometry
{
    /** 内核权威/门控契约的命名空间别名。 */
    namespace Authority = Cbl::Kernel::Authority;

    /** 内核冲量/积分契约的命名空间别名。 */
    namespace Impulse = Cbl::Kernel::Impulse;

    /** 内核工位层标量的命名空间别名。 */
    namespace Numeric = Cbl::Kernel::Numeric;

    /** 内核时间契约的命名空间别名。 */
    namespace Time = Cbl::Kernel::Time;

    /** 参考角色的静态配置。 */
    struct ReferenceCharacterConfig
    {
        /** 支撑策略（坡度、去抖、皮肤、台阶）。 */
        Contact::SupportPolicy Support{};

        /** 接触求解配置（质量、步长、功率预算、执行器上限）。 */
        Contact::ContactSolveConfig Solve{};

        /** 恒定物理步长。 */
        Time::TickDelta Delta{};

        /** 球探针半径，1/2^24 m。 */
        std::int64_t ProbeRadius{0};

        /** 探针中心相对规范化状态位置的偏移，单位 m（内核系，Z 上）。 */
        State::VelocityVector ProbeOffset{};

        /** 表面标志位掩码，写入探测批产出的接触。 */
        std::uint16_t SurfaceFlags{0U};

        /** 已仲裁的授权列表；空表示无授权（主动通道为 0，只留被动支撑）。 */
        const Authority::AuthorityGrant* Grants{nullptr};

        /** 授权数量。 */
        std::uint32_t GrantCount{0U};
    };

    /** 参考角色：值成员、零指针；快照双缓冲实现两帧迟滞。 */
    struct ReferenceCharacter
    {
        /** 规范化状态。 */
        State::CanonicalState State{};

        /** 工位层与残差。 */
        Numeric::WorkingState Working{};

        /** 最近一次支撑帧。 */
        Contact::SupportFrame Frame{};

        /** 本步碰撞快照。 */
        Contact::CollisionSnapshot Snapshot{};

        /** 上一步碰撞快照（两帧迟滞）。 */
        Contact::CollisionSnapshot PreviousSnapshot{};

        /** 已推进的物理步数。 */
        std::uint64_t StepIndex{0U};
    };

    /**
     * @brief 组装参考角色配置。
     *
     * @param InMassKilograms 质量，单位 kg。
     * @param InProbeRadiusRaw 球探针半径，1/2^24 m。
     * @return 配置；支撑策略取内核默认，步长 1/60 s，功率预算 1e9 W。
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
     */
    [[nodiscard]] Impulse::StepResult StepReferenceCharacter(ReferenceCharacter& InOutCharacter,
                                                             const ReferenceWorld& InWorld,
                                                             const ReferenceCharacterConfig& InConfig,
                                                             const Impulse::ImpulseVector& InBaseImpulse,
                                                             const Impulse::MediumResponse& InMedium,
                                                             double InPowerBudgetWatts) noexcept;

    /** @return 角色当前速度，单位 m/s。 */
    [[nodiscard]] State::VelocityVector GetCharacterVelocity(const ReferenceCharacter& InCharacter) noexcept;

    /** @return 角色探针中心，1/2^24 m。 */
    [[nodiscard]] KernelRaw3 GetCharacterProbeCenter(const ReferenceCharacter& InCharacter,
                                                     const ReferenceCharacterConfig& InConfig) noexcept;

    /** @return 默认重力介质，重力 9.81 m/s²、无阻尼。 */
    [[nodiscard]] Impulse::MediumResponse MakeStandardGravity() noexcept;
}  // namespace Cbl::Demo::Geometry
