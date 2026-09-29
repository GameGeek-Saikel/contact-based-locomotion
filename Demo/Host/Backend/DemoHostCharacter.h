// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DemoHostCharacter.h
 * @brief Demo 场景的无引擎宿主后端：把内核接进自带 3D 测试场景，且不依赖任何引擎。
 *
 * 本库只依赖 @c CBL::Kernel 与几何底座 @c CBL::HostGeometry（后者本身无 GPU、无第三方），
 * 因此可以在没有窗口、没有 GPU、没有引擎的环境里被测试与基准复用。
 *
 * 调用顺序（每个恒定物理步一次）：@ref StepDemoHostCharacter。
 */

#pragma once

#include <Host/Geometry/ReferenceGeometry.h>

#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Locomotion/ForcedMomentum.h>
#include <Cbl/Core/Locomotion/ImpulseProfile.h>
#include <Cbl/Core/Locomotion/LocomotionPattern.h>
#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/WorkingState.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <cstdint>

namespace Cbl::Host::Backend
{
    namespace Contacts = Cbl::Kernel::Contacts;

    namespace Locomotion = Cbl::Kernel::Locomotion;

    namespace Math = Cbl::Kernel::Math;

    namespace Physics = Cbl::Kernel::Physics;

    namespace Time = Cbl::Kernel::Time;

    namespace HostGeometry = Cbl::Host::Geometry;

    /** 标准重力加速度，单位 m/s²（CGPM 标称值 g₀）。 */
    inline constexpr double StandardGravityMps2{9.80665};

    /** 场景里的一个可站立面（地面分区）；坐标是内核系定标整数。 */
    struct DemoGroundRegion
    {
        std::int64_t MinX{0};

        std::int64_t MaxX{0};

        std::int64_t MinY{0};

        std::int64_t MaxY{0};

        /** 顶面高度，1/2^24 m。 */
        std::int64_t Height{0};

        std::uint16_t Material{0U};

        std::uint16_t Flags{0U};
    };

    /** 探针布局：一个探针绑定到动画骨架上的某个节点。 */
    struct DemoContactProbe
    {
        /** 角色内探针序号（回填 @ref Contacts::ContactKey::ProbeIndex）。 */
        std::uint32_t ProbeIndex{0U};

        Contacts::ProbeRole Role{Contacts::ProbeRole::ContactProbe};

        Contacts::ContactKind Kind{Contacts::ContactKind::FootToe};

        /** 探针半径，1/2^24 m（物理半径，不含皮肤）。 */
        std::int64_t RadiusRaw{0};

        /** 相对状态位置的偏移，1/2^24 m；为 0 时表示探针就在状态位置上（容体球）。 */
        HostGeometry::KernelRaw3 Offset{};

        /**
         * 绑定的骨骼节点下标；宿主若给出该节点的**场景空间**位置，就用它覆盖 @ref Offset。
         *
         * @c -1 表示这个探针不绑骨骼（例如按固定偏移放置的躯干球）。足端探针必须绑定，
         * 否则脚会与骨架脱节——这正是"每个发力点都要有自己的检测体"（规范 §9.2）的实现方式。
         */
        std::int32_t BoneNode{-1};

        /** 形状：球（默认）或胶囊；胶囊用 @ref CapsuleHalfHeight。 */
        Contacts::ShapeKind Shape{Contacts::ShapeKind::Sphere};

        /** 胶囊半高，1/2^24 m（球忽略）。 */
        std::int64_t CapsuleHalfHeightRaw{0};
    };

    inline constexpr std::size_t MaxDemoProbes{8U};

    /** Demo 后端的逐角色配置。 */
    struct DemoHostCharacterConfig
    {
        /** 恒定物理步长；必须与 @ref Solve / @ref Support 的 dt 口径一致。 */
        Time::TickDelta Delta{1U, 60U, 0U};

        Contacts::SupportPolicy Support{};

        Contacts::ContactSolveConfig Solve{};

        Physics::MediumResponse Medium{};

        Locomotion::LocomotionPattern Pattern{};

        /** 走路档（Ramp 蓄力、低速）。 */
        Locomotion::ImpulseProfile WalkProfile{};

        /** 冲刺档（Ramp 蓄力、高速）。 */
        Locomotion::ImpulseProfile SprintProfile{};

        /** 跳跃档（Instant，一次性冲量）。 */
        Locomotion::ImpulseProfile JumpProfile{};

        /** 每帧允许的最大物理步数，避免掉帧后一次补上几十步。 */
        std::uint32_t MaxPhysicsStepsPerFrame{4U};

        /** 帧步长上限，单位 s。 */
        double MaxFrameDeltaSeconds{0.1};

        /** 角色质量，单位 kg。 */
        double MassKilograms{80.0};

        /** 重力加速度，单位 m/s²。 */
        double Gravity{9.81};

        /** 地面设计牵引系数 @c mu_pattern（与 @ref Pattern 的字段同义，便于单独覆盖）。 */
        double PatternFriction{0.9};

        /** 空中功率预算档位，单位 W（规范附录 A 的 P_air 档位之一）。 */
        double AirPowerBudgetWatts{520.0};

        /** 本帧的探针布局。 */
        DemoContactProbe Probes[MaxDemoProbes]{};

        std::uint32_t ProbeCount{0U};

        /** 容体扫掠半径，1/2^24 m（物理半径 − 皮肤由调用方给出）。 */
        std::int64_t SweepRadiusRaw{0};

        /**
         * 容体形状的胶囊两端（相对模型原点，内核系、1/2^24 m）。
         *
         * 非零时容纳扫掠按**胶囊**做（形状贴合躯干），全零则退回单球。
         * 规范 §9.3 要求包含层是"按状态选定的固定形状组"，胶囊是 M1 的最小可用形态。
         */
        HostGeometry::KernelRaw3 SweepCapsuleA{};

        HostGeometry::KernelRaw3 SweepCapsuleB{};

        /**
         * 主动通道的授权。
         *
         * @c Contacts::SolveContacts 只对**通过门控**的接触开放主动通道：`Grants` 为空时
         * `BaseImpulse` 会被整条撤销（规范 §10.3 规则 ④ 的"无授权不发力"）。`GateKind::Always`
         * 是宿主显式声明"这个通道不受接触类别门控"，因此默认给出这一条。
         */
        Locomotion::AuthorityGrant Thrust{};
    };

    /** 运行期状态：全部值语义 POD，可整块快照。 */
    struct DemoHostCharacter
    {
        Physics::CanonicalState State{};

        Physics::WorkingState Working{};

        Contacts::CollisionSnapshot Snapshot{};

        Contacts::CollisionSnapshot PreviousSnapshot{};

        Contacts::SupportFrame Frame{};

        Contacts::ContactWrench Wrench{};

        Contacts::ContactLedger Ledger{};

        /** 本步构造的接触预算；保留下来供 HUD 与调试层读取牵引数据。 */
        Contacts::ContactBudget Budget{};

        Locomotion::ForcedMomentum PendingForced{};

        Locomotion::ForcedLedger Forced{};

        Physics::StepResult LastResult{};

        std::uint64_t StepIndex{0U};

        /** 本帧命中次数等诊断。 */
        std::uint32_t LastContactCount{0U};

        std::uint32_t LastSweepCount{0U};
    };

    /** 一条探针在角色局部坐标系里的位置（由调用方从动画姿态算出）。 */
    struct DemoProbePosition
    {
        /** 与 @ref DemoContactProbe::ProbeIndex 对应；宿主按它精确匹配，不依赖数组顺序。 */
        std::uint32_t ProbeIndex{0U};

        HostGeometry::KernelRaw3 Offset{};
    };

    /** 一次物理步的输入。 */
    struct DemoStepInput
    {
        HostGeometry::ReferenceWorld World{};

        /** 每探针相对状态位置的偏移；未给出的探针回落到配置里的 @ref DemoContactProbe::Offset。 */
        DemoProbePosition ProbeOffsets[MaxDemoProbes]{};

        std::uint32_t ProbeOffsetCount{0U};

        /** 已仲裁的主动冲量（由意图与牵引混合算出），kg·m/s。 */
        Physics::ImpulseVector BaseImpulse{};

        /** 本步的功率预算，单位 W。 */
        double PowerBudgetWatts{0.0};
    };

    /** 固定物理步的结果。 */
    struct DemoStepResult
    {
        Physics::CanonicalState State{};

        Physics::WorkingState Working{};

        /** 由可通行网格导出的支撑上下文（供下一帧复用）。 */
        Contacts::SupportContext Context{};

        /** 本步实际写入的接触数。 */
        std::uint32_t ContactCount{0U};

        /** 本步容纳扫掠次数。 */
        std::uint32_t SweepCount{0U};
    };

    /**
     * @brief 由 Demo 场景构造内核参考世界。
     *
     * 坐标映射：Demo 是 Y 上（glTF / SDL 惯例），内核是 Z 上，映射为
     * @c 内核(X, Y, Z) = Demo(X, Z, Y)。地面按「顶面 z = 高度、向下 1 m」的盒体给出。
     *
     * @return 世界；超容量时返回已装入的部分并置 @p OutDropped 为被丢弃的图元数。
     */
    [[nodiscard]] HostGeometry::ReferenceWorld BuildDemoHostWorld(const DemoGroundRegion* InGrounds,
                                                                  std::size_t InGroundCount,
                                                                  std::uint32_t* OutDropped = nullptr) noexcept;

    /** @return 默认的人形地面配置（走 / 跑 / 跳三档 + 人形地面模式）。 */
    [[nodiscard]] DemoHostCharacterConfig MakeDemoHostCharacterConfig(double InMassKilograms) noexcept;

    /**
     * @brief 推进一个恒定物理步：探测 → 快照 → 支撑 → 接触求解 → 容纳扫掠。
     *
     * @return 本步的状态、工位层与诊断计数。
     */
    [[nodiscard]] DemoStepResult StepDemoHostCharacter(DemoHostCharacter& InOutCharacter,
                                                       const DemoHostCharacterConfig& InConfig,
                                                       const DemoStepInput& InInput) noexcept;

    /** @return 由规范化状态重建的速度，单位 m/s。 */
    [[nodiscard]] Physics::VelocityVector GetDemoHostVelocity(const DemoHostCharacter& InCharacter) noexcept;
}  // namespace Cbl::Host::Backend
