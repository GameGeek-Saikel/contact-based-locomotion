// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PhysicsLab.cpp
 * @brief 纯物理会话实现：不读取动画状态，不调用 Kernel 之外的动画系统。
 */

#include <PhysicsLab/Core/PhysicsLab.h>

#include <Demo/Reference/Host/Backend/HostInput.h>

#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Locomotion/ImpulseProfile.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace
{
    namespace Backend = Cbl::Host::Backend;
    namespace Geometry = Cbl::Host::Geometry;
    namespace Kernel = Cbl::Kernel;
    namespace Physics = Cbl::Kernel::Physics;
    namespace Contacts = Cbl::Kernel::Contacts;
    namespace Locomotion = Cbl::Kernel::Locomotion;
    namespace Time = Cbl::Kernel::Time;

    [[nodiscard]] Geometry::KernelRaw3 Raw3(std::int64_t InX, std::int64_t InY, std::int64_t InZ) noexcept
    {
        return Geometry::KernelRaw3{InX, InY, InZ};
    }

    [[nodiscard]] constexpr std::uint16_t SupportFlags() noexcept
    {
        return static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
    }

    constexpr double StartHeightMeters{0.92};

    [[nodiscard]] bool IsFinite(double InValue) noexcept
    {
        return std::isfinite(InValue);
    }
}  // namespace

namespace Cbl::Demo::PhysicsLab
{
    bool PhysicsLabSession::Initialize(const PhysicsLabConfig& InConfig) noexcept
    {
        Config = Backend::MakeDemoHostCharacterConfig(static_cast<double>(InConfig.MassKilograms));

        // 纯物理 Lab 没有动画骨架，无法逐帧拟合脚盒。用一个根固定的躯干胶囊承担包含层：
        // 它既能挡住墙/台阶，也能让角色在斜坡上被“抬”起来，而不是从坡下穿过去。
        if (Config.ProbeCount < Host::Backend::MaxDemoProbes)
        {
            Backend::DemoContactProbe& capsule{Config.Probes[Config.ProbeCount]};
            capsule = Backend::DemoContactProbe{};
            capsule.ProbeIndex = Config.ProbeCount;
            capsule.Role = Contacts::ProbeRole::Both;
            capsule.Kind = Contacts::ContactKind::Hip;
            capsule.Shape = Contacts::ShapeKind::Capsule;
            capsule.RadiusRaw = Geometry::RawLength(3, 10);
            capsule.CapsuleHalfHeightRaw = Geometry::RawLength(3, 5);
            capsule.BoneNode = -1;
            ++Config.ProbeCount;
        }
        FixedDelta = 1.0 / 60.0;
        Config.Delta = Time::TickDelta{1U, 60U, 0U};
        Config.Solve.DeltaSeconds = FixedDelta;
        Config.Solve.Budget = Locomotion::MakeContactBudgetConfig(Config.MassKilograms, Config.Gravity, 0.0, 0.0);
        Config.Thrust = Backend::MakeThrustGrant(Config.WalkProfile.BudgetWatts, Config.WalkProfile.VTargetMps, 1U);
        BuildWorld(InConfig.World);
        StepInput = Backend::DemoStepInput{};
        StepInput.World = ReferenceWorld;
        Initialized = true;
        Reset();
        return ReferenceWorld.BoxCount > 0U;
    }

    void PhysicsLabSession::Reset() noexcept
    {
        CharacterState = Backend::DemoHostCharacter{};
        Hash = 0U;
        HoldSeconds = 0.0;

        Physics::CanonicalStateSpec spec{};
        spec.PositionX = 0.0;
        spec.PositionY = 0.0;
        spec.PositionZ = StartHeightMeters;
        spec.MassKilograms = Config.MassKilograms;
        CharacterState.State = Physics::MakeCanonicalState(spec);
        RefreshReport();
    }

    void PhysicsLabSession::Step(const PhysicsLabInput& InInput) noexcept
    {
        if (!Initialized)
        {
            return;
        }

        const Locomotion::ImpulseProfile& profile{InInput.Sprint ? Config.SprintProfile : Config.WalkProfile};
        Backend::HostMoveInput moveInput{};
        moveInput.ForwardAxis = InInput.ForwardAxis;
        moveInput.RightAxis = InInput.RightAxis;
        moveInput.ForwardX = 0.0;
        moveInput.ForwardY = 1.0;
        moveInput.RightX = -1.0;
        moveInput.RightY = 0.0;
        moveInput.Profile = &profile;
        moveInput.Sprint = InInput.Sprint;
        moveInput.Tick = CharacterState.StepIndex;

        const Locomotion::MotionIntent intent{Backend::ResolveIntentFromAxes(moveInput)};
        const bool hasDirection{(intent.DesiredDirX != 0.0) || (intent.DesiredDirY != 0.0)};
        if (hasDirection)
        {
            HoldSeconds += FixedDelta;
        }
        else
        {
            HoldSeconds = 0.0;
        }
        const double charge{Locomotion::ComputeCharge(profile, HoldSeconds)};
        const Physics::VelocityVector velocity{Physics::GetVelocity(CharacterState.State)};
        const Physics::VelocityVector intentDir{intent.DesiredDirX, intent.DesiredDirY, 0.0};
        const double requestedAcceleration{
            Locomotion::ComputeGroundAcceleration(profile, velocity, intentDir, Config.MassKilograms, FixedDelta) *
            charge};
        const Contacts::TractionBudget traction{Contacts::MakeTractionBudget(CharacterState.Budget,
                                                                             Config.MassKilograms,
                                                                             Config.Gravity,
                                                                             Config.Pattern.Alpha,
                                                                             Config.Pattern.MuPattern)};
        const Physics::ImpulseVector impulse{Locomotion::ComputeBlendedTractionImpulse(
            traction, intentDir, requestedAcceleration, Config.MassKilograms, FixedDelta)};

        Config.Solve.Budget =
            Locomotion::MakeContactBudgetConfig(Config.MassKilograms, Config.Gravity, requestedAcceleration, 0.0);
        Config.Solve.PowerBudgetWatts = profile.BudgetWatts;
        Config.Thrust = Backend::MakeThrustGrant(profile.BudgetWatts, profile.VTargetMps, 1U);
        StepInput.World = ReferenceWorld;
        StepInput.BaseImpulse = impulse;
        StepInput.PowerBudgetWatts = profile.BudgetWatts;
        StepInput.ProbeOffsetCount = 0U;

        (void)Backend::StepDemoHostCharacter(CharacterState, Config, StepInput);
        Hash = Kernel::Replay::HashState(CharacterState.State, Hash);
        RefreshReport();
    }

    const Backend::DemoHostCharacter& PhysicsLabSession::Character() const noexcept
    {
        return CharacterState;
    }

    const Backend::DemoHostCharacterConfig& PhysicsLabSession::HostConfig() const noexcept
    {
        return Config;
    }

    const Geometry::ReferenceWorld& PhysicsLabSession::World() const noexcept
    {
        return ReferenceWorld;
    }

    const PhysicsLabReport& PhysicsLabSession::Report() const noexcept
    {
        return LastReport;
    }

    std::uint64_t PhysicsLabSession::CurrentHash() const noexcept
    {
        return Hash;
    }

    void PhysicsLabSession::BuildWorld(PhysicsWorldKind InWorldKind) noexcept
    {
        ReferenceWorld = Geometry::ReferenceWorld{};
        (void)Geometry::SetMaterialFriction(ReferenceWorld, 0U, 29491U);
        const std::uint16_t flags{SupportFlags()};

        // 平地：顶面 z = 0，覆盖 [-100, 100] m。
        (void)Geometry::AddBox(ReferenceWorld,
                               Raw3(Geometry::RawMeters(-100), Geometry::RawMeters(-100), Geometry::RawMeters(-1)),
                               Raw3(Geometry::RawMeters(100), Geometry::RawMeters(100), 0),
                               1U,
                               0U,
                               flags);

        if (InWorldKind == PhysicsWorldKind::Slope)
        {
            const std::uint32_t mesh{Geometry::AddMesh(ReferenceWorld, 2U, 0U, flags)};
            const std::int64_t x0{Geometry::RawMeters(-3)};
            const std::int64_t x1{Geometry::RawMeters(3)};
            // 坡从出生点开始，避免在 y=2 处形成一道竖直的“坡前缘”，把胶囊卡住。
            const std::int64_t y0{0};
            const std::int64_t y1{Geometry::RawMeters(8)};
            const std::int64_t z0{0};
            const std::int64_t z1{Geometry::RawLength(8, 5)};
            // +Y 是 Demo 的前向（内核系）；坡沿 +Y 上升，角色直接走上去。
            (void)Geometry::AddMeshTriangle(ReferenceWorld, mesh, Raw3(x0, y0, z0), Raw3(x1, y0, z1), Raw3(x1, y1, z1));
            (void)Geometry::AddMeshTriangle(ReferenceWorld, mesh, Raw3(x0, y0, z0), Raw3(x1, y1, z1), Raw3(x0, y1, z0));
        }
        else if (InWorldKind == PhysicsWorldKind::Stairs)
        {
            constexpr int32_t StepCount{6};
            constexpr int64_t StepDepth{Geometry::RawMeters(1) / 2};
            constexpr int64_t Rise{Geometry::RawLength(18, 100)};
            for (int32_t step{0}; step < StepCount; ++step)
            {
                const std::int64_t y0{Geometry::RawMeters(2) + (StepDepth * step)};
                const std::int64_t y1{y0 + StepDepth};
                const std::int64_t top{Rise * static_cast<std::int64_t>(step + 1)};
                (void)Geometry::AddBox(ReferenceWorld,
                                       Raw3(Geometry::RawMeters(-3), y0, Geometry::RawMeters(-1)),
                                       Raw3(Geometry::RawMeters(3), y1, top),
                                       static_cast<std::uint32_t>(step + 3),
                                       0U,
                                       flags);
            }
        }
    }

    void PhysicsLabSession::RefreshReport() noexcept
    {
        const Physics::VelocityVector velocity{Physics::GetVelocity(CharacterState.State)};
        LastReport.PositionX = Kernel::Math::DequantizePosition(CharacterState.State.PositionX);
        LastReport.PositionY = Kernel::Math::DequantizePosition(CharacterState.State.PositionY);
        LastReport.PositionZ = Kernel::Math::DequantizePosition(CharacterState.State.PositionZ);
        LastReport.SpeedMps = std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y));
        LastReport.Grounded = CharacterState.Frame.Grounded != 0U;
        LastReport.ContactCount = CharacterState.LastContactCount;
        LastReport.ShapeSweepCount = CharacterState.LastShapeSweepCount;
        LastReport.StateHash = Hash;
        LastReport.Finite = IsFinite(LastReport.PositionX) && IsFinite(LastReport.PositionY) &&
                            IsFinite(LastReport.PositionZ) && IsFinite(LastReport.SpeedMps);
    }

    const char* PhysicsWorldName(PhysicsWorldKind InKind) noexcept
    {
        switch (InKind)
        {
            case PhysicsWorldKind::Flat:
                return "flat";
            case PhysicsWorldKind::Slope:
                return "slope";
            case PhysicsWorldKind::Stairs:
                return "stairs";
        }
        return "flat";
    }

    const char* PhysicsScenarioName(PhysicsScenario InScenario) noexcept
    {
        switch (InScenario)
        {
            case PhysicsScenario::Idle:
                return "idle";
            case PhysicsScenario::WalkForward:
                return "walk";
            case PhysicsScenario::StrafeLeft:
                return "strafe_left";
            case PhysicsScenario::StrafeRight:
                return "strafe_right";
            case PhysicsScenario::Turn:
                return "turn";
            case PhysicsScenario::Stop:
                return "stop";
            case PhysicsScenario::Slope:
                return "slope";
            case PhysicsScenario::Stairs:
                return "stairs";
        }
        return "idle";
    }

    bool ParsePhysicsScenario(const char* InText, PhysicsScenario& OutScenario) noexcept
    {
        if (InText == nullptr)
        {
            return false;
        }
        for (std::uint8_t index{0U}; index < static_cast<std::uint8_t>(PhysicsScenario::Stairs) + 1U; ++index)
        {
            const auto scenario{static_cast<PhysicsScenario>(index)};
            if (std::strcmp(InText, PhysicsScenarioName(scenario)) == 0)
            {
                OutScenario = scenario;
                return true;
            }
        }
        return false;
    }

    PhysicsLabInput SampleScenario(PhysicsScenario InScenario, std::uint32_t InTick) noexcept
    {
        PhysicsLabInput input{};
        switch (InScenario)
        {
            case PhysicsScenario::Idle:
                break;
            case PhysicsScenario::WalkForward:
                input.ForwardAxis = 1.0;
                break;
            case PhysicsScenario::StrafeLeft:
                input.RightAxis = -1.0;
                break;
            case PhysicsScenario::StrafeRight:
                input.RightAxis = 1.0;
                break;
            case PhysicsScenario::Turn:
                input.ForwardAxis = (InTick < 60U) ? 1.0 : 0.0;
                input.RightAxis = (InTick >= 60U) ? 1.0 : 0.0;
                break;
            case PhysicsScenario::Stop:
                input.ForwardAxis = (InTick < 60U) ? 1.0 : 0.0;
                break;
            case PhysicsScenario::Slope:
            case PhysicsScenario::Stairs:
                input.ForwardAxis = 1.0;
                break;
        }
        input.Sprint = (InScenario == PhysicsScenario::WalkForward) && (InTick > 180U);
        return input;
    }
}  // namespace Cbl::Demo::PhysicsLab
