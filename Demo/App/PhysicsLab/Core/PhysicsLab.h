// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PhysicsLab.h
 * @brief 纯物理会话：只依赖 Kernel / HostBackend / HostGeometry，不依赖 Anim。
 */

#pragma once

#include <Demo/Reference/Host/Backend/DemoHostCharacter.h>
#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <cstdint>

namespace Cbl::Demo::PhysicsLab
{
    enum class PhysicsWorldKind : std::uint8_t
    {
        Flat = 0,
        Slope = 1,
        Stairs = 2,
    };

    enum class PhysicsScenario : std::uint8_t
    {
        Idle = 0,
        WalkForward = 1,
        StrafeLeft = 2,
        StrafeRight = 3,
        Turn = 4,
        Stop = 5,
        Slope = 6,
        Stairs = 7,
    };

    struct PhysicsLabConfig
    {
        PhysicsWorldKind World{PhysicsWorldKind::Flat};
        std::uint32_t MassKilograms{80U};
    };

    struct PhysicsLabInput
    {
        double ForwardAxis{0.0};
        double RightAxis{0.0};
        bool Sprint{false};
    };

    struct PhysicsLabReport
    {
        double PositionX{0.0};
        double PositionY{0.0};
        double PositionZ{0.0};
        double SpeedMps{0.0};
        bool Grounded{false};
        std::uint32_t ContactCount{0U};
        std::uint32_t ShapeSweepCount{0U};
        std::uint64_t StateHash{0U};
        bool Finite{false};
    };

    class PhysicsLabSession
    {
    public:
        [[nodiscard]] bool Initialize(const PhysicsLabConfig& InConfig) noexcept;

        void Reset() noexcept;

        void Step(const PhysicsLabInput& InInput) noexcept;

        [[nodiscard]] const Host::Backend::DemoHostCharacter& Character() const noexcept;

        [[nodiscard]] const Host::Backend::DemoHostCharacterConfig& HostConfig() const noexcept;

        [[nodiscard]] const Host::Geometry::ReferenceWorld& World() const noexcept;

        [[nodiscard]] const PhysicsLabReport& Report() const noexcept;

        [[nodiscard]] std::uint64_t CurrentHash() const noexcept;

    private:
        Host::Backend::DemoHostCharacterConfig Config{};
        Host::Backend::DemoHostCharacter CharacterState{};
        Host::Backend::DemoStepInput StepInput{};
        Host::Geometry::ReferenceWorld ReferenceWorld{};
        PhysicsLabReport LastReport{};
        std::uint64_t Hash{0U};
        double HoldSeconds{0.0};
        double FixedDelta{1.0 / 60.0};
        bool Initialized{false};

        void BuildWorld(PhysicsWorldKind InWorldKind) noexcept;
        void RefreshReport() noexcept;
    };

    [[nodiscard]] const char* PhysicsWorldName(PhysicsWorldKind InKind) noexcept;
    [[nodiscard]] const char* PhysicsScenarioName(PhysicsScenario InScenario) noexcept;
    [[nodiscard]] bool ParsePhysicsScenario(const char* InText, PhysicsScenario& OutScenario) noexcept;
    [[nodiscard]] PhysicsLabInput SampleScenario(PhysicsScenario InScenario, std::uint32_t InTick) noexcept;
}  // namespace Cbl::Demo::PhysicsLab
