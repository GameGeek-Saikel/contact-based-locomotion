// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PhysicsLabMain.cpp
 * @brief Headless physics lab：固定脚本、固定 tick、状态哈希，不初始化 SDL/GL。
 */

#include <PhysicsLab/Core/PhysicsLab.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace
{
    namespace Lab = Cbl::Demo::PhysicsLab;

    void PrintUsage() noexcept
    {
        std::printf("CBLPhysicsLab: headless physics-only lab\n"
                    "  --scenario idle|walk|strafe_left|strafe_right|turn|stop|slope|stairs\n"
                    "  --world flat|slope|stairs\n"
                    "  --frames N\n"
                    "  --hash-every N\n"
                    "  --trace-physics\n");
    }

    [[nodiscard]] bool ParseWorld(const char* InText, Lab::PhysicsWorldKind& OutWorld) noexcept
    {
        if (InText == nullptr)
        {
            return false;
        }
        if (std::strcmp(InText, "flat") == 0)
        {
            OutWorld = Lab::PhysicsWorldKind::Flat;
            return true;
        }
        if (std::strcmp(InText, "slope") == 0)
        {
            OutWorld = Lab::PhysicsWorldKind::Slope;
            return true;
        }
        if (std::strcmp(InText, "stairs") == 0)
        {
            OutWorld = Lab::PhysicsWorldKind::Stairs;
            return true;
        }
        return false;
    }
}  // namespace

namespace Cbl::Demo
{
    int RunPhysicsHeadless(int argc, char** argv)
    {
        Lab::PhysicsScenario scenario{Lab::PhysicsScenario::WalkForward};
        Lab::PhysicsWorldKind world{Lab::PhysicsWorldKind::Flat};
        std::uint32_t frames{600U};
        std::uint32_t hashEvery{60U};
        bool trace{false};
        bool worldExplicit{false};

        for (int index{1}; index < argc; ++index)
        {
            const char* argument{argv[index]};
            if (std::strcmp(argument, "--help") == 0)
            {
                PrintUsage();
                return 0;
            }
            if ((std::strcmp(argument, "--scenario") == 0) && ((index + 1) < argc))
            {
                if (!Lab::ParsePhysicsScenario(argv[++index], scenario))
                {
                    std::fprintf(stderr, "unknown scenario: %s\n", argv[index]);
                    return 2;
                }
                continue;
            }
            if ((std::strcmp(argument, "--world") == 0) && ((index + 1) < argc))
            {
                if (!ParseWorld(argv[++index], world))
                {
                    std::fprintf(stderr, "unknown world: %s\n", argv[index]);
                    return 2;
                }
                worldExplicit = true;
                continue;
            }
            if ((std::strcmp(argument, "--frames") == 0) && ((index + 1) < argc))
            {
                frames = static_cast<std::uint32_t>(std::max(1, std::atoi(argv[++index])));
                continue;
            }
            if ((std::strcmp(argument, "--hash-every") == 0) && ((index + 1) < argc))
            {
                hashEvery = static_cast<std::uint32_t>(std::max(1, std::atoi(argv[++index])));
                continue;
            }
            if (std::strcmp(argument, "--trace-physics") == 0)
            {
                trace = true;
                continue;
            }
            std::fprintf(stderr, "unknown argument: %s\n", argument);
            PrintUsage();
            return 2;
        }

        if (!worldExplicit)
        {
            if (scenario == Lab::PhysicsScenario::Slope)
            {
                world = Lab::PhysicsWorldKind::Slope;
            }
            else if (scenario == Lab::PhysicsScenario::Stairs)
            {
                world = Lab::PhysicsWorldKind::Stairs;
            }
        }

        Lab::PhysicsLabConfig config{};
        config.World = world;

        Lab::PhysicsLabSession session{};
        if (!session.Initialize(config))
        {
            std::fprintf(stderr, "physics lab initialization failed\n");
            return 1;
        }

        std::printf("PHYS start scenario=%s world=%s frames=%u\n",
                    Lab::PhysicsScenarioName(scenario),
                    Lab::PhysicsWorldName(world),
                    frames);

        for (std::uint32_t tick{0U}; tick < frames; ++tick)
        {
            const Lab::PhysicsLabInput input{Lab::SampleScenario(scenario, tick)};
            session.Step(input);
            const Lab::PhysicsLabReport& report{session.Report()};
            if (!report.Finite)
            {
                std::fprintf(stderr, "PHYS non-finite at tick %u\n", tick);
                return 3;
            }
            if (trace || ((tick % hashEvery) == 0U) || ((tick + 1U) == frames))
            {
                std::printf("PHYS tick=%u hash=%016llX pos=(%.4f,%.4f,%.4f) speed=%.4f grounded=%u "
                            "contacts=%u sweeps=%u\n",
                            tick,
                            static_cast<unsigned long long>(report.StateHash),
                            report.PositionX,
                            report.PositionY,
                            report.PositionZ,
                            report.SpeedMps,
                            report.Grounded ? 1U : 0U,
                            report.ContactCount,
                            report.ShapeSweepCount);
            }
        }

        const Lab::PhysicsLabReport& report{session.Report()};
        std::printf("PHYS done hash=%016llX pos=(%.4f,%.4f,%.4f) speed=%.4f\n",
                    static_cast<unsigned long long>(report.StateHash),
                    report.PositionX,
                    report.PositionY,
                    report.PositionZ,
                    report.SpeedMps);
        return 0;
    }
}  // namespace Cbl::Demo
