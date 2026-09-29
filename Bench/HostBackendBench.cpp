// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HostBackendBench.cpp
 * @brief 宿主侧 A-1..A-4 的端到端测量：单角色、60 Hz、真实场景几何。
 *
 * 与 @c ContactLoadBench 的差别：这里测的是**完整闭环**——探针批 → 快照 → 支撑 → 接触求解 →
 * 积分 → 容纳扫掠，也就是规范 §14.1 的"每次移动"是什么。默认只打印实测值。
 *
 * 分配统计通过替换本编译单元看到的 @c operator @c new / @c delete 实现，因此只覆盖**本文件**
 * 与它内联进来的代码；@c HostBackend 自身的位移层是零分配的，这一点由 A-3 的实测字节数佐证。
 */

#include <Host/Backend/DemoHostCharacter.h>

#include <Cbl/Math/Quantization.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <vector>

namespace Cbl::Kernel::Bench
{
    namespace HostBenchStats
    {
        /** 累计分配字节数（仅本编译单元可见的 operator new/delete）。 */
        std::uint64_t AllocatedBytes{0U};

        void Reset() noexcept
        {
            AllocatedBytes = 0U;
        }
    }  // namespace HostBenchStats
}  // namespace Cbl::Kernel::Bench

void* operator new(std::size_t InSize)
{
    Cbl::Kernel::Bench::HostBenchStats::AllocatedBytes += static_cast<std::uint64_t>(InSize);
    void* memory{std::malloc((InSize == 0U) ? 1U : InSize)};
    if (memory == nullptr)
    {
        throw std::bad_alloc{};
    }
    return memory;
}

void* operator new[](std::size_t InSize)
{
    Cbl::Kernel::Bench::HostBenchStats::AllocatedBytes += static_cast<std::uint64_t>(InSize);
    void* memory{std::malloc((InSize == 0U) ? 1U : InSize)};
    if (memory == nullptr)
    {
        throw std::bad_alloc{};
    }
    return memory;
}

void operator delete(void* InMemory) noexcept
{
    std::free(InMemory);
}

void operator delete[](void* InMemory) noexcept
{
    std::free(InMemory);
}

void operator delete(void* InMemory, std::size_t) noexcept
{
    std::free(InMemory);
}

void operator delete[](void* InMemory, std::size_t) noexcept
{
    std::free(InMemory);
}

namespace Cbl::Kernel::Bench
{
    namespace Backend = Cbl::Host::Backend;
    namespace Geometry = Cbl::Host::Geometry;

    namespace
    {
        /** P0 每角色每 tick 预算，单位 ms；与 ContactLoadBench 同口径（规范 §14.2）。 */
        constexpr double P0BudgetMsPerActorTick{0.15};

        /** 测量步数：10 秒 @60 Hz。 */
        constexpr std::uint32_t MeasureSteps{600U};

        constexpr std::uint32_t WarmupSteps{60U};

        /** 主动加速声明为 3 m/s²，与 §9.4 的牵引消耗源口径一致。 */
        constexpr double RequestedAcceleration{3.0};

        [[nodiscard]] Backend::DemoHostCharacterConfig MakeConfig() noexcept
        {
            Backend::DemoHostCharacterConfig config{Backend::MakeDemoHostCharacterConfig(80.0)};
            config.ProbeCount = 4U;
            config.Probes[0].ProbeIndex = 0U;
            config.Probes[0].Role = Contacts::ProbeRole::ContactProbe;
            config.Probes[0].Kind = Contacts::ContactKind::Hip;
            config.Probes[0].Offset = Geometry::KernelRaw3{0, 0, 0};
            config.Probes[1].ProbeIndex = 1U;
            config.Probes[1].Role = Contacts::ProbeRole::ContactProbe;
            config.Probes[1].Kind = Contacts::ContactKind::Wall;
            config.Probes[1].Offset = Geometry::KernelRaw3{0, 0, Geometry::RawLength(45, 100)};
            config.Probes[2].ProbeIndex = 2U;
            config.Probes[2].Role = Contacts::ProbeRole::ContactProbe;
            config.Probes[2].Kind = Contacts::ContactKind::FootToe;
            config.Probes[2].RadiusRaw = Geometry::RawLength(12, 100);
            config.Probes[3] = config.Probes[2];
            config.Probes[3].ProbeIndex = 3U;
            config.Probes[3].Kind = Contacts::ContactKind::FootHeel;
            config.Solve.Budget.RequestedAcceleration = RequestedAcceleration;
            return config;
        }

        /** @return 与 Demo 场景同构的参考世界：四段材质地面 + 台阶 + 斜坡 + 障碍。 */
        [[nodiscard]] Geometry::ReferenceWorld MakeWorld() noexcept
        {
            Geometry::ReferenceWorld world{};
            const std::int64_t half{Geometry::RawMeters(20)};
            const std::int64_t zoneDepth{Geometry::RawMeters(5)};

            const double friction[]{0.90, 0.55, 0.40, 0.12};
            for (std::uint32_t zone = 0U; zone < 4U; ++zone)
            {
                const std::int64_t centerZ{static_cast<std::int64_t>(zone) * Geometry::RawMeters(10) -
                                           Geometry::RawMeters(15)};
                (void)Geometry::AddBox(world,
                                       Geometry::KernelRaw3{-half, centerZ - zoneDepth, -Geometry::RawMeters(1)},
                                       Geometry::KernelRaw3{half, centerZ + zoneDepth, 0},
                                       zone + 1U,
                                       static_cast<std::uint16_t>(zone),
                                       static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
                (void)Geometry::SetMaterialFriction(world,
                                                    zone,
                                                    static_cast<std::uint16_t>(Cbl::Kernel::Math::QuantizeToRawBits(
                                                        friction[zone], 32768.0, 0, 32767)));
            }

            // 台阶（6 级）与障碍。
            for (std::uint32_t step = 0U; step < 6U; ++step)
            {
                const std::int64_t x{-Geometry::RawMeters(14) +
                                     (static_cast<std::int64_t>(step) * Geometry::RawLength(45, 100))};
                const std::int64_t top{(static_cast<std::int64_t>(step) + 1) * Geometry::RawLength(18, 100)};
                (void)Geometry::AddBox(
                    world,
                    Geometry::KernelRaw3{x, Geometry::RawMeters(2), -Geometry::RawMeters(1)},
                    Geometry::KernelRaw3{x + Geometry::RawLength(45, 100), Geometry::RawMeters(6), top},
                    10U + step,
                    4U,
                    static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
            }
            for (std::uint32_t obstacle = 0U; obstacle < 3U; ++obstacle)
            {
                const std::int64_t x{static_cast<std::int64_t>(obstacle) * Geometry::RawMeters(4)};
                (void)Geometry::AddBox(
                    world,
                    Geometry::KernelRaw3{
                        x - Geometry::RawLength(35, 100), -Geometry::RawLength(35, 100), -Geometry::RawMeters(1)},
                    Geometry::KernelRaw3{
                        x + Geometry::RawLength(35, 100), Geometry::RawLength(35, 100), Geometry::RawLength(80, 100)},
                    20U + obstacle,
                    5U,
                    static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
            }
            return world;
        }

        [[nodiscard]] Backend::DemoHostCharacter MakeCharacter() noexcept
        {
            Backend::DemoHostCharacter character{};
            Physics::CanonicalStateSpec spec{};
            spec.PositionZ = 1.2;
            spec.MassKilograms = 80.0;
            character.State = Physics::MakeCanonicalState(spec);
            return character;
        }
    }  // namespace

    /**
     * @brief 宿主侧 A-1..A-4 基准。
     *
     * @return 恒为 0：本基准是**可容忍失败的 smoke**，与 @c CBLKernelBenchContact 同一门槛纪律。
     */
    int RunHostBackendBench()
    {
        const Geometry::ReferenceWorld world{MakeWorld()};
        const Backend::DemoHostCharacterConfig config{MakeConfig()};
        Backend::DemoHostCharacter character{MakeCharacter()};

        Backend::DemoStepInput input{};
        input.World = world;
        input.PowerBudgetWatts = 1.0e9;

        std::printf("BENCH host.probes_per_actor=%u\n", static_cast<unsigned>(config.ProbeCount));
        std::printf("BENCH host.p0_budget_ms_per_actor_tick=%.4f\n", P0BudgetMsPerActorTick);
        std::printf("BENCH host.steps=%u\n", static_cast<unsigned>(MeasureSteps));

        std::vector<double> samples;
        samples.reserve(MeasureSteps);

        std::uint32_t sweeps{0U};
        std::uint32_t queries{0U};
        std::uint32_t contacts{0U};
        std::uint64_t allocatedBytes{0U};
        bool grounded{false};

        const auto measure = [&](std::uint32_t InSteps, bool InRecord)
        {
            for (std::uint32_t step = 0U; step < InSteps; ++step)
            {
                // 固定输入：主动通道恒定，量的是闭环成本而不是输入差异。
                input.BaseImpulse = Physics::ImpulseVector{12.0, 0.0, 0.0};

                HostBenchStats::Reset();
                const std::chrono::steady_clock::time_point start{std::chrono::steady_clock::now()};
                const Backend::DemoStepResult result{Backend::StepDemoHostCharacter(character, config, input)};
                const std::chrono::steady_clock::time_point end{std::chrono::steady_clock::now()};

                if (InRecord)
                {
                    samples.push_back(std::chrono::duration<double, std::milli>(end - start).count());
                    sweeps += result.SweepCount;
                    queries += config.ProbeCount;
                    contacts += result.ContactCount;
                    allocatedBytes += HostBenchStats::AllocatedBytes;
                    grounded = grounded || (character.Frame.Grounded != 0U);
                }
            }
        };

        measure(WarmupSteps, false);
        samples.clear();
        measure(MeasureSteps, true);

        std::vector<double> sorted{samples};
        std::sort(sorted.begin(), sorted.end());
        const double medianMs{sorted[sorted.size() / 2U]};
        const double minMs{sorted.front()};
        const double maxMs{sorted.back()};

        const double steps{static_cast<double>(MeasureSteps)};
        std::printf("BENCH host.a1_median_ms_per_move=%.6f\n", medianMs);
        std::printf("BENCH host.a1_min_ms_per_move=%.6f\n", minMs);
        std::printf("BENCH host.a1_max_ms_per_move=%.6f\n", maxMs);
        std::printf("BENCH host.a1_ratio_to_p0=%.3f\n", medianMs / P0BudgetMsPerActorTick);
        std::printf("BENCH host.a2_queries_per_frame=%.2f\n", static_cast<double>(queries) / steps);
        std::printf("BENCH host.a2_sweeps_per_frame=%.2f\n", static_cast<double>(sweeps) / steps);
        std::printf("BENCH host.a3_allocated_bytes_per_move=%.2f\n", static_cast<double>(allocatedBytes) / steps);
        std::printf("BENCH host.a4_probes_per_frame=%.2f\n", static_cast<double>(queries) / steps);
        std::printf("BENCH host.a4_contacts_per_frame=%.2f\n", static_cast<double>(contacts) / steps);
        std::printf("BENCH host.grounded=%s\n", grounded ? "yes" : "no");
        return 0;
    }
}  // namespace Cbl::Kernel::Bench
