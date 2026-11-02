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

#include <Cbl/Host/Backend/DemoHostCharacter.h>

#include <Cbl/Math/Quantization.h>

#include <algorithm>
#include <chrono>
#include <cmath>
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
            // 躯干球用 @c Both：它既写接触，又充当包含层形状组的唯一凸体（规范 §9.3），
            // 与 Demo 装配前的默认配置同口径，A-2 的几何扫掠数因此仍是 1 × 命令数。
            config.Probes[0].ProbeIndex = 0U;
            config.Probes[0].Role = Contacts::ProbeRole::Both;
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

        /**
         * @return **Demo 实机 @c stand 形状组**（规范 §9.3 的默认档）：1 个根固定躯干胶囊
         *         + 4 个跟骨骼的趾 / 跟盒。装配走 @ref Backend::BuildDemoStandProbes——与
         *         @c DemoRunner 和 @c Test/Demo/HostBackendTest.cpp 是**同一份实现**。
         *
         * 基准没有 glTF 资产，因此把 Demo 的实测拟合值硬编码进装配输入（与测试的
         * @c MakeDemoStandInput 同源：模型空间盒心 / 半长取 @c DemoRunner 的「脚盒:」打印）。
         * 基准也没有骨架，跟骨骼子体拿不到每帧姿态，后端按约定回落到 @ref DemoContactProbe::Offset
         * ——装配函数已把**绑定姿势的状态相对偏移**写在那里。
         */
        [[nodiscard]] Backend::DemoHostCharacterConfig MakeStandGroupConfig() noexcept
        {
            // Demo @c stand 的实机拟合值（模型系、单位 m；见 DemoRunner 的「脚盒:」打印）。
            constexpr double CenterX[4]{0.0995, 0.0988, -0.0995, -0.0988};
            constexpr double CenterZ[4]{0.1606, 0.0129, 0.1606, 0.0129};
            constexpr double BottomY[4]{0.00046, 0.00157, 0.00046, 0.00157};
            constexpr double HalfX[4]{0.0558, 0.0562, 0.0558, 0.0562};
            constexpr double HalfY[4]{0.0243, 0.0553, 0.0243, 0.0553};
            constexpr double HalfZ[4]{0.0449, 0.1106, 0.0449, 0.1106};
            constexpr std::int32_t BoneNodes[4]{54, 55, 59, 60};

            // 与 DemoRunner 的 @c RawFromMeters 同一口径（先取整到 mm）。
            const auto toRaw = [](double InMeters) noexcept -> std::int64_t
            { return Geometry::RawLength(static_cast<std::int64_t>(std::llround(InMeters * 1000.0)), 1000); };

            Backend::DemoStandAssemblyInput input{};
            input.CapsuleRadiusMeters = 0.4;
            input.CapsuleHalfHeightMeters = 0.515;
            input.ModelOriginOffsetMeters = -0.915;
            input.FootCount = 4U;
            for (std::uint32_t index{0U}; index < 4U; ++index)
            {
                Backend::DemoFootSubBody& foot{input.Feet[index]};
                foot.BoneNode = BoneNodes[index];
                foot.Kind = ((index % 2U) == 0U) ? Contacts::ContactKind::FootToe : Contacts::ContactKind::FootHeel;
                foot.HalfExtents = Geometry::KernelRaw3{toRaw(HalfX[index]), toRaw(HalfY[index]), toRaw(HalfZ[index])};
                // 绑定姿势下骨骼局部空间 == 模型空间：基准没有骨架时两者同值。
                const double centerY{BottomY[index] + HalfY[index]};
                foot.LocalCenter = Geometry::KernelRaw3{toRaw(CenterX[index]), toRaw(centerY), toRaw(CenterZ[index])};
                foot.ModelCenter = foot.LocalCenter;
                foot.LocalRotationW = 32767;  // 单位四元数（基准无骨架，盒局部轴 = 模型轴）
            }

            Backend::DemoHostCharacterConfig config{Backend::MakeDemoHostCharacterConfig(80.0)};
            (void)Backend::BuildDemoStandProbes(input, config);

            // 与默认档同口径的主动加速声明（规范 §9.4 的牵引消耗源），闭环输入因此可比。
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

        /**
         * @return 平地变体：一块无台阶 / 无障碍的大地面。
         *
         * 规范 §14.1 要求 A-2（碰撞查询与扫掠次数）在**平地与复杂地形分别测量**；@ref MakeWorld 是复杂
         * 地形，本函数补上平地那一轮，其余闭环输入（60 Hz、600 步、主动加速 3 m/s²）完全一致。材质 0 的
         * 摩擦取 0.90，与复杂地形第一段地面同值。
         */
        [[nodiscard]] Geometry::ReferenceWorld MakeFlatWorld() noexcept
        {
            Geometry::ReferenceWorld world{};
            const std::int64_t half{Geometry::RawMeters(60)};
            (void)Geometry::AddBox(world,
                                   Geometry::KernelRaw3{-half, -half, -Geometry::RawMeters(1)},
                                   Geometry::KernelRaw3{half, half, 0},
                                   1U,
                                   0U,
                                   static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
            (void)Geometry::SetMaterialFriction(
                world, 0U, static_cast<std::uint16_t>(Cbl::Kernel::Math::QuantizeToRawBits(0.90, 32768.0, 0, 32767)));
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
     * @param InStandGroup 用 Demo 实机 @c stand 形状组（1 个包含体 + 4 个接触探针，见
     *        @ref MakeStandGroupConfig）跑同一套闭环；false 时是默认的单包含体配置（@ref MakeConfig）。
     * @param InFlatTerrain 用平地变体世界（@ref MakeFlatWorld）；false 时是复杂地形（@ref MakeWorld）。
     *        规范 §14.1 要求 A-2 在平地与复杂地形**分别测量**。
     * @return 恒为 0：本基准是**可容忍失败的 smoke**，与 @c CBLKernelBenchContact 同一门槛纪律。
     */
    int RunHostBackendBench(bool InStandGroup, bool InFlatTerrain)
    {
        const Geometry::ReferenceWorld world{InFlatTerrain ? MakeFlatWorld() : MakeWorld()};
        const Backend::DemoHostCharacterConfig config{InStandGroup ? MakeStandGroupConfig() : MakeConfig()};
        Backend::DemoHostCharacter character{MakeCharacter()};

        Backend::DemoStepInput input{};
        input.World = world;
        input.PowerBudgetWatts = 1.0e9;

        // 这一轮的身份：包含层档位（规范 §9.3）与地形（§14.1 A-2 的平地 / 复杂覆盖）。默认路径两项都不变。
        std::uint32_t containmentShapes{0U};
        for (std::uint32_t index = 0U; index < config.ProbeCount; ++index)
        {
            containmentShapes += Backend::IsDemoContainmentProbe(config.Probes[index]) ? 1U : 0U;
        }
        std::printf("BENCH host.config=%s\n", InStandGroup ? "demo-stand-1-shape" : "default-single-shape");
        std::printf("BENCH host.terrain=%s\n", InFlatTerrain ? "flat" : "complex");
        std::printf("BENCH host.containment_shapes=%u\n", static_cast<unsigned>(containmentShapes));
        std::printf("BENCH host.probes_per_actor=%u\n", static_cast<unsigned>(config.ProbeCount));
        std::printf("BENCH host.p0_budget_ms_per_actor_tick=%.4f\n", P0BudgetMsPerActorTick);
        std::printf("BENCH host.steps=%u\n", static_cast<unsigned>(MeasureSteps));

        std::vector<double> samples;
        samples.reserve(MeasureSteps);

        std::uint32_t sweeps{0U};
        std::uint32_t sweepCommands{0U};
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
                    // A-2 的"扫掠次数"按**几何扫掠**计（每个包含层形状 × 每条 Slide 命令）；同时记录内核
                    // 账本口径的命令数，两者在单形状配置下相等、在形状组下差 N 倍。
                    sweeps += result.ShapeSweepCount;
                    sweepCommands += result.SweepCount;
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
        std::printf("BENCH host.a2_sweep_commands_per_frame=%.2f\n", static_cast<double>(sweepCommands) / steps);
        // 规范 §14.1 A-2 的形状组口径：几何扫掠 / 命令，等于包含体数（Demo stand = 5）。命令数为 0 时
        // 输出 0，不做除零。
        const double sweepsPerCommand{
            (sweepCommands > 0U) ? (static_cast<double>(sweeps) / static_cast<double>(sweepCommands)) : 0.0};
        std::printf("BENCH host.a2_sweeps_per_command=%.2f\n", sweepsPerCommand);
        std::printf("BENCH host.a3_allocated_bytes_per_move=%.2f\n", static_cast<double>(allocatedBytes) / steps);
        std::printf("BENCH host.a4_probes_per_frame=%.2f\n", static_cast<double>(queries) / steps);
        std::printf("BENCH host.a4_contacts_per_frame=%.2f\n", static_cast<double>(contacts) / steps);
        std::printf("BENCH host.grounded=%s\n", grounded ? "yes" : "no");
        return 0;
    }
}  // namespace Cbl::Kernel::Bench
