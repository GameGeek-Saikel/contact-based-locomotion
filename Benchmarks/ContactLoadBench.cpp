// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactLoadBench.cpp
 * @brief 接触负载基准：N 探针 × M 接触 × 斜坡/阶梯扫掠的单 tick 成本、AoS 批吞吐与 1/2/4/8 线程扩展。
 *
 * 测的是参考适配器产快照 → 内核求解 → 容纳扫掠连在一起后的宿主侧接触负载，与只测积分器的
 * KernelBench 口径不同。默认只打印实测值；--enforce-contact-gate 下实测 > 3 × P0 预算
 * 才返回非零（3× 为共享 CI 的噪声余量）。输出每行 "BENCH contact.*"。
 */

#include <Demo/Reference/Host/Geometry/ReferenceCharacter.h>
#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Contacts/ProbeRequest.h>
#include <Cbl/Core/Contacts/Slide.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/WorkingState.h>
#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Physics/StateOps.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <vector>

namespace Cbl::Kernel::Bench
{
    namespace
    {
        namespace Geometry = Cbl::Host::Geometry;

        /** P0 每角色预算，单位 ms/tick。 */
        constexpr double P0BudgetMsPerActorTick{0.15};

        /** 硬失败倍率：只有显式开关打开时才使用。 */
        constexpr double EnforceFailFactor{3.0};

        /** 每个角色的探针数，等于 MaxProbesPerActor。 */
        constexpr std::uint32_t ProbesPerActor{8U};

        /** 每 tick 每个角色的容纳扫掠次数。 */
        constexpr std::uint32_t SweepsPerActorTick{4U};

        /** 探测/扫掠半径，1/2^24 m。 */
        constexpr std::int64_t ProbeRadiusRaw{2013266};  // 0.12 m

        /** 皮肤宽度，1/2^24 m。 */
        constexpr std::int32_t SkinWidthRaw{201326};

        constexpr std::uint32_t WarmupTicks{2U};
        constexpr std::uint32_t MeasureTicks{5U};

        /** 校验和汇：拴住所有被计时的调用，防止死代码消除。 */
        volatile std::uint64_t ContactSink{0U};

        struct BenchActor
        {
            Physics::CanonicalState State{};
            Physics::WorkingState Working{};
            Contacts::SupportFrame Frame{};
            Contacts::CollisionSnapshot Current{};
            Contacts::CollisionSnapshot Previous{};
            std::uint64_t StepIndex{0U};
        };

        /** 探针相对角色中心的偏移，1/2^24 m（8 个：脚掌四角 + 腰/头）。 */
        struct ProbeOffset
        {
            std::int64_t X;
            std::int64_t Y;
            std::int64_t Z;
        };

        [[nodiscard]] const ProbeOffset* ProbeLayout() noexcept
        {
            static const ProbeOffset layout[ProbesPerActor]{
                {-1509949, -1509949, -2516582},
                {1509949, -1509949, -2516582},
                {-1509949, 1509949, -2516582},
                {1509949, 1509949, -2516582},
                {0, 0, -3355443},
                {0, 0, 2516582},
                {-2516582, 0, 0},
                {2516582, 0, 0},
            };
            return layout;
        }

        [[nodiscard]] Geometry::ReferenceWorld MakeContactWorld() noexcept
        {
            Geometry::ReferenceWorld world{};
            (void)Geometry::AddBox(world,
                                   Geometry::KernelRaw3{-167772160, -167772160, -16777216},
                                   Geometry::KernelRaw3{167772160, 167772160, 0},
                                   1U,
                                   0U,
                                   static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
            // 斜坡（三角汤）。
            const std::uint32_t mesh{
                Geometry::AddMesh(world, 2U, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable))};
            (void)Geometry::AddMeshTriangle(world,
                                            mesh,
                                            Geometry::KernelRaw3{83886080, -41943040, 0},
                                            Geometry::KernelRaw3{100663296, -41943040, 16777216},
                                            Geometry::KernelRaw3{100663296, 41943040, 16777216});
            (void)Geometry::AddMeshTriangle(world,
                                            mesh,
                                            Geometry::KernelRaw3{83886080, -41943040, 0},
                                            Geometry::KernelRaw3{100663296, 41943040, 16777216},
                                            Geometry::KernelRaw3{83886080, 41943040, 0});
            // 台阶。
            for (std::uint32_t step = 0U; step < 3U; ++step)
            {
                const std::int64_t x{50331648 + (static_cast<std::int64_t>(step) * 16777216)};
                (void)Geometry::AddBox(world,
                                       Geometry::KernelRaw3{x, -41943040, -16777216},
                                       Geometry::KernelRaw3{x + 16777216, 41943040, (step + 1) * 4194304},
                                       10U + step,
                                       0U,
                                       static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
            }
            // 石子场。
            for (std::uint32_t pebble = 0U; pebble < 8U; ++pebble)
            {
                const std::int64_t x{-41943040 + (static_cast<std::int64_t>(pebble) * 12582912)};
                (void)Geometry::AddSphere(world,
                                          Geometry::KernelRaw3{x, 25165824, 2097152},
                                          2097152,
                                          100U + pebble,
                                          0U,
                                          static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
            }
            return world;
        }

        /** @return 在世界网格上均匀铺开的角色初态。 */
        [[nodiscard]] std::vector<BenchActor> MakeActors(std::size_t InCount)
        {
            std::vector<BenchActor> actors(InCount);
            for (std::size_t index = 0U; index < InCount; ++index)
            {
                Physics::CanonicalStateSpec spec{};
                spec.PositionX = -8.0 + (1.0 * static_cast<double>(index % 17U));
                spec.PositionY = -4.0 + (1.0 * static_cast<double>((index / 17U) % 9U));
                spec.PositionZ = 0.35;
                spec.MassKilograms = 80.0;
                actors[index].State = Physics::MakeCanonicalState(spec);
            }
            return actors;
        }

        /** @return 角色状态位置换算成 1/2^24 m 后的三分量。 */
        [[nodiscard]] Geometry::KernelRaw3 StateCenter(const BenchActor& InActor) noexcept
        {
            constexpr std::int64_t scale{4096};
            return Geometry::KernelRaw3{cnl::to_rep<Math::PositionScalar>{}(InActor.State.PositionX) * scale,
                                        cnl::to_rep<Math::PositionScalar>{}(InActor.State.PositionY) * scale,
                                        cnl::to_rep<Math::PositionScalar>{}(InActor.State.PositionZ) * scale};
        }

        /** 推进一个角色的一个物理步：8 探针批 → 快照 → 支撑 → 求解 → 积分 → 4 次扫掠。 */
        void StepActor(BenchActor& InOutActor,
                       const Geometry::ReferenceWorld& InWorld,
                       const Geometry::ReferenceCharacterConfig& InConfig) noexcept
        {
            const Geometry::KernelRaw3 center{StateCenter(InOutActor)};
            const ProbeOffset* layout{ProbeLayout()};
            Contacts::ProbeRequestBatch batch{};
            batch.Count = ProbesPerActor;
            for (std::uint32_t probe = 0U; probe < ProbesPerActor; ++probe)
            {
                batch.ActorId[probe] = 0U;
                batch.ProbeIndex[probe] = probe;
                batch.Role[probe] = Contacts::ProbeRole::ContactProbe;
                batch.ShapeKinds[probe] = Contacts::ShapeKind::Sphere;
                batch.Radius[probe] = static_cast<std::int32_t>(ProbeRadiusRaw);
                batch.PositionX[probe] = center.X + layout[probe].X;
                batch.PositionY[probe] = center.Y + layout[probe].Y;
                batch.PositionZ[probe] = center.Z + layout[probe].Z;
                batch.PreviousPositionX[probe] = batch.PositionX[probe];
                batch.PreviousPositionY[probe] = batch.PositionY[probe];
                batch.PreviousPositionZ[probe] = batch.PositionZ[probe];
                batch.QueryKinds[probe] = Contacts::QueryKind::Overlap;
            }
            (void)Geometry::FillSnapshotFromProbeBatch(InWorld, batch, InOutActor.Current);

            const Physics::VelocityVector velocity{Physics::GetVelocity(InOutActor.State)};
            const Contacts::SupportContext context{Geometry::MakeSupportContext(InWorld, velocity, true)};
            Contacts::SupportFrame frame{};
            const bool grounded{Contacts::AggregateSupport(Contacts::GetActorContacts(InOutActor.Current, 0U),
                                                           Contacts::GetActorContacts(InOutActor.Previous, 0U),
                                                           InConfig.Support,
                                                           frame,
                                                           context)};
            frame.Grounded = grounded ? 1U : 0U;
            InOutActor.Frame = frame;

            Contacts::ContactSolveInput solve{};
            solve.Snapshot = &InOutActor.Current;
            solve.PreviousSnapshot = &InOutActor.Previous;
            solve.ActorIndex = 0U;
            solve.PreviousActorIndex = 0U;
            solve.Frame = frame;
            solve.Support = InConfig.Support;
            solve.Context = context;
            solve.Velocity = velocity;
            solve.Config = InConfig.Solve;

            Physics::StepInput step{};
            step.State = InOutActor.State;
            step.Working = InOutActor.Working;
            step.Delta = Time::TickDelta{1U, 60U, 0U};
            step.Medium = Physics::MediumResponse{};
            step.PowerBudgetWatts = 1.0e9;
            step.StepIndex = InOutActor.StepIndex;

            const Physics::StepResult result{Contacts::StepWithContacts(step, solve)};
            InOutActor.State = result.State;
            InOutActor.Working = result.Working;
            InOutActor.Previous = InOutActor.Current;
            ++InOutActor.StepIndex;

            // 容纳扫掠（斜坡 / 阶梯）；命中被折叠进汇，保证调用不会被优化掉。
            const std::int64_t SweepRadius{ProbeRadiusRaw > SkinWidthRaw ? ProbeRadiusRaw - SkinWidthRaw : 1};
            std::uint64_t SweepSink{0U};
            for (std::uint32_t sweep = 0U; sweep < SweepsPerActorTick; ++sweep)
            {
                const std::int64_t direction{(sweep % 2U) == 0U ? 1 : -1};
                const Geometry::KernelRaw3 to{center.X + (direction * 1048576), center.Y, center.Z - 262144};
                const Contacts::SweepHit hit{Geometry::SweepSphere(InWorld, center, to, SweepRadius)};
                SweepSink += (static_cast<std::uint64_t>(hit.HasHit) << sweep) + static_cast<std::uint64_t>(hit.Tau);
            }
            ContactSink ^= SweepSink + Replay::HashState(InOutActor.State, 0U);
        }

        /** 对 [InBegin, InEnd) 区间连续推进 MeasureTicks 个 tick。 */
        void StepRange(std::vector<BenchActor>& InOutActors,
                       std::size_t InBegin,
                       std::size_t InEnd,
                       const Geometry::ReferenceWorld& InWorld,
                       const Geometry::ReferenceCharacterConfig& InConfig,
                       std::uint64_t& InOutTick) noexcept
        {
            for (std::size_t index = InBegin; index < InEnd; ++index)
            {
                for (std::uint32_t tick = 0U; tick < MeasureTicks; ++tick)
                {
                    StepActor(InOutActors[index], InWorld, InConfig);
                }
            }
            ++InOutTick;
        }

        /** 用 InThreads 个线程跑完整负载，返回墙钟中位数（ns）。 */
        [[nodiscard]] double MeasureContactLoad(std::vector<BenchActor>& InOutActors,
                                                const Geometry::ReferenceWorld& InWorld,
                                                const Geometry::ReferenceCharacterConfig& InConfig,
                                                std::uint32_t InThreads)
        {
            const auto reset = [&InOutActors]()
            {
                for (BenchActor& actor : InOutActors)
                {
                    actor.Previous = Contacts::CollisionSnapshot{};
                }
            };
            const auto body = [&InOutActors, &InWorld, &InConfig, InThreads]() -> std::uint64_t
            {
                const std::size_t count{InOutActors.size()};
                if (InThreads <= 1U)
                {
                    std::uint64_t tick{0U};
                    StepRange(InOutActors, 0U, count, InWorld, InConfig, tick);
                    return ContactSink;
                }
                const std::size_t ThreadCount{static_cast<std::size_t>(InThreads)};
                const std::size_t chunk{(count + ThreadCount - 1U) / ThreadCount};
                std::vector<std::thread> workers;
                workers.reserve(ThreadCount);
                for (std::size_t index = 0U; index < ThreadCount; ++index)
                {
                    const std::size_t begin{std::min(count, index * chunk)};
                    const std::size_t end{std::min(count, begin + chunk)};
                    if (begin < end)
                    {
                        workers.emplace_back(
                            [&InOutActors, &InWorld, &InConfig, begin, end]()
                            {
                                std::uint64_t tick{0U};
                                StepRange(InOutActors, begin, end, InWorld, InConfig, tick);
                            });
                    }
                }
                for (std::thread& worker : workers)
                {
                    worker.join();
                }
                return ContactSink;
            };

            for (std::uint32_t warmup = 0U; warmup < WarmupTicks; ++warmup)
            {
                reset();
                ContactSink ^= body();
            }
            std::vector<double> samples;
            samples.reserve(MeasureTicks);
            for (std::uint32_t round = 0U; round < MeasureTicks; ++round)
            {
                reset();
                const std::chrono::steady_clock::time_point start{std::chrono::steady_clock::now()};
                const std::uint64_t value{body()};
                std::atomic_signal_fence(std::memory_order_seq_cst);
                const std::chrono::steady_clock::time_point end{std::chrono::steady_clock::now()};
                ContactSink ^= value;
                samples.push_back(std::chrono::duration<double, std::nano>(end - start).count());
            }
            std::sort(samples.begin(), samples.end());
            return samples[samples.size() / 2U];
        }

        /** @return 逐角色的状态哈希（多线程逐位一致校验用）。 */
        [[nodiscard]] std::vector<std::uint64_t> HashActors(const std::vector<BenchActor>& InActors)
        {
            std::vector<std::uint64_t> hashes(InActors.size());
            for (std::size_t index = 0U; index < InActors.size(); ++index)
            {
                hashes[index] = Replay::HashState(InActors[index].State, 0U);
            }
            return hashes;
        }
    }  // namespace

    /**
     * @brief 接触负载基准。
     *
     * @param InEnforce 启用硬门槛时，实测 > 3× 预算返回 1；默认关闭以抗 CI 噪声。
     */
    int RunContactLoadBench(bool InEnforce)
    {
        const Geometry::ReferenceWorld world{MakeContactWorld()};
        Geometry::ReferenceCharacterConfig config{Geometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
        config.Support.SkinWidth = SkinWidthRaw;
        config.Solve.DeltaSeconds = 1.0 / 60.0;

        std::printf("BENCH contact.probes_per_actor=%u\n", static_cast<unsigned>(ProbesPerActor));
        std::printf("BENCH contact.sweeps_per_actor_tick=%u\n", static_cast<unsigned>(SweepsPerActorTick));
        std::printf("BENCH contact.budget_ms_per_actor_tick=%.4f\n", P0BudgetMsPerActorTick);
        std::printf("BENCH contact.enforce=only_when_flag_--enforce-contact-gate\n");

        // ===== 1) 单 tick 成本（64 角色，单线程）=====
        constexpr std::size_t SingleCount{64U};
        std::vector<BenchActor> single{MakeActors(SingleCount)};
        const double SingleNs{MeasureContactLoad(single, world, config, 1U)};
        const double SingleMsPerActorTick{
            SingleNs / (static_cast<double>(SingleCount) * static_cast<double>(MeasureTicks)) / 1.0e6};
        std::printf("BENCH contact.n64.median_ms_per_actor_tick=%.6f\n", SingleMsPerActorTick);
        std::printf("BENCH contact.n64.ns_per_actor_tick=%.3f\n",
                    SingleNs / (static_cast<double>(SingleCount) * static_cast<double>(MeasureTicks)));
        std::printf("BENCH contact.n64.ratio_to_p0=%.3f\n", SingleMsPerActorTick / P0BudgetMsPerActorTick);

        // ===== 2) AoS 批吞吐 =====
        const std::size_t BatchSizes[]{64U, 256U};
        for (const std::size_t count : BatchSizes)
        {
            std::vector<BenchActor> actors{MakeActors(count)};
            const double ns{MeasureContactLoad(actors, world, config, 1U)};
            const double ActorTicks{static_cast<double>(count) * static_cast<double>(MeasureTicks)};
            std::printf("BENCH contact.aos.n%llu.ns_per_actor_tick=%.3f\n",
                        static_cast<unsigned long long>(count),
                        ns / ActorTicks);
            std::printf("BENCH contact.aos.n%llu.actors_per_sec=%.1f\n",
                        static_cast<unsigned long long>(count),
                        ActorTicks / (ns * 1.0e-9));
        }

        // ===== 3) 1/2/4/8 线程扩展 + 逐位一致 =====
        constexpr std::size_t ThreadCountActors{256U};
        const std::uint32_t ThreadCounts[]{1U, 2U, 4U, 8U};
        std::vector<BenchActor> ReferenceActors{MakeActors(ThreadCountActors)};
        {
            std::uint64_t tick{0U};
            StepRange(ReferenceActors, 0U, ReferenceActors.size(), world, config, tick);
        }
        const std::vector<std::uint64_t> ReferenceHashes{HashActors(ReferenceActors)};
        double BaselineNs{0.0};
        for (const std::uint32_t threads : ThreadCounts)
        {
            std::vector<BenchActor> actors{MakeActors(ThreadCountActors)};
            const double ns{MeasureContactLoad(actors, world, config, threads)};
            if (threads == 1U)
            {
                BaselineNs = ns;
            }
            const double ActorTicks{static_cast<double>(ThreadCountActors) * static_cast<double>(MeasureTicks)};
            std::printf("BENCH contact.mt.threads%u.ns_per_actor_tick=%.3f\n", threads, ns / ActorTicks);
            std::printf("BENCH contact.mt.threads%u.speedup=%.3f\n", threads, (ns > 0.0) ? (BaselineNs / ns) : 0.0);

            std::vector<BenchActor> check{MakeActors(ThreadCountActors)};
            {
                const std::size_t ThreadCount{static_cast<std::size_t>(threads)};
                const std::size_t chunk{(check.size() + ThreadCount - 1U) / ThreadCount};
                std::vector<std::thread> workers;
                for (std::size_t index = 0U; index < ThreadCount; ++index)
                {
                    const std::size_t begin{std::min(check.size(), index * chunk)};
                    const std::size_t end{std::min(check.size(), begin + chunk)};
                    if (begin < end)
                    {
                        workers.emplace_back(
                            [&check, &world, &config, begin, end]()
                            {
                                std::uint64_t tick{0U};
                                StepRange(check, begin, end, world, config, tick);
                            });
                    }
                }
                for (std::thread& worker : workers)
                {
                    worker.join();
                }
            }
            std::printf("BENCH contact.mt.threads%u.bit_exact=%s\n",
                        threads,
                        HashActors(check) == ReferenceHashes ? "yes" : "no");
        }

        // ===== 4) 门槛判定 =====
        const bool enforce{InEnforce};
        const bool OverBudget{SingleMsPerActorTick > (P0BudgetMsPerActorTick * EnforceFailFactor)};
        std::printf("BENCH contact.gate.enforced=%s\n", enforce ? "yes" : "no");
        std::printf("BENCH contact.gate.over_3x_budget=%s\n", OverBudget ? "yes" : "no");
        std::printf("BENCH contact.summary ms_per_actor_tick=%.6f budget=%.4f over_3x=%s checksum=%llu\n",
                    SingleMsPerActorTick,
                    P0BudgetMsPerActorTick,
                    OverBudget ? "yes" : "no",
                    static_cast<unsigned long long>(ContactSink));
        return (enforce && OverBudget) ? 1 : 0;
    }
}  // namespace Cbl::Kernel::Bench
