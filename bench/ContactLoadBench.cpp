// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactLoadBench.cpp
 * @brief 接触负载基准（M0-B / B6b）：N 探针 × M 接触 × 斜坡/阶梯扫掠的单 tick 成本、
 *        AoS 批吞吐与 1/2/4/8 线程扩展。
 *
 * **为什么单独成文件**：@c KernelBench.cpp 测的是积分器本身（零几何），本文件测的是
 * docs/HostIntegration.md 定义的三件交付物接在一起之后的**宿主侧接触负载**——参考适配器产快照、
 * 内核求解、再走一次容纳扫掠。两者混在一起会让「内核微秒级 vs 宿主查询毫秒级」的口径失真。
 *
 * **门槛纪律（防 flaky CI）**：规范 §14.2 的 P0 预算是每角色 ≤ 0.15 ms/tick。CI 机器噪声大、
 * 且不同 CPU 差一个数量级，因此本基准**永远打印实测数字**，默认**从不失败**；只有显式传入
 * @c --enforce-contact-gate 时才在「实测 > 3 × 预算」时返回非零。3× 是留给共享 CI 的
 * 噪声余量；把默认设为硬失败会把「机器慢」误报成「代码退化」，是典型的 flaky 来源。
 *
 * 输出：每行 "BENCH contact.*"。
 */

#include <Geometry/ReferenceCharacter.h>
#include <Geometry/ReferenceGeometry.h>

#include <cbl/consistency/StateHash.h>
#include <cbl/contact/CollisionSnapshot.h>
#include <cbl/contact/ImpulseSolve.h>
#include <cbl/contact/ProbeRequest.h>
#include <cbl/contact/Slide.h>
#include <cbl/contact/SupportFrame.h>
#include <cbl/impulse/MediumResponse.h>
#include <cbl/numeric/WorkingState.h>
#include <cbl/state/CanonicalState.h>
#include <cbl/state/StateOps.h>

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
        namespace Geometry = Cbl::Demo::Geometry;
        namespace Contact = Cbl::Kernel::Contact;
        namespace State = Cbl::Kernel::State;
        namespace Impulse = Cbl::Kernel::Impulse;
        namespace Numeric = Cbl::Kernel::Numeric;
        namespace Time = Cbl::Kernel::Time;

        /** 规范 §14.2 的 P0 每角色预算，单位 ms/tick。 */
        constexpr double P0BudgetMsPerActorTick{0.15};

        /** 硬失败倍率：只有显式开关打开时才使用。 */
        constexpr double EnforceFailFactor{3.0};

        /** 每个角色的探针数（= @c MaxProbesPerActor）。 */
        constexpr std::uint32_t ProbesPerActor{8U};

        /** 每 tick 每个角色的容纳扫掠次数（A-2 指标）。 */
        constexpr std::uint32_t SweepsPerActorTick{4U};

        /** 探测/扫掠半径，1/2^24 m。 */
        constexpr std::int64_t ProbeRadiusRaw{2013266};  // 0.12 m

        /** 皮肤，1/2^24 m。 */
        constexpr std::int32_t SkinWidthRaw{201326};

        /** 测量轮数与预热轮数。 */
        constexpr std::uint32_t WarmupTicks{2U};
        constexpr std::uint32_t MeasureTicks{5U};

        /** 校验和汇：拴住所有被计时的调用，防止死代码消除。 */
        volatile std::uint64_t g_contactSink{0U};

        /** 一个基准角色的全部持久状态。 */
        struct BenchActor
        {
            State::CanonicalState State{};
            Numeric::WorkingState Working{};
            Contact::SupportFrame Frame{};
            Contact::CollisionSnapshot Current{};
            Contact::CollisionSnapshot Previous{};
            std::uint64_t StepIndex{0U};
        };

        /** 探针相对角色中心的偏移，1/2^24 m（8 个：脚掌四角 + 腰/头）。 */
        struct ProbeOffset
        {
            std::int64_t X;
            std::int64_t Y;
            std::int64_t Z;
        };

        /** @return 固定探针布局。 */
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

        /** @return 带斜坡 / 阶梯 / 石子的参考世界。 */
        [[nodiscard]] Geometry::ReferenceWorld MakeContactWorld() noexcept
        {
            Geometry::ReferenceWorld world{};
            (void)Geometry::AddBox(world,
                                   Geometry::KernelRaw3{-167772160, -167772160, -16777216},
                                   Geometry::KernelRaw3{167772160, 167772160, 0},
                                   1U,
                                   0U,
                                   static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
            // 斜坡（三角汤）。
            const std::uint32_t mesh{
                Geometry::AddMesh(world, 2U, 0U, static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable))};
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
                                       static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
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
                                          static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
            }
            return world;
        }

        /** @return 在世界网格上均匀铺开的角色初态。 */
        [[nodiscard]] std::vector<BenchActor> MakeActors(std::size_t InCount)
        {
            std::vector<BenchActor> actors(InCount);
            for (std::size_t index = 0U; index < InCount; ++index)
            {
                State::CanonicalStateSpec spec{};
                spec.PositionX = -8.0 + (1.0 * static_cast<double>(index % 17U));
                spec.PositionY = -4.0 + (1.0 * static_cast<double>((index / 17U) % 9U));
                spec.PositionZ = 0.35;
                spec.MassKilograms = 80.0;
                actors[index].State = State::MakeCanonicalState(spec);
            }
            return actors;
        }

        /** @return 角色状态位置换算成 1/2^24 m 后的三分量。 */
        [[nodiscard]] Geometry::KernelRaw3 StateCenter(const BenchActor& InActor) noexcept
        {
            constexpr std::int64_t scale{4096};
            return Geometry::KernelRaw3{cnl::to_rep<Numeric::PositionScalar>{}(InActor.State.PositionX) * scale,
                                        cnl::to_rep<Numeric::PositionScalar>{}(InActor.State.PositionY) * scale,
                                        cnl::to_rep<Numeric::PositionScalar>{}(InActor.State.PositionZ) * scale};
        }

        /** 推进一个角色的一个物理步：8 探针批 → 快照 → 支撑 → 求解 → 积分 → 4 次扫掠。 */
        void StepActor(BenchActor& InOutActor,
                       const Geometry::ReferenceWorld& InWorld,
                       const Geometry::ReferenceCharacterConfig& InConfig) noexcept
        {
            const Geometry::KernelRaw3 center{StateCenter(InOutActor)};
            const ProbeOffset* layout{ProbeLayout()};
            Contact::ProbeRequestBatch batch{};
            batch.Count = ProbesPerActor;
            for (std::uint32_t probe = 0U; probe < ProbesPerActor; ++probe)
            {
                batch.ActorId[probe] = 0U;
                batch.ProbeIndex[probe] = probe;
                batch.Role[probe] = Contact::EProbeRole::ContactProbe;
                batch.ShapeKind[probe] = Contact::EShapeKind::Sphere;
                batch.Radius[probe] = static_cast<std::int32_t>(ProbeRadiusRaw);
                batch.PositionX[probe] = center.X + layout[probe].X;
                batch.PositionY[probe] = center.Y + layout[probe].Y;
                batch.PositionZ[probe] = center.Z + layout[probe].Z;
                batch.PreviousPositionX[probe] = batch.PositionX[probe];
                batch.PreviousPositionY[probe] = batch.PositionY[probe];
                batch.PreviousPositionZ[probe] = batch.PositionZ[probe];
                batch.QueryKind[probe] = Contact::EQueryKind::Overlap;
            }
            (void)Geometry::FillSnapshotFromProbeBatch(InWorld, batch, InOutActor.Current);

            const State::VelocityVector velocity{State::GetVelocity(InOutActor.State)};
            const Contact::SupportContext context{Geometry::MakeSupportContext(InWorld, velocity, true)};
            Contact::SupportFrame frame{};
            const bool grounded{Contact::AggregateSupport(Contact::GetActorContacts(InOutActor.Current, 0U),
                                                          Contact::GetActorContacts(InOutActor.Previous, 0U),
                                                          InConfig.Support,
                                                          frame,
                                                          context)};
            frame.Grounded = grounded ? 1U : 0U;
            InOutActor.Frame = frame;

            Contact::ContactSolveInput solve{};
            solve.Snapshot = &InOutActor.Current;
            solve.PreviousSnapshot = &InOutActor.Previous;
            solve.ActorIndex = 0U;
            solve.PreviousActorIndex = 0U;
            solve.Frame = frame;
            solve.Support = InConfig.Support;
            solve.Context = context;
            solve.Velocity = velocity;
            solve.Config = InConfig.Solve;

            Impulse::StepInput step{};
            step.State = InOutActor.State;
            step.Working = InOutActor.Working;
            step.Delta = Time::TickDelta{1U, 60U, 0U};
            step.Medium = Impulse::MediumResponse{};
            step.PowerBudgetWatts = 1.0e9;
            step.StepIndex = InOutActor.StepIndex;

            const Impulse::StepResult result{Contact::StepWithContacts(step, solve)};
            InOutActor.State = result.State;
            InOutActor.Working = result.Working;
            InOutActor.Previous = InOutActor.Current;
            ++InOutActor.StepIndex;

            // A-2：容纳扫掠（斜坡 / 阶梯）。命中被折叠进汇，保证调用不会被优化掉。
            const std::int64_t sweep_radius{ProbeRadiusRaw > SkinWidthRaw ? ProbeRadiusRaw - SkinWidthRaw : 1};
            std::uint64_t sweep_sink{0U};
            for (std::uint32_t sweep = 0U; sweep < SweepsPerActorTick; ++sweep)
            {
                const std::int64_t direction{(sweep % 2U) == 0U ? 1 : -1};
                const Geometry::KernelRaw3 to{center.X + (direction * 1048576), center.Y, center.Z - 262144};
                const Contact::SweepHit hit{Geometry::SweepSphere(InWorld, center, to, sweep_radius)};
                sweep_sink += (static_cast<std::uint64_t>(hit.HasHit) << sweep) + static_cast<std::uint64_t>(hit.Tau);
            }
            g_contactSink ^= sweep_sink + Consistency::HashState(InOutActor.State, 0U);
        }

        /** 对 [begin, end) 区间连续推进 ticks 个 tick。 */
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
                    actor.Previous = Contact::CollisionSnapshot{};
                }
            };
            const auto body = [&InOutActors, &InWorld, &InConfig, InThreads]() -> std::uint64_t
            {
                const std::size_t count{InOutActors.size()};
                if (InThreads <= 1U)
                {
                    std::uint64_t tick{0U};
                    StepRange(InOutActors, 0U, count, InWorld, InConfig, tick);
                    return g_contactSink;
                }
                const std::size_t thread_count{static_cast<std::size_t>(InThreads)};
                const std::size_t chunk{(count + thread_count - 1U) / thread_count};
                std::vector<std::thread> workers;
                workers.reserve(thread_count);
                for (std::size_t index = 0U; index < thread_count; ++index)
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
                return g_contactSink;
            };

            for (std::uint32_t warmup = 0U; warmup < WarmupTicks; ++warmup)
            {
                reset();
                g_contactSink ^= body();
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
                g_contactSink ^= value;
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
                hashes[index] = Consistency::HashState(InActors[index].State, 0U);
            }
            return hashes;
        }
    }  // namespace

    /**
     * @brief 接触负载基准。
     *
     * @param InEnforce 是否启用硬门槛（实测 > 3× 预算时返回 1）；默认关闭以抗 CI 噪声。
     * @return 基准退出码：默认恒为 0。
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
        constexpr std::size_t single_count{64U};
        std::vector<BenchActor> single{MakeActors(single_count)};
        const double single_ns{MeasureContactLoad(single, world, config, 1U)};
        const double single_ms_per_actor_tick{
            single_ns / (static_cast<double>(single_count) * static_cast<double>(MeasureTicks)) / 1.0e6};
        std::printf("BENCH contact.n64.median_ms_per_actor_tick=%.6f\n", single_ms_per_actor_tick);
        std::printf("BENCH contact.n64.ns_per_actor_tick=%.3f\n",
                    single_ns / (static_cast<double>(single_count) * static_cast<double>(MeasureTicks)));
        std::printf("BENCH contact.n64.ratio_to_p0=%.3f\n", single_ms_per_actor_tick / P0BudgetMsPerActorTick);

        // ===== 2) AoS 批吞吐 =====
        const std::size_t batch_sizes[]{64U, 256U};
        for (const std::size_t count : batch_sizes)
        {
            std::vector<BenchActor> actors{MakeActors(count)};
            const double ns{MeasureContactLoad(actors, world, config, 1U)};
            const double actor_ticks{static_cast<double>(count) * static_cast<double>(MeasureTicks)};
            std::printf("BENCH contact.aos.n%llu.ns_per_actor_tick=%.3f\n",
                        static_cast<unsigned long long>(count),
                        ns / actor_ticks);
            std::printf("BENCH contact.aos.n%llu.actors_per_sec=%.1f\n",
                        static_cast<unsigned long long>(count),
                        actor_ticks / (ns * 1.0e-9));
        }

        // ===== 3) 1/2/4/8 线程扩展 + 逐位一致 =====
        constexpr std::size_t thread_count_actors{256U};
        const std::uint32_t thread_counts[]{1U, 2U, 4U, 8U};
        std::vector<BenchActor> reference_actors{MakeActors(thread_count_actors)};
        {
            std::uint64_t tick{0U};
            StepRange(reference_actors, 0U, reference_actors.size(), world, config, tick);
        }
        const std::vector<std::uint64_t> reference_hashes{HashActors(reference_actors)};
        double baseline_ns{0.0};
        for (const std::uint32_t threads : thread_counts)
        {
            std::vector<BenchActor> actors{MakeActors(thread_count_actors)};
            const double ns{MeasureContactLoad(actors, world, config, threads)};
            if (threads == 1U)
            {
                baseline_ns = ns;
            }
            const double actor_ticks{static_cast<double>(thread_count_actors) * static_cast<double>(MeasureTicks)};
            std::printf("BENCH contact.mt.threads%u.ns_per_actor_tick=%.3f\n", threads, ns / actor_ticks);
            std::printf("BENCH contact.mt.threads%u.speedup=%.3f\n", threads, (ns > 0.0) ? (baseline_ns / ns) : 0.0);

            std::vector<BenchActor> check{MakeActors(thread_count_actors)};
            {
                const std::size_t thread_count{static_cast<std::size_t>(threads)};
                const std::size_t chunk{(check.size() + thread_count - 1U) / thread_count};
                std::vector<std::thread> workers;
                for (std::size_t index = 0U; index < thread_count; ++index)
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
                        HashActors(check) == reference_hashes ? "yes" : "no");
        }

        // ===== 4) 门槛判定 =====
        const bool enforce{InEnforce};
        const bool over_budget{single_ms_per_actor_tick > (P0BudgetMsPerActorTick * EnforceFailFactor)};
        std::printf("BENCH contact.gate.enforced=%s\n", enforce ? "yes" : "no");
        std::printf("BENCH contact.gate.over_3x_budget=%s\n", over_budget ? "yes" : "no");
        std::printf("BENCH contact.summary ms_per_actor_tick=%.6f budget=%.4f over_3x=%s checksum=%llu\n",
                    single_ms_per_actor_tick,
                    P0BudgetMsPerActorTick,
                    over_budget ? "yes" : "no",
                    static_cast<unsigned long long>(g_contactSink));
        return (enforce && over_budget) ? 1 : 0;
    }
}  // namespace Cbl::Kernel::Bench
