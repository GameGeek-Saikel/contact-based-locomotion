// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file KernelBench.cpp
 * @brief CBL 内核微基准：单步成本、AoS 批量吞吐、缓存等效带宽与多线程扩展性。
 *
 * 单步成本测的是「组装输入 → 调用 → 写回」的依赖链延迟，不是无依赖吞吐。每项先预热再采多轮，
 * 以中位数为准、最小值为无干扰上界。等效带宽按每实体每步读一次 + 写一次计（288 字节）。
 * 输出每行 "BENCH key=value"，结尾一行 "BENCH summary ..."。
 */

#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Core/Physics/FixedIntegrator.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/WorkingState.h>
#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>

namespace Cbl::Kernel::Bench
{
    namespace
    {
        using Physics::CanonicalState;
        using Physics::CanonicalStateSpec;
        using Physics::FixedStep;
        using Physics::FixedStepInput;
        using Physics::FixedStepResult;
        using Physics::FixedWorkingState;
        using Physics::ImpulseVector;
        using Physics::MediumResponse;
        using Physics::Step;
        using Physics::StepInput;
        using Physics::StepResult;
        using Physics::VelocityVector;
        using Physics::WorkingState;
        using Time::TickDelta;

        constexpr std::size_t CacheLineBytes{64U};

        constexpr std::uint32_t BatchStepCount{600U};

        constexpr std::uint32_t SingleStepIterations{2048U};

        /** 冲量周期，单位步。 */
        constexpr std::uint32_t ImpulsePeriod{45U};

        constexpr std::uint32_t SingleStepWarmupRounds{2U};
        constexpr std::uint32_t SingleStepMeasureRounds{15U};

        constexpr std::uint32_t BatchWarmupRounds{1U};
        constexpr std::uint32_t BatchMeasureRounds{5U};

        constexpr std::uint32_t ThreadWarmupRounds{1U};
        constexpr std::uint32_t ThreadMeasureRounds{3U};

        /** 重力加速度，单位 m/s²。 */
        constexpr double Gravity{9.81};

        /** 线性阻尼，单位 1/s。 */
        constexpr double DampingRate{0.5};

        constexpr std::size_t BatchSizes[]{1U, 16U, 256U, 4096U, 65536U};

        constexpr std::uint32_t ThreadCounts[]{1U, 2U, 4U, 8U};

        constexpr std::size_t ThreadSizes[]{4096U, 65536U};

        /**
         * 校验和汇。
         *
         * volatile 保证写入不被优化掉；配合 std::atomic_signal_fence，使「结果哈希」这条
         * 可观测依赖链一路拴住 Step / FixedStep 调用，编译器无法把整段演算删掉。
         */
        volatile std::uint64_t Sink{0U};

        struct Stats
        {
            double MedianNs{0.0};

            double MinNs{0.0};
        };

        /**
         * @brief 先预热再测量多轮，返回中位数与最小值。
         *
         * @param InMeasureRounds 测量轮数，须为奇数。
         * @param InReset 每轮开始前调用，不计时。
         * @tparam BodyType 计时体类型，须返回一个用于拴住结果的哈希。
         */
        template<class ResetType, class BodyType>
        [[nodiscard]] Stats TimeRounds(std::uint32_t InWarmupRounds,
                                       std::uint32_t InMeasureRounds,
                                       ResetType&& InReset,
                                       BodyType&& InBody)
        {
            for (std::uint32_t round = 0U; round < InWarmupRounds; ++round)
            {
                InReset();
                Sink ^= static_cast<std::uint64_t>(InBody());
            }

            std::vector<double> samples;
            samples.reserve(InMeasureRounds);
            for (std::uint32_t round = 0U; round < InMeasureRounds; ++round)
            {
                InReset();
                const std::chrono::steady_clock::time_point start{std::chrono::steady_clock::now()};
                const std::uint64_t value{static_cast<std::uint64_t>(InBody())};
                std::atomic_signal_fence(std::memory_order_seq_cst);
                const std::chrono::steady_clock::time_point end{std::chrono::steady_clock::now()};
                Sink ^= value;
                samples.push_back(std::chrono::duration<double, std::nano>(end - start).count());
            }

            std::sort(samples.begin(), samples.end());
            Stats stats{};
            stats.MinNs = samples.front();
            stats.MedianNs = samples[samples.size() / 2U];
            return stats;
        }

        [[nodiscard]] TickDelta MakePhysicsDelta() noexcept
        {
            return TickDelta{1U, 60U, 0U};
        }

        [[nodiscard]] MediumResponse MakeMedium(double InDamping) noexcept
        {
            MediumResponse medium{};
            medium.Gravity = Gravity;
            medium.LinearDamping = InDamping;
            return medium;
        }

        [[nodiscard]] ImpulseVector MakePeriodicImpulse(std::uint32_t InStep) noexcept
        {
            if ((InStep % ImpulsePeriod) == 0U)
            {
                return ImpulseVector{12.0, -4.0, 6.0};
            }
            return ImpulseVector{};
        }

        /**
         * @brief 按实体序号构造确定性的初始状态。
         *
         * 各实体初值互异：多线程区间切分一旦出现边界错误，逐实体哈希比对必然暴露。
         */
        [[nodiscard]] CanonicalState MakeInitialState(std::size_t InIndex) noexcept
        {
            CanonicalStateSpec spec{};
            spec.PositionX = 0.25 * static_cast<double>(InIndex % 128U);
            spec.PositionY = -0.5 * static_cast<double>(InIndex % 64U);
            spec.PositionZ = 1.0 + (0.125 * static_cast<double>(InIndex % 32U));
            spec.Velocity = VelocityVector{1.0 + static_cast<double>(InIndex % 5U),
                                           -0.25 * static_cast<double>(InIndex % 7U),
                                           0.5 * static_cast<double>(InIndex % 3U)};
            spec.MassKilograms = 70.0 + (5.0 * static_cast<double>(InIndex % 9U));
            spec.YawRate = 0.01 * static_cast<double>(InIndex % 11U);
            return Physics::MakeCanonicalState(spec);
        }

        void FillInitialStates(std::vector<CanonicalState>& OutStates)
        {
            for (std::size_t index = 0U; index < OutStates.size(); ++index)
            {
                OutStates[index] = MakeInitialState(index);
            }
        }

        /** 一批 AoS 实体：规范化状态与浮点工位层各占一条连续数组。 */
        struct Batch
        {
            /** 每个实体的规范化状态（48 字节 × N）。 */
            std::vector<CanonicalState> States;

            /** 每个实体的浮点工位层（96 字节 × N）。 */
            std::vector<WorkingState> Workings;
        };

        void ResetBatch(Batch& InOutBatch, const std::vector<CanonicalState>& InInitial)
        {
            std::copy(InInitial.begin(), InInitial.end(), InOutBatch.States.begin());
            std::fill(InOutBatch.Workings.begin(), InOutBatch.Workings.end(), WorkingState{});
        }

        /**
         * @brief 对 [InBegin, InEnd) 区间连续推进 BatchStepCount 步。
         *
         * 只触碰自己区间内的元素，故区间互不重叠时可被多线程并发调用。
         */
        void StepRange(Batch& InOutBatch, std::size_t InBegin, std::size_t InEnd) noexcept
        {
            StepInput input{};
            input.Delta = MakePhysicsDelta();
            input.Medium = MakeMedium(DampingRate);

            for (std::uint32_t step = 0U; step < BatchStepCount; ++step)
            {
                input.Impulse = MakePeriodicImpulse(step);
                input.StepIndex = step;
                for (std::size_t index = InBegin; index < InEnd; ++index)
                {
                    input.State = InOutBatch.States[index];
                    input.Working = InOutBatch.Workings[index];
                    const StepResult result{Step(input)};
                    InOutBatch.States[index] = result.State;
                    InOutBatch.Workings[index] = result.Working;
                }
            }
        }

        /** @return 整批结果的累加哈希，同时读取规范化状态与浮点工位层。 */
        [[nodiscard]] std::uint64_t ChecksumBatch(const Batch& InBatch) noexcept
        {
            std::uint64_t checksum{1469598103934665603ULL};
            for (std::size_t index = 0U; index < InBatch.States.size(); ++index)
            {
                checksum = Replay::HashState(InBatch.States[index], checksum);
                const double probe{InBatch.Workings[index].VelocityZ};
                std::uint64_t WorkingBits{0U};
                std::memcpy(&WorkingBits, &probe, sizeof(WorkingBits));
                checksum ^= WorkingBits;
            }
            return checksum;
        }

        /**
         * @brief 把批量按互不重叠的连续区间切给 InThreads 个线程推进。
         *
         * 切分方式固定：区间 k = [k·ceil(N/T), min(N, (k+1)·ceil(N/T)))，因此同一 (N, T)
         * 下多线程与单线程做的是逐实体完全相同的运算，结果必须逐位一致。
         */
        void StepPartitioned(Batch& InOutBatch, std::uint32_t InThreads)
        {
            const std::size_t count{InOutBatch.States.size()};
            if (InThreads <= 1U)
            {
                StepRange(InOutBatch, 0U, count);
                return;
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
                    workers.emplace_back([&InOutBatch, begin, end]() { StepRange(InOutBatch, begin, end); });
                }
            }
            for (std::thread& worker : workers)
            {
                worker.join();
            }
        }

        struct SingleStepCase
        {
            const char* Name;

            /** 线性阻尼，单位 1/s。 */
            double Damping;

            bool PeriodicImpulse;
        };

        [[nodiscard]] std::uint64_t RunFloatStepChain(double InDamping, bool InPeriodicImpulse) noexcept
        {
            CanonicalState state{MakeInitialState(0U)};
            WorkingState working{};
            StepInput input{};
            input.Delta = MakePhysicsDelta();
            input.Medium = MakeMedium(InDamping);

            for (std::uint32_t step = 0U; step < SingleStepIterations; ++step)
            {
                input.State = state;
                input.Working = working;
                input.Impulse = InPeriodicImpulse ? MakePeriodicImpulse(step) : ImpulseVector{};
                input.StepIndex = step;
                const StepResult result{Step(input)};
                state = result.State;
                working = result.Working;
            }
            return Replay::HashState(state, 0U);
        }

        [[nodiscard]] std::uint64_t RunFixedStepChain(double InDamping, bool InPeriodicImpulse) noexcept
        {
            CanonicalState state{MakeInitialState(0U)};
            FixedWorkingState working{};
            FixedStepInput input{};
            input.Delta = MakePhysicsDelta();
            input.Medium = MakeMedium(InDamping);

            for (std::uint32_t step = 0U; step < SingleStepIterations; ++step)
            {
                input.State = state;
                input.Working = working;
                input.Impulse = InPeriodicImpulse ? MakePeriodicImpulse(step) : ImpulseVector{};
                input.StepIndex = step;
                const FixedStepResult result{FixedStep(input)};
                state = result.State;
                working = result.Working;
            }
            return Replay::HashState(state, 0U);
        }

        struct AosMeasurement
        {
            Stats Timing{};

            double NsPerEntityStep{0.0};

            double EntityStepsPerSecond{0.0};

            double EffectiveBandwidthMbs{0.0};
        };

        [[nodiscard]] AosMeasurement MeasureAos(std::size_t InCount, const std::vector<CanonicalState>& InInitial)
        {
            Batch batch;
            batch.States.resize(InCount);
            batch.Workings.resize(InCount);

            const auto reset = [&batch, &InInitial]() { ResetBatch(batch, InInitial); };
            const auto body = [&batch]() -> std::uint64_t
            {
                StepRange(batch, 0U, batch.States.size());
                return ChecksumBatch(batch);
            };

            AosMeasurement measurement{};
            measurement.Timing = TimeRounds(BatchWarmupRounds, BatchMeasureRounds, reset, body);

            const double EntitySteps{static_cast<double>(InCount) * static_cast<double>(BatchStepCount)};
            const double seconds{measurement.Timing.MedianNs * 1.0e-9};
            measurement.NsPerEntityStep = measurement.Timing.MedianNs / EntitySteps;
            measurement.EntityStepsPerSecond = EntitySteps / seconds;
            const double BytesPerEntityStep{2.0 * static_cast<double>(sizeof(CanonicalState) + sizeof(WorkingState))};
            measurement.EffectiveBandwidthMbs = (BytesPerEntityStep * measurement.EntityStepsPerSecond) / 1.0e6;
            return measurement;
        }

        [[nodiscard]] Stats MeasureThreadTiming(std::size_t InCount,
                                                const std::vector<CanonicalState>& InInitial,
                                                std::uint32_t InThreads)
        {
            Batch batch;
            batch.States.resize(InCount);
            batch.Workings.resize(InCount);

            const auto reset = [&batch, &InInitial]() { ResetBatch(batch, InInitial); };
            const auto body = [&batch, InThreads]() -> std::uint64_t
            {
                StepPartitioned(batch, InThreads);
                return ChecksumBatch(batch);
            };
            return TimeRounds(ThreadWarmupRounds, ThreadMeasureRounds, reset, body);
        }

        /**
         * @brief 用 InThreads 个线程跑完 600 步，返回逐实体的规范化状态哈希，用于与单线程参考逐元素比较。
         */
        [[nodiscard]] std::vector<std::uint64_t> RunAndHash(std::size_t InCount,
                                                            const std::vector<CanonicalState>& InInitial,
                                                            std::uint32_t InThreads)
        {
            Batch batch;
            batch.States.resize(InCount);
            batch.Workings.resize(InCount);
            ResetBatch(batch, InInitial);
            StepPartitioned(batch, InThreads);

            std::vector<std::uint64_t> hashes(InCount);
            for (std::size_t index = 0U; index < InCount; ++index)
            {
                hashes[index] = Replay::HashState(batch.States[index], 0U);
            }
            return hashes;
        }

        /** @brief 打印 sizeof / alignof 与每实体每步的缓存行估算。 */
        void PrintLayoutReport()
        {
            struct LayoutEntry
            {
                const char* Name;
                std::size_t Size;
                std::size_t Align;
            };

            const LayoutEntry entries[]{
                {"CanonicalState", sizeof(CanonicalState), alignof(CanonicalState)},
                {"WorkingState", sizeof(WorkingState), alignof(WorkingState)},
                {"FixedWorkingState", sizeof(FixedWorkingState), alignof(FixedWorkingState)},
                {"StepInput", sizeof(StepInput), alignof(StepInput)},
                {"StepResult", sizeof(StepResult), alignof(StepResult)},
                {"FixedStepInput", sizeof(FixedStepInput), alignof(FixedStepInput)},
                {"FixedStepResult", sizeof(FixedStepResult), alignof(FixedStepResult)},
                {"ImpulseVector", sizeof(ImpulseVector), alignof(ImpulseVector)},
                {"MediumResponse", sizeof(MediumResponse), alignof(MediumResponse)},
            };
            for (const LayoutEntry& entry : entries)
            {
                std::printf("BENCH layout.size.%s=%llu\n", entry.Name, static_cast<unsigned long long>(entry.Size));
                std::printf("BENCH layout.align.%s=%llu\n", entry.Name, static_cast<unsigned long long>(entry.Align));
            }

            // 规范化状态与浮点工位层各占一条独立数组：一个实体的切片各自独占若干条缓存行。
            // 相邻实体会共享边界行，因此这里是「每实体每步」的上界估算。
            const std::size_t CanonicalLines{(sizeof(CanonicalState) + CacheLineBytes - 1U) / CacheLineBytes};
            const std::size_t WorkingLines{(sizeof(WorkingState) + CacheLineBytes - 1U) / CacheLineBytes};
            const std::size_t UniqueBytes{sizeof(CanonicalState) + sizeof(WorkingState)};
            std::printf("BENCH cacheline.bytes=%llu\n", static_cast<unsigned long long>(CacheLineBytes));
            std::printf("BENCH cacheline.canonical_per_entity=%llu\n", static_cast<unsigned long long>(CanonicalLines));
            std::printf("BENCH cacheline.working_per_entity=%llu\n", static_cast<unsigned long long>(WorkingLines));
            std::printf("BENCH cacheline.per_entity_per_step=%llu\n",
                        static_cast<unsigned long long>(CanonicalLines + WorkingLines));
            std::printf("BENCH bytes.per_entity_per_step=%llu\n", static_cast<unsigned long long>(UniqueBytes));
            std::printf("BENCH bytes.per_entity_per_step_readwrite=%llu\n",
                        static_cast<unsigned long long>(2U * UniqueBytes));
        }
    }  // namespace
}  // namespace Cbl::Kernel::Bench

namespace Cbl::Kernel::Bench
{
    /**
     * @brief 接触负载基准的入口（实现在 ContactLoadBench.cpp）。
     *
     * @param InEnforce 启用硬门槛时，实测 > 3× P0 预算返回 1；否则恒为 0。
     */
    int RunContactLoadBench(bool InEnforce);

    /**
     * @brief 宿主侧 A-1..A-4 基准的入口（实现在 HostBackendBench.cpp）。
     *
     * @param InStandGroup 用 Demo @c stand 的真实包含档位（4 个趾 / 跟盒 + 1 个躯干胶囊 = 5 个包含体）
     *        跑同一套闭环，而不是默认的单包含体配置（规范 §9.3 的非默认档位，需按 §14.1 实测）。
     * @param InFlatTerrain 用平地变体世界跑（规范 §14.1 要求 A-2 在平地与复杂地形**分别测量**）。
     * @return 恒为 0：可容忍失败的 smoke。
     */
    int RunHostBackendBench(bool InStandGroup, bool InFlatTerrain);

    /** @return The drive-step microbenchmark; always zero. */
    int RunDriveBench() noexcept;
}  // namespace Cbl::Kernel::Bench

int main(int argc, char** argv)
{
    using namespace Cbl::Kernel::Bench;

    bool ContactOnly{false};
    bool HostOnly{false};
    bool HostStandGroup{false};
    bool HostFlatTerrain{false};
    bool EnforceContactGate{false};
    bool DriveOnly{false};
    for (int index = 1; index < argc; ++index)
    {
        if (std::strcmp(argv[index], "--contact-only") == 0)
        {
            ContactOnly = true;
        }
        if (std::strcmp(argv[index], "--host-only") == 0)
        {
            HostOnly = true;
        }
        // 规范 §9.3：包含体数与附着方式是可配置档位，取非默认值要按 §14.1 实测。本开关把包含层
        // 换成 Demo stand 的真实档位（5 个包含体），默认路径不受影响。
        if (std::strcmp(argv[index], "--host-stand-group") == 0)
        {
            HostStandGroup = true;
        }
        // 规范 §14.1 要求 A-2（查询与扫掠次数）在**平地与复杂地形分别测量**；默认场景是复杂地形，
        // 本开关换成同口径的平地变体。
        if (std::strcmp(argv[index], "--host-flat") == 0)
        {
            HostFlatTerrain = true;
        }
        if (std::strcmp(argv[index], "--enforce-contact-gate") == 0)
        {
            EnforceContactGate = true;
        }
        if (std::strcmp(argv[index], "--drive-only") == 0)
        {
            DriveOnly = true;
        }
    }

    // 宿主侧闭环基准（A-1..A-4）单独成组：它测的是整条移动链路，不与内核单步基准混口径。
    if (HostOnly)
    {
        return RunHostBackendBench(HostStandGroup, HostFlatTerrain);
    }
    if (DriveOnly)
    {
        return RunDriveBench();
    }

    const int ContactExit{RunContactLoadBench(EnforceContactGate)};
    if (ContactOnly)
    {
        return ContactExit;
    }

    PrintLayoutReport();

    // ===== 1) 单步成本：浮点与定点各三种输入 =====
    const SingleStepCase StepCases[]{
        {"gravity", 0.0, false},
        {"gravity_damping", DampingRate, false},
        {"gravity_impulse45", 0.0, true},
    };

    double FloatGravityNs{0.0};
    double FixedGravityNs{0.0};
    const auto NoReset = []() {};
    for (const SingleStepCase& BenchCase : StepCases)
    {
        const auto FloatBody = [&BenchCase]() -> std::uint64_t
        { return RunFloatStepChain(BenchCase.Damping, BenchCase.PeriodicImpulse); };
        const Stats FloatStats{TimeRounds(SingleStepWarmupRounds, SingleStepMeasureRounds, NoReset, FloatBody)};
        const double FloatNs{FloatStats.MedianNs / static_cast<double>(SingleStepIterations)};
        std::printf("BENCH step.float.%s.median_ns_per_step=%.3f\n", BenchCase.Name, FloatNs);
        std::printf("BENCH step.float.%s.min_ns_per_step=%.3f\n",
                    BenchCase.Name,
                    FloatStats.MinNs / static_cast<double>(SingleStepIterations));

        const auto FixedBody = [&BenchCase]() -> std::uint64_t
        { return RunFixedStepChain(BenchCase.Damping, BenchCase.PeriodicImpulse); };
        const Stats FixedStats{TimeRounds(SingleStepWarmupRounds, SingleStepMeasureRounds, NoReset, FixedBody)};
        const double FixedNs{FixedStats.MedianNs / static_cast<double>(SingleStepIterations)};
        std::printf("BENCH step.fixed.%s.median_ns_per_step=%.3f\n", BenchCase.Name, FixedNs);
        std::printf("BENCH step.fixed.%s.min_ns_per_step=%.3f\n",
                    BenchCase.Name,
                    FixedStats.MinNs / static_cast<double>(SingleStepIterations));

        if (BenchCase.Name[0] == 'g' && BenchCase.Damping == 0.0 && !BenchCase.PeriodicImpulse)
        {
            FloatGravityNs = FloatNs;
            FixedGravityNs = FixedNs;
        }
    }

    // ===== 2) AoS 批量吞吐 =====
    double AosFirstNs{0.0};
    double AosLastNs{0.0};
    std::size_t AosKneeCount{0U};
    double AosKneeRatio{0.0};
    double PreviousNs{0.0};
    for (const std::size_t count : BatchSizes)
    {
        std::vector<CanonicalState> initial(count);
        FillInitialStates(initial);
        const AosMeasurement measurement{MeasureAos(count, initial)};

        std::printf("BENCH aos.n%llu.entities=%llu\n",
                    static_cast<unsigned long long>(count),
                    static_cast<unsigned long long>(count));
        std::printf("BENCH aos.n%llu.steps=%llu\n",
                    static_cast<unsigned long long>(count),
                    static_cast<unsigned long long>(BatchStepCount));
        std::printf("BENCH aos.n%llu.median_ns_per_entity_step=%.6f\n",
                    static_cast<unsigned long long>(count),
                    measurement.NsPerEntityStep);
        std::printf("BENCH aos.n%llu.min_ns_per_entity_step=%.6f\n",
                    static_cast<unsigned long long>(count),
                    measurement.Timing.MinNs / (static_cast<double>(count) * static_cast<double>(BatchStepCount)));
        std::printf("BENCH aos.n%llu.entity_steps_per_sec=%.3f\n",
                    static_cast<unsigned long long>(count),
                    measurement.EntityStepsPerSecond);
        std::printf("BENCH aos.n%llu.effective_bandwidth_mbs=%.3f\n",
                    static_cast<unsigned long long>(count),
                    measurement.EffectiveBandwidthMbs);

        if (count == BatchSizes[0])
        {
            AosFirstNs = measurement.NsPerEntityStep;
        }
        AosLastNs = measurement.NsPerEntityStep;

        // 缓存拐点判据：ns/实体/步 相对上一档 N 劣化超过 25% 的第一档。
        if ((PreviousNs > 0.0) && (AosKneeCount == 0U) && (measurement.NsPerEntityStep > (PreviousNs * 1.25)))
        {
            AosKneeCount = count;
            AosKneeRatio = measurement.NsPerEntityStep / PreviousNs;
        }
        PreviousNs = measurement.NsPerEntityStep;
    }
    std::printf("BENCH aos.knee_n=%llu\n", static_cast<unsigned long long>(AosKneeCount));
    std::printf("BENCH aos.knee_ratio=%.3f\n", AosKneeRatio);

    // ===== 3) 多线程扩展性 + 逐位一致 =====
    bool BitExactAll{true};
    double MtLastSpeedup8{0.0};
    for (const std::size_t count : ThreadSizes)
    {
        std::vector<CanonicalState> initial(count);
        FillInitialStates(initial);

        const std::vector<std::uint64_t> reference{RunAndHash(count, initial, 1U)};
        const double EntitySteps{static_cast<double>(count) * static_cast<double>(BatchStepCount)};
        double BaselineNs{0.0};
        bool CountExact{true};

        for (const std::uint32_t threads : ThreadCounts)
        {
            const Stats stats{MeasureThreadTiming(count, initial, threads)};
            const double NsPerEntityStep{stats.MedianNs / EntitySteps};
            if (threads == 1U)
            {
                BaselineNs = NsPerEntityStep;
            }
            const double speedup{(NsPerEntityStep > 0.0) ? (BaselineNs / NsPerEntityStep) : 0.0};

            std::printf("BENCH mt.n%llu.threads%llu.median_ns_per_entity_step=%.6f\n",
                        static_cast<unsigned long long>(count),
                        static_cast<unsigned long long>(threads),
                        NsPerEntityStep);
            std::printf("BENCH mt.n%llu.threads%llu.min_ns_per_entity_step=%.6f\n",
                        static_cast<unsigned long long>(count),
                        static_cast<unsigned long long>(threads),
                        stats.MinNs / EntitySteps);
            std::printf("BENCH mt.n%llu.threads%llu.speedup=%.3f\n",
                        static_cast<unsigned long long>(count),
                        static_cast<unsigned long long>(threads),
                        speedup);

            const std::vector<std::uint64_t> hashes{RunAndHash(count, initial, threads)};
            const bool exact{hashes == reference};
            CountExact = CountExact && exact;
            std::printf("BENCH mt.n%llu.threads%llu.bit_exact=%s\n",
                        static_cast<unsigned long long>(count),
                        static_cast<unsigned long long>(threads),
                        exact ? "yes" : "no");

            if ((count == ThreadSizes[1]) && (threads == 8U))
            {
                MtLastSpeedup8 = speedup;
            }
        }

        std::printf("BENCH mt.n%llu.bit_exact=%s\n", static_cast<unsigned long long>(count), CountExact ? "yes" : "no");
        BitExactAll = BitExactAll && CountExact;
    }

    // ===== 4) 一行汇总 =====
    std::printf("BENCH summary bit_exact=%s step_float_gravity_ns=%.3f step_fixed_gravity_ns=%.3f "
                "aos_n1_ns=%.6f aos_n65536_ns=%.6f aos_knee_n=%llu aos_knee_ratio=%.3f "
                "mt_n65536_speedup_8=%.3f checksum=%llu\n",
                BitExactAll ? "yes" : "no",
                FloatGravityNs,
                FixedGravityNs,
                AosFirstNs,
                AosLastNs,
                static_cast<unsigned long long>(AosKneeCount),
                AosKneeRatio,
                MtLastSpeedup8,
                static_cast<unsigned long long>(Sink));
    return ContactExit;
}
