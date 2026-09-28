// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file KernelBench.cpp
 * @brief CBL 内核微基准：单步成本、AoS 批量吞吐、缓存等效带宽与多线程扩展性。
 *
 * 计时纪律：
 *   - 只用 std::chrono::steady_clock，不引入任何第三方基准框架；
 *   - 每轮把结果哈希累加进 volatile 汇 g_sink，并在计时区间收尾处插入
 *     std::atomic_signal_fence，防止编译器把整段演算判成可消除的死代码；
 *   - 单步成本测的是「组装输入 → 调用 → 写回」的依赖链延迟，不是无依赖吞吐；
 *   - 每项先预热再采多轮样本：**中位数**为主报值（抗偶发抢占），**最小值**为无干扰上界；
 *     吞吐与等效带宽均由中位数推导。轮数：单步 2 预热 + 15 测量，批量 1 + 5，多线程 1 + 3。
 *
 * 批量工作负载（600 步）：重力 9.81 m/s² + 线性阻尼 0.5 1/s + 每 45 步一次冲量
 * (12, -4, 6) kg·m/s；功率预算取 1e9 W，使冲量不被能量投影截断。
 * 等效带宽口径：每个实体每步「读一次 + 写一次」，即 2 × (sizeof(CanonicalState) + sizeof(Numeric::WorkingState))；
 * 当前 = 2 × (48 + 96) = 288 字节。
 *
 * 输出：每行 "BENCH key=value"，结尾一行 "BENCH summary ..."。
 */

#include <cbl/consistency/StateHash.h>
#include <cbl/fixed/Quantization.h>
#include <cbl/impulse/FixedIntegrator.h>
#include <cbl/impulse/Integrator.h>
#include <cbl/impulse/MediumResponse.h>
#include <cbl/numeric/FixedWorkingState.h>
#include <cbl/numeric/WorkingState.h>
#include <cbl/state/CanonicalState.h>
#include <cbl/state/StateOps.h>
#include <cbl/time/TickConfig.h>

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
        using Impulse::FixedStep;
        using Impulse::FixedStepInput;
        using Impulse::FixedStepResult;
        using Impulse::ImpulseVector;
        using Impulse::MediumResponse;
        using Impulse::Step;
        using Impulse::StepInput;
        using Impulse::StepResult;
        using Numeric::FixedWorkingState;
        using Numeric::WorkingState;
        using State::CanonicalState;
        using State::CanonicalStateSpec;
        using State::VelocityVector;
        using Time::TickDelta;

        /** 缓存行字节数。 */
        constexpr std::size_t CacheLineBytes{64U};

        /** 批量吞吐的物理步数。 */
        constexpr std::uint32_t BatchStepCount{600U};

        /** 单步成本依赖链的步数。 */
        constexpr std::uint32_t SingleStepIterations{2048U};

        /** 冲量周期，单位步。 */
        constexpr std::uint32_t ImpulsePeriod{45U};

        /** 单步成本的预热 / 测量轮数。 */
        constexpr std::uint32_t SingleStepWarmupRounds{2U};
        constexpr std::uint32_t SingleStepMeasureRounds{15U};

        /** 批量吞吐的预热 / 测量轮数。 */
        constexpr std::uint32_t BatchWarmupRounds{1U};
        constexpr std::uint32_t BatchMeasureRounds{5U};

        /** 多线程扩展的预热 / 测量轮数。 */
        constexpr std::uint32_t ThreadWarmupRounds{1U};
        constexpr std::uint32_t ThreadMeasureRounds{3U};

        /** 重力加速度，单位 m/s²。 */
        constexpr double Gravity{9.81};

        /** 线性阻尼，单位 1/s。 */
        constexpr double DampingRate{0.5};

        /** 功率预算，单位 W；取大值使冲量不被能量投影截断。 */
        constexpr double PowerBudgetWatts{1.0e9};

        /** 批量与多线程测试的实体规模。 */
        constexpr std::size_t BatchSizes[]{1U, 16U, 256U, 4096U, 65536U};

        /** 多线程测试的线程数。 */
        constexpr std::uint32_t ThreadCounts[]{1U, 2U, 4U, 8U};

        /** 多线程测试的实体规模。 */
        constexpr std::size_t ThreadSizes[]{4096U, 65536U};

        /**
         * 校验和汇。
         *
         * volatile 保证写入不被优化掉；配合 std::atomic_signal_fence，使「结果哈希」这条
         * 可观测依赖链一路拴住 Step / FixedStep 调用，编译器无法把整段演算删掉。
         */
        volatile std::uint64_t g_sink{0U};

        /** 多轮采样结果。 */
        struct Stats
        {
            /** 样本中位数，单位 ns。 */
            double MedianNs{0.0};

            /** 样本最小值，单位 ns。 */
            double MinNs{0.0};
        };

        /**
         * @brief 先预热再测量多轮，返回中位数与最小值。
         *
         * @tparam TReset 复位回调类型（不计时）。
         * @tparam TBody 计时体类型，返回一个用于拴住结果的哈希。
         * @param InWarmupRounds 预热轮数。
         * @param InMeasureRounds 测量轮数，须为奇数。
         * @param InReset 每轮开始前调用，不计时。
         * @param InBody 计时体。
         */
        template<class TReset, class TBody>
        [[nodiscard]] Stats TimeRounds(std::uint32_t InWarmupRounds,
                                       std::uint32_t InMeasureRounds,
                                       TReset&& InReset,
                                       TBody&& InBody)
        {
            for (std::uint32_t round = 0U; round < InWarmupRounds; ++round)
            {
                InReset();
                g_sink ^= static_cast<std::uint64_t>(InBody());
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
                g_sink ^= value;
                samples.push_back(std::chrono::duration<double, std::nano>(end - start).count());
            }

            std::sort(samples.begin(), samples.end());
            Stats stats{};
            stats.MinNs = samples.front();
            stats.MedianNs = samples[samples.size() / 2U];
            return stats;
        }

        /** @return 60 Hz 物理步长（1/60 s）。 */
        [[nodiscard]] TickDelta MakePhysicsDelta() noexcept
        {
            return TickDelta{1U, 60U, 0U};
        }

        /** @return 只含重力与可选线性阻尼的介质。 */
        [[nodiscard]] MediumResponse MakeMedium(double InDamping) noexcept
        {
            MediumResponse medium{};
            medium.Gravity = Gravity;
            medium.LinearDamping = InDamping;
            return medium;
        }

        /** @return 每 ImpulsePeriod 步一次的冲量，其余步为零。 */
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
         * 每个实体的初值都不同：多线程区间切分一旦出现边界错误，逐实体哈希比对必然暴露。
         *
         * @param InIndex 实体序号。
         * @return 该实体的规范化初态。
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
            return State::MakeCanonicalState(spec);
        }

        /** @brief 填充全部实体的初始规范化状态。 */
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

        /** @brief 把批量复位到给定初态与零工位层。 */
        void ResetBatch(Batch& InOutBatch, const std::vector<CanonicalState>& InInitial)
        {
            std::copy(InInitial.begin(), InInitial.end(), InOutBatch.States.begin());
            std::fill(InOutBatch.Workings.begin(), InOutBatch.Workings.end(), WorkingState{});
        }

        /**
         * @brief 对 [InBegin, InEnd) 区间连续推进 BatchStepCount 步。
         *
         * 区间互不重叠，函数只触碰自己区间内的元素，因此天然可被多线程并发调用。
         */
        void StepRange(Batch& InOutBatch, std::size_t InBegin, std::size_t InEnd) noexcept
        {
            StepInput input{};
            input.Delta = MakePhysicsDelta();
            input.Medium = MakeMedium(DampingRate);
            input.PowerBudgetWatts = PowerBudgetWatts;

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
                checksum = Consistency::HashState(InBatch.States[index], checksum);
                const double probe{InBatch.Workings[index].VelocityZ};
                std::uint64_t working_bits{0U};
                std::memcpy(&working_bits, &probe, sizeof(working_bits));
                checksum ^= working_bits;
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
                    workers.emplace_back([&InOutBatch, begin, end]() { StepRange(InOutBatch, begin, end); });
                }
            }
            for (std::thread& worker : workers)
            {
                worker.join();
            }
        }

        /** 单步成本的输入类别。 */
        struct SingleStepCase
        {
            /** 输出键中的类别名。 */
            const char* Name;

            /** 线性阻尼，单位 1/s。 */
            double Damping;

            /** 是否每 ImpulsePeriod 步施加一次冲量。 */
            bool PeriodicImpulse;
        };

        /** @return 浮点路径依赖链跑完后的末态哈希。 */
        [[nodiscard]] std::uint64_t RunFloatStepChain(double InDamping, bool InPeriodicImpulse) noexcept
        {
            CanonicalState state{MakeInitialState(0U)};
            WorkingState working{};
            StepInput input{};
            input.Delta = MakePhysicsDelta();
            input.Medium = MakeMedium(InDamping);
            input.PowerBudgetWatts = PowerBudgetWatts;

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
            return Consistency::HashState(state, 0U);
        }

        /** @return 定点路径依赖链跑完后的末态哈希。 */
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
            return Consistency::HashState(state, 0U);
        }

        /** 一次 AoS 批量测量的结果。 */
        struct AosMeasurement
        {
            /** 多轮时序样本，单位 ns。 */
            Stats Timing{};

            /** 中位数推导的 ns/实体/步。 */
            double NsPerEntityStep{0.0};

            /** 中位数推导的实体·步/秒。 */
            double EntityStepsPerSecond{0.0};

            /** 中位数推导的等效内存带宽，单位 MB/s。 */
            double EffectiveBandwidthMbs{0.0};
        };

        /** @brief 单线程测量一个 N 的批量吞吐。 */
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

            const double entity_steps{static_cast<double>(InCount) * static_cast<double>(BatchStepCount)};
            const double seconds{measurement.Timing.MedianNs * 1.0e-9};
            measurement.NsPerEntityStep = measurement.Timing.MedianNs / entity_steps;
            measurement.EntityStepsPerSecond = entity_steps / seconds;
            const double bytes_per_entity_step{2.0 *
                                               static_cast<double>(sizeof(CanonicalState) + sizeof(WorkingState))};
            measurement.EffectiveBandwidthMbs = (bytes_per_entity_step * measurement.EntityStepsPerSecond) / 1.0e6;
            return measurement;
        }

        /** @brief 测量一个 (N, T) 组合的墙钟多轮时序。 */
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
         * @brief 用 InThreads 个线程跑完 600 步，并返回逐实体的规范化状态哈希。
         *
         * 用于多线程逐位一致校验：与单线程参考哈希逐元素比较。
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
                hashes[index] = Consistency::HashState(batch.States[index], 0U);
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
            const std::size_t canonical_lines{(sizeof(CanonicalState) + CacheLineBytes - 1U) / CacheLineBytes};
            const std::size_t working_lines{(sizeof(WorkingState) + CacheLineBytes - 1U) / CacheLineBytes};
            const std::size_t unique_bytes{sizeof(CanonicalState) + sizeof(WorkingState)};
            std::printf("BENCH cacheline.bytes=%llu\n", static_cast<unsigned long long>(CacheLineBytes));
            std::printf("BENCH cacheline.canonical_per_entity=%llu\n",
                        static_cast<unsigned long long>(canonical_lines));
            std::printf("BENCH cacheline.working_per_entity=%llu\n", static_cast<unsigned long long>(working_lines));
            std::printf("BENCH cacheline.per_entity_per_step=%llu\n",
                        static_cast<unsigned long long>(canonical_lines + working_lines));
            std::printf("BENCH bytes.per_entity_per_step=%llu\n", static_cast<unsigned long long>(unique_bytes));
            std::printf("BENCH bytes.per_entity_per_step_readwrite=%llu\n",
                        static_cast<unsigned long long>(2U * unique_bytes));
        }
    }  // namespace
}  // namespace Cbl::Kernel::Bench

namespace Cbl::Kernel::Bench
{
    /**
     * @brief 接触负载基准（实现见 @c ContactLoadBench.cpp）。
     *
     * @param InEnforce 是否启用硬门槛（实测 > 3× P0 预算时返回 1）。
     * @return 默认恒为 0。
     */
    int RunContactLoadBench(bool InEnforce);
}  // namespace Cbl::Kernel::Bench

int main(int argc, char** argv)
{
    using namespace Cbl::Kernel::Bench;

    bool contact_only{false};
    bool enforce_contact_gate{false};
    for (int index = 1; index < argc; ++index)
    {
        if (std::strcmp(argv[index], "--contact-only") == 0)
        {
            contact_only = true;
        }
        if (std::strcmp(argv[index], "--enforce-contact-gate") == 0)
        {
            enforce_contact_gate = true;
        }
    }

    const int contact_exit{RunContactLoadBench(enforce_contact_gate)};
    if (contact_only)
    {
        return contact_exit;
    }

    PrintLayoutReport();

    // ===== 1) 单步成本：浮点与定点各三种输入 =====
    const SingleStepCase step_cases[]{
        {"gravity", 0.0, false},
        {"gravity_damping", DampingRate, false},
        {"gravity_impulse45", 0.0, true},
    };

    double float_gravity_ns{0.0};
    double fixed_gravity_ns{0.0};
    const auto no_reset = []() {};
    for (const SingleStepCase& bench_case : step_cases)
    {
        const auto float_body = [&bench_case]() -> std::uint64_t
        { return RunFloatStepChain(bench_case.Damping, bench_case.PeriodicImpulse); };
        const Stats float_stats{TimeRounds(SingleStepWarmupRounds, SingleStepMeasureRounds, no_reset, float_body)};
        const double float_ns{float_stats.MedianNs / static_cast<double>(SingleStepIterations)};
        std::printf("BENCH step.float.%s.median_ns_per_step=%.3f\n", bench_case.Name, float_ns);
        std::printf("BENCH step.float.%s.min_ns_per_step=%.3f\n",
                    bench_case.Name,
                    float_stats.MinNs / static_cast<double>(SingleStepIterations));

        const auto fixed_body = [&bench_case]() -> std::uint64_t
        { return RunFixedStepChain(bench_case.Damping, bench_case.PeriodicImpulse); };
        const Stats fixed_stats{TimeRounds(SingleStepWarmupRounds, SingleStepMeasureRounds, no_reset, fixed_body)};
        const double fixed_ns{fixed_stats.MedianNs / static_cast<double>(SingleStepIterations)};
        std::printf("BENCH step.fixed.%s.median_ns_per_step=%.3f\n", bench_case.Name, fixed_ns);
        std::printf("BENCH step.fixed.%s.min_ns_per_step=%.3f\n",
                    bench_case.Name,
                    fixed_stats.MinNs / static_cast<double>(SingleStepIterations));

        if (bench_case.Name[0] == 'g' && bench_case.Damping == 0.0 && !bench_case.PeriodicImpulse)
        {
            float_gravity_ns = float_ns;
            fixed_gravity_ns = fixed_ns;
        }
    }

    // ===== 2) AoS 批量吞吐 =====
    double aos_first_ns{0.0};
    double aos_last_ns{0.0};
    std::size_t aos_knee_n{0U};
    double aos_knee_ratio{0.0};
    double previous_ns{0.0};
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
            aos_first_ns = measurement.NsPerEntityStep;
        }
        aos_last_ns = measurement.NsPerEntityStep;

        // 缓存拐点判据：ns/实体/步 相对上一档 N 劣化超过 25% 的第一档。
        if ((previous_ns > 0.0) && (aos_knee_n == 0U) && (measurement.NsPerEntityStep > (previous_ns * 1.25)))
        {
            aos_knee_n = count;
            aos_knee_ratio = measurement.NsPerEntityStep / previous_ns;
        }
        previous_ns = measurement.NsPerEntityStep;
    }
    std::printf("BENCH aos.knee_n=%llu\n", static_cast<unsigned long long>(aos_knee_n));
    std::printf("BENCH aos.knee_ratio=%.3f\n", aos_knee_ratio);

    // ===== 3) 多线程扩展性 + 逐位一致 =====
    bool bit_exact_all{true};
    double mt_last_speedup_8{0.0};
    for (const std::size_t count : ThreadSizes)
    {
        std::vector<CanonicalState> initial(count);
        FillInitialStates(initial);

        const std::vector<std::uint64_t> reference{RunAndHash(count, initial, 1U)};
        const double entity_steps{static_cast<double>(count) * static_cast<double>(BatchStepCount)};
        double baseline_ns{0.0};
        bool count_exact{true};

        for (const std::uint32_t threads : ThreadCounts)
        {
            const Stats stats{MeasureThreadTiming(count, initial, threads)};
            const double ns_per_entity_step{stats.MedianNs / entity_steps};
            if (threads == 1U)
            {
                baseline_ns = ns_per_entity_step;
            }
            const double speedup{(ns_per_entity_step > 0.0) ? (baseline_ns / ns_per_entity_step) : 0.0};

            std::printf("BENCH mt.n%llu.threads%llu.median_ns_per_entity_step=%.6f\n",
                        static_cast<unsigned long long>(count),
                        static_cast<unsigned long long>(threads),
                        ns_per_entity_step);
            std::printf("BENCH mt.n%llu.threads%llu.min_ns_per_entity_step=%.6f\n",
                        static_cast<unsigned long long>(count),
                        static_cast<unsigned long long>(threads),
                        stats.MinNs / entity_steps);
            std::printf("BENCH mt.n%llu.threads%llu.speedup=%.3f\n",
                        static_cast<unsigned long long>(count),
                        static_cast<unsigned long long>(threads),
                        speedup);

            const std::vector<std::uint64_t> hashes{RunAndHash(count, initial, threads)};
            const bool exact{hashes == reference};
            count_exact = count_exact && exact;
            std::printf("BENCH mt.n%llu.threads%llu.bit_exact=%s\n",
                        static_cast<unsigned long long>(count),
                        static_cast<unsigned long long>(threads),
                        exact ? "yes" : "no");

            if ((count == ThreadSizes[1]) && (threads == 8U))
            {
                mt_last_speedup_8 = speedup;
            }
        }

        std::printf(
            "BENCH mt.n%llu.bit_exact=%s\n", static_cast<unsigned long long>(count), count_exact ? "yes" : "no");
        bit_exact_all = bit_exact_all && count_exact;
    }

    // ===== 4) 一行汇总 =====
    std::printf("BENCH summary bit_exact=%s step_float_gravity_ns=%.3f step_fixed_gravity_ns=%.3f "
                "aos_n1_ns=%.6f aos_n65536_ns=%.6f aos_knee_n=%llu aos_knee_ratio=%.3f "
                "mt_n65536_speedup_8=%.3f checksum=%llu\n",
                bit_exact_all ? "yes" : "no",
                float_gravity_ns,
                fixed_gravity_ns,
                aos_first_ns,
                aos_last_ns,
                static_cast<unsigned long long>(aos_knee_n),
                aos_knee_ratio,
                mt_last_speedup_8,
                static_cast<unsigned long long>(g_sink));
    return contact_exit;
}
