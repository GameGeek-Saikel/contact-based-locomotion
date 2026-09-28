// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GoldenVectorTest.cpp
 * @brief 黄金向量：物理步驱动剧本的折叠哈希回归锁（浮点与定点两条路径同一模板体）。
 *
 * 剧本按**恒定物理率**推进：每个提交 tick 只决定要跑多少个物理步（闭式调度），
 * 哈希在每个物理步之后折叠一次。因此同一总时长下 20/60/64/128 tps 折叠出的哈希
 * **完全相同**——提交率不改变物理，这是本套件的核心断言。
 *
 * 两条路径的哈希常量不同，含义也不同：
 *   - 浮点路径的常量是「同二进制、同平台可复现」的回归门禁：任何影响数值路径的改动都会让它
 *     失败，从而强制改动者确认是一次有意的数值变更；跨平台逐位一致性另需 CI 三系统比对。
 *   - 定点路径全程只有整数运算（浮点仅出现在每物理步的配置项入口），因此它的常量
 *     **跨平台逐位一致由构造保证**。
 */

#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Core/Physics/FixedIntegrator.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <Cbl/Tests/KernelAliases.h>
#include <Cbl/Tests/TestSimulation.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdio>
#include <type_traits>

namespace Cbl::Tests
{
    using Physics::CanonicalStateSpec;
    using Physics::ImpulseVector;
    using Physics::VelocityVector;
    using Time::GetTickCountForSeconds;
    using Time::MakeTickConfig128;
    using Time::MakeTickConfig20;
    using Time::MakeTickConfig60;
    using Time::MakeTickConfig64;
    using Time::PhysicsConfig;
    using Time::TickConfig;

    namespace
    {
        /** 剧本总时长，单位 s。 */
        constexpr double GoldenSeconds{10.0};

        /** 剧本物理率，单位物理步/秒。 */
        constexpr std::uint32_t GoldenPhysicsStepsPerSecond{60U};

        /** 剧本冲量周期：每 45 个物理步给一次 (18, 0, 6) N·s。 */
        constexpr std::uint64_t GoldenImpulsePeriod{45U};

        /** 剧本功率预算，单位 W；定点路径没有该字段（给足预算，浮点投影原样放行）。 */
        constexpr double GoldenPowerBudget{1500.0};

        /** @return 剧本的初始状态（非平凡位置、速度与偏航率）。 */
        [[nodiscard]] Physics::CanonicalState MakeGoldenInitialState() noexcept
        {
            CanonicalStateSpec spec{};
            spec.PositionX = 12.5;
            spec.PositionY = -4.25;
            spec.PositionZ = 1.0;
            spec.Velocity = VelocityVector{2.0, 0.75, 0.0};
            spec.MassKilograms = TestMassKilograms;
            spec.YawRate = 0.5;
            return Physics::MakeCanonicalState(spec);
        }

        /** @return 剧本在给定提交率下的折叠哈希（按物理步折叠，故与提交率无关）。 */
        template<typename TStepper> [[nodiscard]] std::uint64_t RunGoldenScript(const TickConfig& InConfig)
        {
            TStepper stepper{MakeGoldenInitialState(), InConfig, PhysicsConfig{GoldenPhysicsStepsPerSecond}};
            const std::uint64_t ticks{GetTickCountForSeconds(InConfig.TicksPerSecond, GoldenSeconds)};
            return RunScheduledScript(stepper,
                                      ticks,
                                      MakeVacuumMedium(),
                                      GoldenPowerBudget,
                                      [](std::uint64_t InStep)
                                      { return MakeScriptImpulse(InStep, GoldenImpulsePeriod, 18.0, 6.0); });
        }

        /**
         * @return 该路径的黄金哈希。
         *
         * 不变式：这两个常量只由「初始状态 + 冲量脚本 + 物理率 + 总时长」决定；
         * 提交率不参与，因此四档提交率必须给出同一个值。
         */
        template<typename TStepper> [[nodiscard]] constexpr std::uint64_t GoldenHash() noexcept
        {
            if constexpr (std::is_same_v<TStepper, TFixedStepper>)
            {
                return 0xC38368E3FC9F236DULL;
            }
            else
            {
                return 0x62BE2DC2B4AA4CA5ULL;
            }
        }
    }  // namespace

    /** 黄金向量套件的测试夹具：只承载类型参数（两条路径共用同一模板体）。 */
    template<typename TStepper> class GoldenVector : public ::testing::Test
    {
    };

    using TGoldenTypes = ::testing::Types<TStepper, TFixedStepper>;
    TYPED_TEST_SUITE(GoldenVector, TGoldenTypes, TStepperTypeNames);

    TYPED_TEST(GoldenVector, ScriptedHashesAreStable)
    {
        struct Expectation
        {
            const char* Name;
            TickConfig Config;
        };

        // 哈希按物理步折叠、冲量按物理步编号，因此四档提交率必须给出同一常量。
        const Expectation expectations[]{
            {"20tps", MakeTickConfig20()},
            {"60tps", MakeTickConfig60()},
            {"64tps", MakeTickConfig64()},
            {"128tps", MakeTickConfig128()},
        };

        constexpr std::uint64_t expected{GoldenHash<TypeParam>()};
        std::uint64_t reference{0U};
        bool first{true};
        for (const Expectation& expectation : expectations)
        {
            const std::uint64_t actual{RunGoldenScript<TypeParam>(expectation.Config)};
            this->RecordProperty(expectation.Name, static_cast<std::int64_t>(actual));
            std::printf("GOLDEN %s = 0x%016llX\n", expectation.Name, static_cast<unsigned long long>(actual));
            EXPECT_NE(actual, 0U);
            EXPECT_EQ(actual, expected);
            if (first)
            {
                reference = actual;
                first = false;
            }
            else
            {
                // 提交率不改变轨迹：同总时长下四档提交率必须折叠出同一哈希。
                EXPECT_EQ(actual, reference);
            }
        }
    }

    // 同一剧本重复运行必须给出同一哈希（哈希本身不含时间、地址或未初始化内存）。
    TYPED_TEST(GoldenVector, SameScriptIsReproducible)
    {
        const TickConfig config{MakeTickConfig60()};
        EXPECT_EQ(RunGoldenScript<TypeParam>(config), RunGoldenScript<TypeParam>(config));
    }
}  // namespace Cbl::Tests
