// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AnimationBench.cpp
 * @brief 动画运行时微基准：数据库构建、AABB 搜索与单 tick 姿态管线。
 *
 * 输出 "BENCH anim_*" 行；默认只报告，不设置硬门槛，避免 CI 机器噪声误报。
 */

#include <Cbl/Tests/AnimationFixtures.h>

#include <Anim/Anim.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <utility>
#include <vector>

namespace
{
    namespace Anim = Cbl::Anim;
    using namespace Cbl::Anim;
    using namespace Cbl::Tests;

    [[nodiscard]] double Microseconds(std::chrono::steady_clock::duration InDuration) noexcept
    {
        return std::chrono::duration<double, std::micro>(InDuration).count();
    }
}  // namespace

int main()
{
    constexpr int BuildRuns{20};
    constexpr int SearchRuns{5000};
    constexpr int TickRuns{2000};

    const Anim::Skeleton skeleton{MakeAnimationSkeleton()};
    const std::vector<Anim::ClipData> clips{MakeAnimationClips(skeleton)};

    const std::chrono::steady_clock::time_point buildStart{std::chrono::steady_clock::now()};
    Anim::MotionDatabase database{};
    for (int run{0}; run < BuildRuns; ++run)
    {
        Anim::MotionDatabase built{};
        if (!Anim::DatabaseBuilder::Build(skeleton, clips, Anim::DatabaseBuildOptions{}, built).Success)
        {
            std::fprintf(stderr, "animation bench: database build failed\n");
            return EXIT_FAILURE;
        }
        if (run + 1 == BuildRuns)
        {
            database = std::move(built);
        }
    }
    const double buildMicros{Microseconds(std::chrono::steady_clock::now() - buildStart) / BuildRuns};

    Anim::MotionSearch search{};
    Anim::MotionQuery query{MakeFlatQuery(1U, 1.5F)};
    Anim::Pose pose{PoseFromFrame(database, 0U)};
    Anim::PoseHistory history{};
    history.Initialize(8U, database.SkeletonData.Joints.size());
    history.Push(pose);
    const Anim::QueryFeatures features{search.ExtractQueryFeatures(database, query, pose, history, 1.0F / 60.0F)};
    Anim::SearchConfig searchConfig{};
    searchConfig.Mode = Anim::SearchMode::Aabb;

    const std::chrono::steady_clock::time_point searchStart{std::chrono::steady_clock::now()};
    std::uint32_t selected{0U};
    for (int run{0}; run < SearchRuns; ++run)
    {
        const Anim::SearchResult result{search.Search(database, query, features, selected, searchConfig)};
        selected = result.BestFrame;
    }
    const double searchMicros{Microseconds(std::chrono::steady_clock::now() - searchStart) / SearchRuns};

    Anim::RuntimeConfig runtimeConfig{};
    runtimeConfig.SearchRateHz = 30.0F;
    Anim::MotionRuntime runtime{};
    if (!runtime.Initialize(std::move(database), runtimeConfig))
    {
        std::fprintf(stderr, "animation bench: runtime init failed\n");
        return EXIT_FAILURE;
    }
    const std::chrono::steady_clock::time_point tickStart{std::chrono::steady_clock::now()};
    for (int tick{0}; tick < TickRuns; ++tick)
    {
        const float speed{((tick / 240) % 2 == 0) ? 1.5F : 0.0F};
        Anim::MotionQuery tickQuery{MakeFlatQuery(static_cast<std::uint64_t>(tick), speed)};
        runtime.Tick(tickQuery, 1.0F / 60.0F);
    }
    const double tickMicros{Microseconds(std::chrono::steady_clock::now() - tickStart) / TickRuns};

    std::printf("BENCH anim_db_build_us=%.1f\n", buildMicros);
    std::printf("BENCH anim_search_us=%.1f\n", searchMicros);
    std::printf("BENCH anim_tick_us=%.1f\n", tickMicros);
    std::printf("BENCH anim_frames=%u clips=%zu feet=%zu\n",
                runtime.GetDatabase().FrameCount(),
                runtime.GetDatabase().Clips.size(),
                runtime.GetDatabase().SkeletonData.Feet.size());
    return EXIT_SUCCESS;
}
