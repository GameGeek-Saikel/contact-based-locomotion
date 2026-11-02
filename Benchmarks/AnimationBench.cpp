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

#include <Animation/Animation.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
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

    // ===== 真实规模：合成库只有 222 帧，AABB 剪枝与长时程 rollout 的规模效应
    // 在真实数据库（UAL1+UAL2 约 3800 帧 / 41 片段）下才看得出来。把夹具片段
    // 复制 Multiplier 份得到同构的大库，让搜索/滚动/姿态成本落在与产品相同的量级。
    constexpr std::size_t Multiplier{16};
    std::vector<Anim::ClipData> largeClips{};
    largeClips.reserve(clips.size() * Multiplier);
    for (std::size_t copy{0U}; copy < Multiplier; ++copy)
    {
        for (const Anim::ClipData& clip : clips)
        {
            Anim::ClipData duplicate{clip};
            duplicate.Name = clip.Name + "#" + std::to_string(copy);
            largeClips.push_back(std::move(duplicate));
        }
    }
    Anim::MotionDatabase largeDatabase{};
    if (!Anim::DatabaseBuilder::Build(skeleton, largeClips, Anim::DatabaseBuildOptions{}, largeDatabase).Success)
    {
        std::fprintf(stderr, "animation bench: large database build failed\n");
        return EXIT_FAILURE;
    }

    Anim::Pose largePose{PoseFromFrame(largeDatabase, 0U)};
    Anim::PoseHistory largeHistory{};
    largeHistory.Initialize(8U, largeDatabase.SkeletonData.Joints.size());
    largeHistory.Push(largePose);
    const Anim::QueryFeatures largeFeatures{
        search.ExtractQueryFeatures(largeDatabase, query, largePose, largeHistory, 1.0F / 60.0F)};

    constexpr int LargeRuns{2000};
    std::uint32_t largeSelected{0U};
    const std::chrono::steady_clock::time_point largeSearchStart{std::chrono::steady_clock::now()};
    for (int run{0}; run < LargeRuns; ++run)
    {
        const Anim::SearchResult result{
            search.Search(largeDatabase, query, largeFeatures, largeSelected, searchConfig)};
        largeSelected = result.BestFrame;
    }
    const double largeSearchMicros{Microseconds(std::chrono::steady_clock::now() - largeSearchStart) / LargeRuns};

    // 长时程：CBLDemo 的默认路径（EnableLongHorizon = true）。这里同时覆盖
    // 逐帧长时程代价与 beam rollout 两层。
    Anim::SearchConfig longConfig{searchConfig};
    longConfig.LongHorizon = true;
    longConfig.LongHorizonDepth = 3U;
    longConfig.LongHorizonBeam = 8U;
    constexpr int LongRuns{200};
    std::uint32_t longSelected{0U};
    Anim::SearchResult longResult{};
    const std::chrono::steady_clock::time_point longSearchStart{std::chrono::steady_clock::now()};
    for (int run{0}; run < LongRuns; ++run)
    {
        longResult = search.Search(largeDatabase, query, largeFeatures, longSelected, longConfig);
        longSelected = longResult.BestFrame;
    }
    const double longSearchMicros{Microseconds(std::chrono::steady_clock::now() - longSearchStart) / LongRuns};

    Anim::RuntimeConfig largeRuntimeConfig{};
    largeRuntimeConfig.SearchRateHz = 30.0F;
    Anim::MotionRuntime largeRuntime{};
    if (!largeRuntime.Initialize(std::move(largeDatabase), largeRuntimeConfig))
    {
        std::fprintf(stderr, "animation bench: large runtime init failed\n");
        return EXIT_FAILURE;
    }
    constexpr int LargeTickRuns{1000};
    const std::chrono::steady_clock::time_point largeTickStart{std::chrono::steady_clock::now()};
    for (int tick{0}; tick < LargeTickRuns; ++tick)
    {
        const float speed{((tick / 240) % 2 == 0) ? 1.5F : 0.0F};
        Anim::MotionQuery tickQuery{MakeFlatQuery(static_cast<std::uint64_t>(tick), speed)};
        largeRuntime.Tick(tickQuery, 1.0F / 60.0F);
    }
    const double largeTickMicros{Microseconds(std::chrono::steady_clock::now() - largeTickStart) / LargeTickRuns};

    std::printf("BENCH anim_search_large_us=%.1f\n", largeSearchMicros);
    std::printf("BENCH anim_search_large_longhorizon_us=%.1f\n", longSearchMicros);
    std::printf(
        "BENCH anim_search_large_evaluated=%u/%u\n",
        search.Search(largeRuntime.GetDatabase(), query, largeFeatures, largeSelected, searchConfig).EvaluatedFrames,
        largeRuntime.GetDatabase().FrameCount());
    std::printf("BENCH anim_search_large_longhorizon_evaluated=%u/%u\n",
                longResult.EvaluatedFrames,
                largeRuntime.GetDatabase().FrameCount());
    std::printf("BENCH anim_tick_large_us=%.1f\n", largeTickMicros);
    std::printf("BENCH anim_large_frames=%u clips=%zu\n",
                largeRuntime.GetDatabase().FrameCount(),
                largeRuntime.GetDatabase().Clips.size());
    return EXIT_SUCCESS;
}
