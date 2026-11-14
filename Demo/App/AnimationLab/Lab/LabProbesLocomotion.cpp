// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabProbesLocomotion.cpp
 * @brief 动画 Lab 的移动/过渡/转向/录制/headless 探针。
 *
 * 每个探针都从 LoadLab 后的同一份 LabApp 出发，用 `TickLab()` 驱动真实移动与
 * 动画路径；门禁阈值写在探针内部，失败只返回 false。
 */

#include <AnimationLab/Lab/LabInternal.h>
#include <AnimationLab/Lab/LabMetrics.h>
#include <AnimationLab/Lab/LabProbes.h>
#include <AnimationLab/Lab/LabRecording.h>

#include <SDL3/SDL.h>
#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

namespace Cbl::Demo::AnimationLab
{
    /**
     * @brief 猴子测试：模拟用户输入，覆盖 Idle、八向 Walk 与四种转向，并校验片段真正切换。
     */
    [[nodiscard]] bool RunMonkey(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        constexpr std::uint32_t BlockTicks{24U};
        constexpr std::uint32_t WalkBlockCount{72U};
        constexpr std::uint32_t TurnStopTicks{150U};
        constexpr std::uint32_t TurnResumeTicks{90U};
        constexpr float Pi{3.141592653589793F};
        constexpr std::array<float, 4> TurnAngles{Pi * 0.5F, -Pi * 0.5F, Pi, -Pi};
        constexpr const char* WalkNames[4]{"Walk_Fwd_Loop", "Walk_L_Loop", "Walk_Bwd_Loop", "Walk_R_Loop"};

        Scene::Camera camera{};
        camera.SetOrbitAngles(0.0F, 0.0F);
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        ResetPivot(InOutApp);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};

        bool seenIdle{false};
        std::array<bool, 4> seenWalk{};
        LabMotionMetrics metrics{};
        bool seenTurn90Left{false};
        bool seenTurn90Right{false};
        bool seenTurn180Left{false};
        bool seenTurn180Right{false};

        const auto recordClip = [&]()
        {
            std::string name{};
            if (InOutApp.MotionMatchingReady &&
                (InOutApp.MotionReport.SelectedClip < InOutApp.MotionRuntime.GetDatabase().Clips.size()))
            {
                name = InOutApp.MotionRuntime.GetDatabase().Clips[InOutApp.MotionReport.SelectedClip].Name;
            }
            else
            {
                const int32_t clip{InOutApp.Player.GetClipIndex()};
                if ((clip >= 0) && (static_cast<std::size_t>(clip) < InOutApp.Asset.Animations.size()))
                {
                    name = InOutApp.Asset.Animations[static_cast<std::size_t>(clip)].Name;
                }
            }
            if (name == "Idle_Loop")
            {
                seenIdle = true;
            }
            for (std::size_t index{0U}; index < seenWalk.size(); ++index)
            {
                if (name == WalkNames[index])
                {
                    seenWalk[index] = true;
                }
            }
            seenTurn90Left = seenTurn90Left || (name == "Turn90_L");
            seenTurn90Right = seenTurn90Right || (name == "Turn90_R");
            seenTurn180Left = seenTurn180Left || (name == "Turn180_L");
            seenTurn180Right = seenTurn180Right || (name == "Turn180_R");
        };

        const auto sampleMotion = [&]() { metrics.Sample(InOutApp, 1.0F / 60.0F); };

        // 接地量：支撑脚必须贴在支撑面上。猴子测试里出现“支撑脚浮空”就是可见的飘。
        std::uint32_t groundStanceFrames{0U};
        std::uint32_t groundBadFrames{0U};
        float groundMaxHover{0.0F};
        std::uint32_t groundMaxHoverTick{0U};
        std::string groundMaxHoverClip{};
        float groundMaxPenetration{0.0F};
        std::uint32_t groundMaxPenetrationTick{0U};
        std::string groundMaxPenetrationClip{};
        std::uint32_t groundTick{0U};
        const auto sampleGround = [&]()
        {
            const FootGroundingDebug& ground{InOutApp.GroundingDebug};
            for (std::uint32_t foot{0U}; foot < ground.FootCount; ++foot)
            {
                if (!HasFlag(ground.Flags[foot], FootGroundingFlag::HasSurface) ||
                    (ground.Phase[foot] != FootGroundingPhase::Stance))
                {
                    continue;
                }
                ++groundStanceFrames;
                const float clearance{ground.Clearance[foot]};
                if (std::fabs(clearance) > 0.03F)
                {
                    ++groundBadFrames;
                }
                if (clearance > groundMaxHover)
                {
                    groundMaxHover = clearance;
                    groundMaxHoverTick = groundTick;
                    groundMaxHoverClip = CurrentClipName(InOutApp);
                }
                if (-clearance > groundMaxPenetration)
                {
                    groundMaxPenetration = -clearance;
                    groundMaxPenetrationTick = groundTick;
                    groundMaxPenetrationClip = CurrentClipName(InOutApp);
                }
                if (clearance < -0.08F)
                {
                    std::printf("MONKEY_GROUND_DEEP t=%u clip=%s foot=%u clr=%+.3f lift=%+.3f rest=%+.3f "
                                "root=%+.3f phase=%u flags=%u pose=(%.2f,%.2f,%.2f)\n",
                                groundTick,
                                CurrentClipName(InOutApp),
                                foot,
                                static_cast<double>(clearance),
                                static_cast<double>(ground.Lift[foot]),
                                static_cast<double>(ground.RestShift[foot]),
                                static_cast<double>(ground.RootOffset),
                                static_cast<unsigned>(ground.Phase[foot]),
                                ground.Flags[foot],
                                static_cast<double>(InOutApp.Movement.Position.x),
                                static_cast<double>(InOutApp.Movement.Position.y),
                                static_cast<double>(InOutApp.Movement.Position.z));
                }
            }
            ++groundTick;
        };

        recordClip();
        std::array<int, 9> actions{0, 1, 2, 3, 4, 5, 6, 7, 8};
        std::uint32_t random{InOptions.Seed};
        const auto nextRandom = [&random]()
        {
            random = (random * 1664525U) + 1013904223U;
            return random;
        };
        for (std::size_t index{actions.size()}; index > 1U; --index)
        {
            const std::size_t other{nextRandom() % index};
            std::swap(actions[index - 1U], actions[other]);
        }

        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        for (std::uint32_t frame{0U}; frame < (WalkBlockCount * BlockTicks); ++frame)
        {
            if ((frame % BlockTicks) == 0U)
            {
                const int action{actions[(frame / BlockTicks) % actions.size()]};
                keys.fill(false);
                keys[SDL_SCANCODE_W] = (action == 0) || (action == 1) || (action == 7);
                keys[SDL_SCANCODE_S] = (action == 3) || (action == 4) || (action == 5);
                keys[SDL_SCANCODE_A] = (action == 5) || (action == 6) || (action == 7);
                keys[SDL_SCANCODE_D] = (action == 1) || (action == 2) || (action == 3);
            }
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), 1.0F / 60.0F, moveConfig);
            recordClip();
            sampleMotion();
            sampleGround();
        }

        // 第二阶段：先松开 W 让速度降下来，再做四种相机朝向的 standing turn；
        // 最后恢复 W，验证转身后能回到 locomotion。移动中的 180° 不再硬塞
        // turn-in-place 片段，而是由 2.5 rad/s 限速朝向跟随 + 方向 Walk 处理。
        std::array<bool, SDL_SCANCODE_COUNT> walkKeys{};
        walkKeys[SDL_SCANCODE_W] = true;
        std::array<bool, SDL_SCANCODE_COUNT> stopKeys{};
        for (const float angle : TurnAngles)
        {
            // 每个 standing turn 从同一 yaw 起点测，避免上一次 180° 的 yaw
            // 让下一次的“最短角差”变成 0/360，覆盖不到对应方向的片段。
            InOutApp.Movement = LabMoveState{};
            ResetPivot(InOutApp);
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            const float cameraYaw{-(angle + (Pi * 0.5F))};
            camera.SetOrbitAngles(cameraYaw, 0.0F);
            for (std::uint32_t frame{0U}; frame < (TurnStopTicks + TurnResumeTicks); ++frame)
            {
                TickLab(InOutApp,
                        InOutApp.Scene.GetCollision(),
                        camera,
                        (frame < TurnStopTicks) ? stopKeys.data() : walkKeys.data(),
                        1.0F / 60.0F,
                        moveConfig);
                recordClip();
                sampleMotion();
                sampleGround();
            }
        }

        const Math::Vec3 movedPosition{InOutApp.Movement.Position};
        bool oneShotOk{true};
        if (InOutApp.MotionMatchingReady)
        {
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            for (const Anim::ClipInfo& clip : database.Clips)
            {
                if (clip.Looping || (clip.FrameCount < 2U) || Anim::HasTag(clip.Tags, Anim::ClipTag::TurnLeft) ||
                    Anim::HasTag(clip.Tags, Anim::ClipTag::TurnRight))
                {
                    // Turn180 的非 RM 版本首末姿态本来就接近（朝向由控制器补），
                    // 不能用“首末不同”判断采样是否正确。
                    continue;
                }
                Anim::Pose first{};
                first.Local = database.Frames[clip.FirstFrame].Local;
                first.ComputeGlobals(database.SkeletonData);
                Anim::Pose last{};
                last.Local = database.Frames[clip.FirstFrame + clip.FrameCount - 1U].Local;
                last.ComputeGlobals(database.SkeletonData);
                float difference{0.0F};
                for (std::size_t joint{0U}; joint < first.Global.size(); ++joint)
                {
                    difference = std::max(
                        difference, Anim::Length(first.Global[joint].Translation - last.Global[joint].Translation));
                }
                if (difference < 0.005F)
                {
                    std::printf(
                        "MONKEY_ONESHOT_BAD clip=%s delta=%.4f\n", clip.Name.c_str(), static_cast<double>(difference));
                    oneShotOk = false;
                }
            }
        }

        bool ok{seenIdle && oneShotOk};
        for (std::size_t index{0U}; index < seenWalk.size(); ++index)
        {
            if (!seenWalk[index])
            {
                std::printf("MONKEY_MISSING walk=%s\n", WalkNames[index]);
                ok = false;
            }
        }
        if (!seenTurn90Left)
        {
            std::printf("MONKEY_MISSING turn=Turn90_L\n");
            ok = false;
        }
        if (!seenTurn90Right)
        {
            std::printf("MONKEY_MISSING turn=Turn90_R\n");
            ok = false;
        }
        if (!seenTurn180Left)
        {
            std::printf("MONKEY_MISSING turn=Turn180_L\n");
            ok = false;
        }
        if (!seenTurn180Right)
        {
            std::printf("MONKEY_MISSING turn=Turn180_R\n");
            ok = false;
        }
        // 支撑脚接地：支撑相里 |净空| >3 cm 的帧占比 ≤10%，单帧悬空 ≤6 cm。
        {
            const float badRatio{(groundStanceFrames > 0U)
                                     ? (static_cast<float>(groundBadFrames) / static_cast<float>(groundStanceFrames))
                                     : 0.0F};
            const bool groundOk{(groundStanceFrames == 0U) ||
                                ((badRatio <= 0.10F) && (groundMaxHover <= 0.06F) && (groundMaxPenetration <= 0.10F))};
            std::printf("MONKEY_GROUND stanceFrames=%u bad=%.3f maxHover=%.3f@%u[%s] maxPen=%.3f@%u[%s] %s\n",
                        groundStanceFrames,
                        static_cast<double>(badRatio),
                        static_cast<double>(groundMaxHover),
                        groundMaxHoverTick,
                        groundMaxHoverClip.c_str(),
                        static_cast<double>(groundMaxPenetration),
                        groundMaxPenetrationTick,
                        groundMaxPenetrationClip.c_str(),
                        groundOk ? "ok" : "FAIL");
            ok = ok && groundOk;
        }
        if (!InOutApp.MotionMatchingReady || (InOutApp.MotionReport.EvaluatedFrames == 0U))
        {
            std::printf("MONKEY_MISSING mm ready=%u evaluated=%u\n",
                        InOutApp.MotionMatchingReady ? 1U : 0U,
                        InOutApp.MotionReport.EvaluatedFrames);
            ok = false;
        }
        if (glm::dot(movedPosition, movedPosition) < 0.25F)
        {
            std::printf("MONKEY_MISSING movement pos=(%.2f,%.2f,%.2f)\n",
                        static_cast<double>(movedPosition.x),
                        static_cast<double>(movedPosition.y),
                        static_cast<double>(movedPosition.z));
            ok = false;
        }
        if (InOutApp.MotionMatchingReady)
        {
            if (metrics.MaxJointStepMeters >= 0.13F)
            {
                std::printf("MONKEY_SMOOTH_FAIL jointStep=%.4f\n", static_cast<double>(metrics.MaxJointStepMeters));
                ok = false;
            }
            if (metrics.PlantedFootSamples == 0U)
            {
                std::printf("MONKEY_SMOOTH_FAIL plantedFootSamples=0\n");
                ok = false;
            }
            else if (metrics.AveragePlantedFootSpeed() >= 1.00F)
            {
                std::printf("MONKEY_SMOOTH_FAIL plantedFootAvg=%.4f\n",
                            static_cast<double>(metrics.AveragePlantedFootSpeed()));
                ok = false;
            }
            if (metrics.TurnWhileMovingTicks > 0U)
            {
                std::printf("MONKEY_TURN_MOVING ticks=%u\n", metrics.TurnWhileMovingTicks);
                ok = false;
            }
        }

        const double averageSearchMicros{(metrics.SearchSamples > 0U)
                                             ? (metrics.TotalSearchMicros / static_cast<double>(metrics.SearchSamples))
                                             : 0.0};
        std::printf("MONKEY_STATS seed=%u mode=%s idle=%u walk=%u/4 turns=%u%u%u%u "
                    "mmClips=%u mmFrames=%u mmStarts=%u mmTrans=%u searchUsAvg=%.1f searchUsMax=%.1f "
                    "jointStep=%.4f@%u j%u c%s f%u t%.2f tr%u plantedFootSpeed=%.3f(%u foot=%u phase=%u h=%.3f "
                    "local=%.3f body=%.3f authored=%.3f db=%.3f age=%u avg=%.3f) turnMoving=%u "
                    "pos=(%.2f,%.2f,%.2f)\n",
                    static_cast<unsigned>(InOptions.Seed),
                    "mm",
                    seenIdle ? 1U : 0U,
                    static_cast<unsigned>(std::count(seenWalk.begin(), seenWalk.end(), true)),
                    seenTurn90Left ? 1U : 0U,
                    seenTurn90Right ? 1U : 0U,
                    seenTurn180Left ? 1U : 0U,
                    seenTurn180Right ? 1U : 0U,
                    metrics.ClipChanges,
                    metrics.FrameChanges,
                    metrics.TransitionStarts,
                    metrics.TransitionTicks,
                    averageSearchMicros,
                    static_cast<double>(metrics.MaxSearchMicros),
                    static_cast<double>(metrics.MaxJointStepMeters),
                    metrics.MaxJointStepTick,
                    metrics.MaxJointStepJoint,
                    (metrics.MaxJointStepClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
                        ? InOutApp.MotionRuntime.GetDatabase().Clips[metrics.MaxJointStepClip].Name.c_str()
                        : "?",
                    metrics.MaxJointStepFrame,
                    static_cast<double>(metrics.MaxJointStepTime),
                    metrics.MaxJointStepTransition ? 1U : 0U,
                    static_cast<double>(metrics.MaxPlantedFootSpeedMps),
                    metrics.PlantedFootSamples,
                    metrics.MaxPlantedFootIndex,
                    metrics.MaxPlantedFootPhase,
                    static_cast<double>(metrics.MaxPlantedFootHeight),
                    static_cast<double>(metrics.MaxPlantedFootLocalSpeed),
                    static_cast<double>(metrics.MaxPlantedFootBodySpeed),
                    static_cast<double>(metrics.MaxPlantedFootAuthoredSpeed),
                    static_cast<double>(metrics.MaxPlantedFootDbSpeed),
                    metrics.MaxPlantedFootSupportTicks,
                    static_cast<double>(metrics.AveragePlantedFootSpeed()),
                    metrics.TurnWhileMovingTicks,
                    static_cast<double>(movedPosition.x),
                    static_cast<double>(movedPosition.y),
                    static_cast<double>(movedPosition.z));
        std::printf("%s seed=%u\n", ok ? "MONKEY_OK" : "MONKEY_FAIL", static_cast<unsigned>(InOptions.Seed));
        return ok;
    }

    /** @brief 诊断：用纯左移查询打印 Walk 片段代价，确认方向特征是否对齐。 */
    [[nodiscard]] bool RunCostProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady || (InOutApp.MotionRuntime.GetDatabase().Frames.size() <= 29U))
        {
            std::printf("COST_PROBE no database\n");
            return false;
        }
        const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
        Anim::MotionSearch search{};
        Anim::Pose pose{};
        pose.Local = database.Frames[9U + 20U].Local;
        pose.ComputeGlobals(database.SkeletonData);
        Anim::PoseHistory history{};
        history.Initialize(8U, database.SkeletonData.Joints.size());
        history.Push(pose);
        Anim::MotionQuery query{};
        query.DeltaSeconds = 1.0F / 60.0F;
        query.Grounded = 1U;
        query.Velocity = Anim::Vec3{1.2F, 0.0F, 0.0F};
        for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
        {
            const float time{0.2F * static_cast<float>(sample + 1U)};
            query.Trajectory[sample].Time = time;
            query.Trajectory[sample].Position = Anim::Vec2{1.2F * time, 0.0F};
            query.Trajectory[sample].Direction = Anim::Vec2{0.0F, 1.0F};
        }
        const Anim::QueryFeatures features{
            search.ExtractQueryFeatures(database, query, pose, history, query.DeltaSeconds)};
        Anim::SearchConfig config{};
        config.Mode = Anim::SearchMode::BruteForce;
        std::printf("COST_QUERY traj=(%.2f,%.2f) (%.2f,%.2f) (%.2f,%.2f) valid=%u\n",
                    static_cast<double>(features.Values[0]),
                    static_cast<double>(features.Values[1]),
                    static_cast<double>(features.Values[2]),
                    static_cast<double>(features.Values[3]),
                    static_cast<double>(features.Values[4]),
                    static_cast<double>(features.Values[5]),
                    features.Valid ? 1U : 0U);
        for (std::size_t index{0U}; index < database.Clips.size(); ++index)
        {
            const Anim::ClipInfo& clip{database.Clips[index]};
            if (clip.Name.find("Walk_") == std::string::npos)
            {
                continue;
            }
            const std::uint32_t frameIndex{clip.FirstFrame + std::min<std::uint32_t>(20U, clip.FrameCount - 1U)};
            const Anim::MotionFrame& frame{database.Frames[frameIndex]};
            std::printf("COST %s cost=%.4f traj=(%.2f,%.2f)(%.2f,%.2f)(%.2f,%.2f) dir=(%.2f,%.2f)\n",
                        clip.Name.c_str(),
                        static_cast<double>(search.ComputeCost(database, query, features, frameIndex, config)),
                        static_cast<double>(frame.Features[0]),
                        static_cast<double>(frame.Features[1]),
                        static_cast<double>(frame.Features[2]),
                        static_cast<double>(frame.Features[3]),
                        static_cast<double>(frame.Features[4]),
                        static_cast<double>(frame.Features[5]),
                        static_cast<double>(frame.Features[6]),
                        static_cast<double>(frame.Features[7]));
        }
        for (const Anim::ClipInfo& clip : database.Clips)
        {
            if (clip.Name.find("Walk_") != std::string::npos)
            {
                float maxLateral{0.0F};
                float yawSum{0.0F};
                std::uint32_t maxFrame{0U};
                for (std::uint32_t frameIndex{0U}; frameIndex < clip.FrameCount; ++frameIndex)
                {
                    const Anim::MotionFrame& frame{database.Frames[clip.FirstFrame + frameIndex]};
                    Anim::Pose sample{};
                    sample.Local = frame.Local;
                    sample.ComputeGlobals(database.SkeletonData);
                    const Anim::Vec3 frameForward{Anim::Rotate(
                        sample.JointRotation(database.SkeletonData.SimulatedBone), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    yawSum += Anim::YawFromDirection(frameForward);
                    for (const Anim::FootDefinition& foot : database.SkeletonData.Feet)
                    {
                        const Anim::Vec3 hip{sample.JointPosition(foot.Hip)};
                        const Anim::Vec3 knee{sample.JointPosition(foot.Knee)};
                        const Anim::Vec3 ankle{sample.JointPosition(foot.Ankle)};
                        const Anim::Vec3 axis{ankle - hip};
                        const float axisSquared{Anim::LengthSquared(axis)};
                        const float t{(axisSquared > 1.0e-8F)
                                          ? Anim::Clamp(Anim::Dot(knee - hip, axis) / axisSquared, 0.0F, 1.0F)
                                          : 0.0F};
                        const float lineX{hip.X + ((ankle.X - hip.X) * t)};
                        const float lateral{std::fabs(knee.X - lineX)};
                        if (lateral > maxLateral)
                        {
                            maxLateral = lateral;
                            maxFrame = frameIndex;
                        }
                    }
                }
                const Anim::MotionFrame& maxFrameData{database.Frames[clip.FirstFrame + maxFrame]};
                Anim::Pose maxPose{};
                maxPose.Local = maxFrameData.Local;
                maxPose.ComputeGlobals(database.SkeletonData);
                const Anim::Vec3 bodyForward{Anim::Rotate(maxPose.JointRotation(database.SkeletonData.SimulatedBone),
                                                          Anim::Vec3{0.0F, 0.0F, 1.0F})};
                float excursionSum{0.0F};
                std::uint32_t validFeet{0U};
                float bestDx{0.0F};
                float bestDz{0.0F};
                for (std::uint32_t foot{0U}; foot < database.SkeletonData.Feet.size(); ++foot)
                {
                    float excursion{0.0F};
                    for (std::uint32_t a{0U}; a < clip.FrameCount; ++a)
                    {
                        for (std::uint32_t b{a + 1U}; b < clip.FrameCount; ++b)
                        {
                            const Anim::Vec3& pa{database.Frames[clip.FirstFrame + a].Feet[foot].PositionLocal};
                            const Anim::Vec3& pb{database.Frames[clip.FirstFrame + b].Feet[foot].PositionLocal};
                            const float dx{pb.X - pa.X};
                            const float dz{pb.Z - pa.Z};
                            const float distance{std::sqrt((dx * dx) + (dz * dz))};
                            if (distance > excursion)
                            {
                                excursion = distance;
                                bestDx = dx;
                                bestDz = dz;
                            }
                        }
                    }
                    if (excursion > 0.0F)
                    {
                        excursionSum += excursion;
                        ++validFeet;
                    }
                }
                const float duration{clip.Duration};
                const float measured{(validFeet > 0U) && (duration > 0.0F)
                                         ? ((2.0F * (excursionSum / static_cast<float>(validFeet))) / duration)
                                         : 0.0F};
                float maxRootMotion{0.0F};
                for (std::uint32_t frameIndex{0U}; frameIndex < clip.FrameCount; ++frameIndex)
                {
                    const Anim::Vec3& root{database.Frames[clip.FirstFrame + frameIndex].RootPosition};
                    maxRootMotion = std::max(maxRootMotion, std::sqrt((root.X * root.X) + (root.Z * root.Z)));
                }
                float stanceSpeedSum{0.0F};
                std::uint32_t stanceSpeedCount{0U};
                float stanceVx{0.0F};
                float stanceVz{0.0F};
                const float directionLength{std::sqrt((bestDx * bestDx) + (bestDz * bestDz))};
                if (directionLength > 1.0e-5F)
                {
                    const float dirX{bestDx / directionLength};
                    const float dirZ{bestDz / directionLength};
                    for (std::uint32_t frameIndex{0U}; frameIndex < clip.FrameCount; ++frameIndex)
                    {
                        const Anim::MotionFrame& frame{database.Frames[clip.FirstFrame + frameIndex]};
                        for (std::uint32_t foot{0U}; foot < frame.FootCount; ++foot)
                        {
                            if (frame.Feet[foot].Phase != Anim::FootPhase::Support)
                            {
                                continue;
                            }
                            const Anim::Vec3& velocity{frame.Feet[foot].VelocityLocal};
                            stanceVx += velocity.X;
                            stanceVz += velocity.Z;
                            const float speed{-(velocity.X * dirX) - (velocity.Z * dirZ)};
                            if (speed > 0.0F)
                            {
                                stanceSpeedSum += speed;
                                ++stanceSpeedCount;
                            }
                        }
                    }
                }
                const float stanceSpeed{
                    (stanceSpeedCount > 0U) ? (stanceSpeedSum / static_cast<float>(stanceSpeedCount)) : 0.0F};
                const float stanceDir{(stanceSpeedCount > 0U) ? (std::atan2(stanceVx, stanceVz) * 57.2957795F) : 0.0F};
                const float stanceVector{(stanceSpeedCount > 0U)
                                             ? (std::sqrt((stanceVx * stanceVx) + (stanceVz * stanceVz)) /
                                                static_cast<float>(stanceSpeedCount))
                                             : 0.0F};
                float leftSupportPhase{-1.0F};
                for (std::uint32_t frameIndex{0U}; frameIndex < clip.FrameCount; ++frameIndex)
                {
                    if (database.Frames[clip.FirstFrame + frameIndex].Feet[0U].Phase == Anim::FootPhase::Support)
                    {
                        leftSupportPhase = static_cast<float>(frameIndex) / static_cast<float>(clip.FrameCount);
                        break;
                    }
                }
                std::printf("WALKLEG %s lateral=%.4f frame=%u bodyYaw=%.1f avgYaw=%.1f authored=%.2f "
                            "measured=%.2f stance=%.2f stanceDir=%.0f stanceVec=%.2f root=%.3f footDir=%.0f "
                            "support=%.2f duration=%.2f\n",
                            clip.Name.c_str(),
                            static_cast<double>(maxLateral),
                            maxFrame,
                            static_cast<double>(Anim::YawFromDirection(bodyForward) * 57.2957795F),
                            static_cast<double>((yawSum / static_cast<float>(clip.FrameCount)) * 57.2957795F),
                            static_cast<double>(clip.AuthoredSpeedMps),
                            static_cast<double>(measured),
                            static_cast<double>(stanceSpeed),
                            static_cast<double>(stanceDir),
                            static_cast<double>(stanceVector),
                            static_cast<double>(maxRootMotion),
                            static_cast<double>(std::atan2(bestDx, bestDz) * 57.2957795F),
                            static_cast<double>(leftSupportPhase),
                            static_cast<double>(duration));
                continue;
            }
            if ((clip.Name.find("Turn90") == std::string::npos) && (clip.Name.find("Turn180") == std::string::npos))
            {
                continue;
            }
            float maxLateral{0.0F};
            float maxRatio{0.0F};
            for (std::uint32_t frameIndex{0U}; frameIndex < clip.FrameCount; ++frameIndex)
            {
                const Anim::MotionFrame& frame{database.Frames[clip.FirstFrame + frameIndex]};
                Anim::Pose sample{};
                sample.Local = frame.Local;
                sample.ComputeGlobals(database.SkeletonData);
                for (const Anim::FootDefinition& foot : database.SkeletonData.Feet)
                {
                    const Anim::Vec3 hip{sample.JointPosition(foot.Hip)};
                    const Anim::Vec3 knee{sample.JointPosition(foot.Knee)};
                    const Anim::Vec3 ankle{sample.JointPosition(foot.Ankle)};
                    const Anim::Vec3 axis{ankle - hip};
                    const float axisSquared{Anim::LengthSquared(axis)};
                    const float t{(axisSquared > 1.0e-8F)
                                      ? Anim::Clamp(Anim::Dot(knee - hip, axis) / axisSquared, 0.0F, 1.0F)
                                      : 0.0F};
                    const float lineX{hip.X + ((ankle.X - hip.X) * t)};
                    maxLateral = std::max(maxLateral, std::fabs(knee.X - lineX));
                    const float l1{Anim::Length(knee - hip)};
                    const float l2{Anim::Length(ankle - knee)};
                    if (l1 + l2 > 1.0e-5F)
                    {
                        maxRatio = std::max(maxRatio, Anim::Length(axis) / (l1 + l2));
                    }
                }
            }
            float totalYaw{0.0F};
            float totalDistance{0.0F};
            for (std::uint32_t frameIndex{0U}; frameIndex < clip.FrameCount; ++frameIndex)
            {
                const Anim::MotionFrame& frame{database.Frames[clip.FirstFrame + frameIndex]};
                totalYaw += frame.RootYawDelta;
                totalDistance += Anim::Length(frame.RootDelta);
            }
            float bodyYawStart{0.0F};
            float bodyYawEnd{0.0F};
            float rootYawStart{0.0F};
            float rootYawEnd{0.0F};
            float pelvisYawStart{0.0F};
            float pelvisYawEnd{0.0F};
            if (clip.FrameCount > 0U)
            {
                Anim::Pose first{};
                first.Local = database.Frames[clip.FirstFrame].Local;
                first.ComputeGlobals(database.SkeletonData);
                Anim::Pose last{};
                last.Local = database.Frames[clip.FirstFrame + clip.FrameCount - 1U].Local;
                last.ComputeGlobals(database.SkeletonData);
                const Anim::Vec3 firstForward{Anim::Rotate(first.JointRotation(database.SkeletonData.SimulatedBone),
                                                           Anim::Vec3{0.0F, 0.0F, 1.0F})};
                const Anim::Vec3 lastForward{Anim::Rotate(last.JointRotation(database.SkeletonData.SimulatedBone),
                                                          Anim::Vec3{0.0F, 0.0F, 1.0F})};
                bodyYawStart = Anim::YawFromDirection(firstForward) * 57.2957795F;
                bodyYawEnd = Anim::YawFromDirection(lastForward) * 57.2957795F;
                const std::int32_t rootJoint{database.SkeletonData.RootJoint};
                if (rootJoint >= 0)
                {
                    const Anim::Vec3 firstRoot{
                        Anim::Rotate(first.JointRotation(rootJoint), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    const Anim::Vec3 lastRoot{
                        Anim::Rotate(last.JointRotation(rootJoint), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    rootYawStart = Anim::YawFromDirection(firstRoot) * 57.2957795F;
                    rootYawEnd = Anim::YawFromDirection(lastRoot) * 57.2957795F;
                }
                const std::int32_t hip{database.SkeletonData.HipJoint};
                if (hip >= 0)
                {
                    const Anim::Vec3 firstHip{Anim::Rotate(first.JointRotation(hip), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    const Anim::Vec3 lastHip{Anim::Rotate(last.JointRotation(hip), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    pelvisYawStart = Anim::YawFromDirection(firstHip) * 57.2957795F;
                    pelvisYawEnd = Anim::YawFromDirection(lastHip) * 57.2957795F;
                }
            }
            std::printf("TURNROOT %s policy=%u frames=%u totalYaw=%.1f totalDistance=%.3f "
                        "bodyYaw=%.1f->%.1f rootYaw=%.1f->%.1f pelvisYaw=%.1f->%.1f duration=%.2f\n",
                        clip.Name.c_str(),
                        static_cast<unsigned>(clip.RootPolicy),
                        clip.FrameCount,
                        static_cast<double>(totalYaw * 57.2957795F),
                        static_cast<double>(totalDistance),
                        static_cast<double>(bodyYawStart),
                        static_cast<double>(bodyYawEnd),
                        static_cast<double>(rootYawStart),
                        static_cast<double>(rootYawEnd),
                        static_cast<double>(pelvisYawStart),
                        static_cast<double>(pelvisYawEnd),
                        static_cast<double>(clip.Duration));
            float footTravel{0.0F};
            if (clip.FrameCount > 0U)
            {
                Anim::Pose first{};
                first.Local = database.Frames[clip.FirstFrame].Local;
                first.ComputeGlobals(database.SkeletonData);
                for (const Anim::FootDefinition& foot : database.SkeletonData.Feet)
                {
                    const Anim::Vec3 start{first.JointPosition(foot.Ankle)};
                    float maxTravel{0.0F};
                    for (std::uint32_t frameIndex{0U}; frameIndex < clip.FrameCount; ++frameIndex)
                    {
                        Anim::Pose sample{};
                        sample.Local = database.Frames[clip.FirstFrame + frameIndex].Local;
                        sample.ComputeGlobals(database.SkeletonData);
                        maxTravel = std::max(maxTravel, Anim::Length(sample.JointPosition(foot.Ankle) - start));
                    }
                    footTravel = std::max(footTravel, maxTravel);
                }
            }
            std::printf("TURNLEG %s lateral=%.4f ratio=%.4f footTravel=%.3f\n",
                        clip.Name.c_str(),
                        static_cast<double>(maxLateral),
                        static_cast<double>(maxRatio),
                        static_cast<double>(footTravel));
        }
        return true;
    }

    /**
     * @brief 稳定行走 / 停步场景：固定 W 十秒再松开，量测过渡与脚锁，不混入连续换向。
     */
    [[nodiscard]] bool RunSteady(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        Scene::Camera camera{};
        camera.SetOrbitAngles(0.0F, 0.0F);
        const Math::Vec3 view{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(view.x, view.z);
        ResetPivot(InOutApp);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        if (InOutApp.MotionMatchingReady)
        {
            InOutApp.MotionMatchingReady =
                InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, InOptions.DiagonalClips));
            if (InOutApp.MotionMatchingReady)
            {
                (void)ConfigureContinuousLocomotion(InOutApp, InOptions.Continuous, false);
            }
        }

        LabMotionMetrics metrics{};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        const auto step = [&](const bool* InKeys, std::uint32_t InTicks)
        {
            for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, InKeys, 1.0F / 60.0F, moveConfig);
                metrics.Sample(InOutApp, 1.0F / 60.0F);
            }
        };

        std::array<bool, SDL_SCANCODE_COUNT> walkKeys{};
        walkKeys[SDL_SCANCODE_W] = true;
        step(walkKeys.data(), 60U);
        metrics.Reset();
        step(walkKeys.data(), 540U);
        const Math::Vec3 walkEnd{InOutApp.Movement.Position};
        std::array<bool, SDL_SCANCODE_COUNT> stopKeys{};
        step(stopKeys.data(), 180U);

        const float distance{glm::length(Math::Vec3{walkEnd.x, 0.0F, walkEnd.z})};
        // 最大伸展时 SolveTwoBoneIk 会夹紧（Toe-off 很常见），夹紧本身不是滑动；
        // 真正的滑动门禁是“种植脚世界位移速度”。夹紧计数只防回归到 500+ 的持续夹紧。
        const bool smooth{(metrics.MaxJointStepMeters < 0.12F) && (metrics.PlantedFootSamples > 0U) &&
                          (metrics.AveragePlantedFootSpeed() < 0.60F) && (metrics.ClampedFootTicks < 400U)};
        const bool ok{(distance > 1.0F) && (metrics.ClipChanges > 0U) && smooth};
        std::printf(
            "STEADY_STATS mode=%s distance=%.2f smooth=%u clips=%u frames=%u starts=%u trans=%u "
            "maxJointStep=%.4f plantedFoot=%.3f@%u c%s foot=%u phase=%u h=%.3f local=%.3f body=%.3f authored=%.3f "
            "db=%.3f age=%u avg=%.3f "
            "clamp=%u displayAccel=%.1f@%u/%u "
            "searchUsAvg=%.1f "
            "pos=(%.2f,%.2f,%.2f)\n",
            "mm",
            static_cast<double>(distance),
            smooth ? 1U : 0U,
            metrics.ClipChanges,
            metrics.FrameChanges,
            metrics.TransitionStarts,
            metrics.TransitionTicks,
            static_cast<double>(metrics.MaxJointStepMeters),
            static_cast<double>(metrics.MaxPlantedFootSpeedMps),
            metrics.MaxPlantedFootTick,
            (metrics.MaxPlantedFootClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
                ? InOutApp.MotionRuntime.GetDatabase().Clips[metrics.MaxPlantedFootClip].Name.c_str()
                : "?",
            metrics.MaxPlantedFootIndex,
            metrics.MaxPlantedFootPhase,
            static_cast<double>(metrics.MaxPlantedFootHeight),
            static_cast<double>(metrics.MaxPlantedFootLocalSpeed),
            static_cast<double>(metrics.MaxPlantedFootBodySpeed),
            static_cast<double>(metrics.MaxPlantedFootAuthoredSpeed),
            static_cast<double>(metrics.MaxPlantedFootDbSpeed),
            metrics.MaxPlantedFootSupportTicks,
            static_cast<double>(metrics.AveragePlantedFootSpeed()),
            metrics.ClampedFootTicks,
            static_cast<double>(metrics.MaxDisplayJointAccelerationMps2),
            metrics.MaxDisplayAccelerationTick,
            metrics.MaxDisplayAccelerationJoint,
            (metrics.SearchSamples > 0U) ? (metrics.TotalSearchMicros / static_cast<double>(metrics.SearchSamples))
                                         : 0.0,
            static_cast<double>(InOutApp.Movement.Position.x),
            static_cast<double>(InOutApp.Movement.Position.y),
            static_cast<double>(InOutApp.Movement.Position.z));
        std::printf("%s\n", ok ? "STEADY_OK" : "STEADY_FAIL");
        return ok;
    }

    /**
     * @brief 停步探针：满速行走后松键，验证 Walk→Idle 及时切换、不被 0.2× 慢放留在屏幕上。
     *
     * 松键后身体从 1.07 m/s 以 8 m/s² 减速；播放率 = bodySpeed / 片段标定速度（Walk 1.07），
     * 下限 0.2×。旧逻辑要等速度掉到 0.2 才允许 Idle，Walk 会以 0.2× 爬行 0.2–0.5 s。
     * 现在速度 <0.75 就取消过渡并强制 Idle 搜索，Walk 最低约 0.68×。
     */
    [[nodiscard]] bool RunStopProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr std::uint32_t WalkTicks{180U};
        constexpr std::uint32_t StopTicks{120U};
        constexpr std::uint32_t IdleTickLimit{12U};
        // 新行为：制动期播放率 = bodySpeed/authored，随速度线性降到距离匹配下限
        // 0.2×；速度 <0.20 m/s 才切 Idle。旧门禁的 0.55× 是固定地板时代的读数。
        constexpr float MinWalkScale{0.15F};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, false));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        for (std::uint32_t index{0U}; index < WalkTicks; ++index)
        {
            tick();
        }
        const float releaseSpeed{
            glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
        const std::string releaseClip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
        keys.fill(false);
        std::uint32_t idleTick{StopTicks};
        std::uint32_t walkAfterStop{0U};
        float minWalkScale{10.0F};
        bool sawBackward{false};
        LabMotionMetrics metrics{};
        metrics.Reset();
        for (std::uint32_t index{0U}; index < StopTicks; ++index)
        {
            tick();
            metrics.Sample(InOutApp, DeltaSeconds);
            const char* name{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            if ((idleTick == StopTicks) && (std::strcmp(name, "Idle_Loop") == 0))
            {
                idleTick = index;
                continue;
            }
            if (idleTick != StopTicks)
            {
                continue;
            }
            ++walkAfterStop;
            if (std::string{name}.find("Walk_Bwd") != std::string::npos)
            {
                sawBackward = true;
            }
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
            const float authored{(selected < database.Clips.size()) ? database.Clips[selected].AuthoredSpeedMps : 0.0F};
            const float speed{
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
            minWalkScale =
                std::min(minWalkScale,
                         Anim::RootMotionLedger::ComputePlaybackScale(speed, authored, Anim::DistanceMatchingConfig{}));
        }
        const bool releaseOk{(releaseSpeed > 1.0F) && (releaseClip.find("Walk") != std::string::npos)};
        const bool idleOk{idleTick <= IdleTickLimit};
        const bool scaleOk{minWalkScale >= MinWalkScale};
        const bool stepOk{metrics.MaxJointStepMeters < 0.12F};
        const bool ok{InOutApp.MotionMatchingReady && releaseOk && idleOk && scaleOk && stepOk && !sawBackward};
        std::printf("STOP_STATS release=%.2f clip=%s idleTick=%u walkTicks=%u minScale=%.2f jointStep=%.4f bwd=%u\n",
                    static_cast<double>(releaseSpeed),
                    releaseClip.c_str(),
                    idleTick,
                    walkAfterStop,
                    (minWalkScale > 9.0F) ? 0.0 : static_cast<double>(minWalkScale),
                    static_cast<double>(metrics.MaxJointStepMeters),
                    sawBackward ? 1U : 0U);
        std::printf("%s\n", ok ? "STOP_OK" : "STOP_FAIL");
        return ok;
    }

    /**
     * @brief 起步探针：从 Idle 按 W，检查 Walk 是否立即选中、起步位移与种植脚速度。
     *
     * 起步时身体会立刻加速，如果动画还在 Idle（或 Idle→Walk 过渡太长），脚没有向后
     * 踩地，角色就会整体前移一点。这里量：Walk 首次选中的 tick、选中前身体位移、
     * 起步段种植脚最大速度。
     */
    [[nodiscard]] bool RunStartProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr std::uint32_t IdleTicks{90U};
        constexpr std::uint32_t StartTicks{60U};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, false));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        for (std::uint32_t index{0U}; index < IdleTicks; ++index)
        {
            tick();
        }
        LabMotionMetrics metrics{};
        metrics.Reset();
        const Math::Vec3 startPosition{InOutApp.Movement.Position};
        keys[SDL_SCANCODE_W] = true;
        std::uint32_t walkTick{StartTicks};
        std::uint32_t transitionTicks{0U};
        float preWalk{0.0F};
        // 融合档：发力前摇必须等步态支撑相。记录首次 Stance 之前身体是否被推走、
        // 是否已经施加了主动加速度；这是“腿还没踩下去就发力”的回归判据。
        const bool kernelActive{IsLabKernelActive(InOutApp)};
        bool stanceSeen{!kernelActive};
        float preStanceDisplacement{0.0F};
        float forceBeforeStance{0.0F};
        float forceAtStance{0.0F};
        for (std::uint32_t index{0U}; index < StartTicks; ++index)
        {
            tick();
            metrics.Sample(InOutApp, DeltaSeconds);
            if (kernelActive)
            {
                if (!stanceSeen && (InOutApp.Kernel.StanceFootCount > 0U))
                {
                    stanceSeen = true;
                    // 进入 Support 的第一帧只落脚：主动加速度仍应为 0。
                    forceAtStance = static_cast<float>(InOutApp.Kernel.AppliedAccelMps2);
                }
                if (!stanceSeen)
                {
                    const Math::Vec3 moved{InOutApp.Movement.Position - startPosition};
                    preStanceDisplacement =
                        std::max(preStanceDisplacement, glm::length(Math::Vec3{moved.x, 0.0F, moved.z}));
                    forceBeforeStance =
                        std::max(forceBeforeStance, static_cast<float>(InOutApp.Kernel.AppliedAccelMps2));
                }
            }
            if (InOutApp.MotionReport.TransitionActive)
            {
                ++transitionTicks;
            }
            const std::string name{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            if ((walkTick == StartTicks) && (name.find("Walk") != std::string::npos))
            {
                walkTick = index;
                const Math::Vec3 moved{InOutApp.Movement.Position - startPosition};
                preWalk = glm::length(Math::Vec3{moved.x, 0.0F, moved.z});
            }
        }
        const bool walkOk{walkTick <= 2U};
        const bool glideOk{preWalk < 0.05F};
        const bool plantedOk{metrics.MaxPlantedFootSpeedMps < 1.20F};
        const bool stepOk{metrics.MaxJointStepMeters < 0.10F};
        // 第一只支撑脚进入 Support 后应立刻按完整接触力发力；不再要求
        // forceAtStance ≈ 0（旧“第一帧只落脚”会把首脚力量乘成一半）。
        const bool windupOk{!kernelActive || (stanceSeen && (preStanceDisplacement < 0.02F) &&
                                              (forceBeforeStance < 0.01F) && (forceAtStance > 0.20F))};
        const bool ok{InOutApp.MotionMatchingReady && walkOk && glideOk && plantedOk && stepOk && windupOk};
        std::printf("START_STATS walkTick=%u preWalk=%.3f transitionTicks=%u planted=%.2f jointStep=%.4f "
                    "preStance=%.3f forcePreStance=%.2f forceAtStance=%.2f windup=%u\n",
                    walkTick,
                    static_cast<double>(preWalk),
                    transitionTicks,
                    static_cast<double>(metrics.MaxPlantedFootSpeedMps),
                    static_cast<double>(metrics.MaxJointStepMeters),
                    static_cast<double>(preStanceDisplacement),
                    static_cast<double>(forceBeforeStance),
                    static_cast<double>(forceAtStance),
                    windupOk ? 1U : 0U);
        std::printf("%s\n", ok ? "START_OK" : "START_FAIL");
        return ok;
    }

    /**
     * @brief 过渡质量探针：交替 W/A/D/S，比较过渡期与稳态的踝/膝速度和关节步长。
     *
     * crossfade 双实例会把目标片段速度按权重从 0 拉到 1，过渡期肢体速度容易和稳态
     * 不一致；inertialization 让目标片段从切换起全速播放，只叠加衰减偏移。这里用
     * 稳态行走的最大踝速度与过渡期最大值做比值门禁。
     */
    [[nodiscard]] bool RunTransitionProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr std::uint32_t WarmupTicks{120U};
        constexpr std::uint32_t SteadyTicks{120U};
        constexpr std::uint32_t BlockTicks{30U};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, false));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
        std::array<std::int32_t, 4> joints{
            Anim::InvalidJoint, Anim::InvalidJoint, Anim::InvalidJoint, Anim::InvalidJoint};
        if (skeleton.Feet.size() > 0U)
        {
            joints[0] = skeleton.Feet[0].Ankle;
            joints[1] = skeleton.Feet[0].Knee;
        }
        if (skeleton.Feet.size() > 1U)
        {
            joints[2] = skeleton.Feet[1].Ankle;
            joints[3] = skeleton.Feet[1].Knee;
        }
        const auto validJoint = [&skeleton](std::int32_t InJoint)
        { return (InJoint >= 0) && (static_cast<std::size_t>(InJoint) < skeleton.Joints.size()); };
        std::array<Anim::Vec3, 4> previousPositions{};
        std::array<Anim::Vec3, 4> currentPositions{};
        bool hasPrevious{false};
        const auto capture = [&]()
        {
            const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
            for (std::size_t index{0U}; index < joints.size(); ++index)
            {
                currentPositions[index] = validJoint(joints[index]) ? pose.JointPosition(joints[index]) : Anim::Vec3{};
            }
        };
        std::array<float, 4> speeds{};
        float maxStep{0.0F};
        const auto measure = [&]()
        {
            maxStep = 0.0F;
            for (std::size_t index{0U}; index < joints.size(); ++index)
            {
                const Anim::Vec3 delta{currentPositions[index] - previousPositions[index]};
                const float distance{Anim::Length(delta)};
                speeds[index] = hasPrevious ? (distance / DeltaSeconds) : 0.0F;
                maxStep = std::max(maxStep, distance);
            }
            previousPositions = currentPositions;
            hasPrevious = true;
        };
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        keys[SDL_SCANCODE_W] = true;
        for (std::uint32_t index{0U}; index < WarmupTicks; ++index)
        {
            tick();
        }
        capture();
        measure();
        float steadyAnkle{0.0F};
        float steadyKnee{0.0F};
        float steadyStep{0.0F};
        for (std::uint32_t index{0U}; index < SteadyTicks; ++index)
        {
            tick();
            capture();
            measure();
            steadyAnkle = std::max(steadyAnkle, std::max(speeds[0], speeds[2]));
            steadyKnee = std::max(steadyKnee, std::max(speeds[1], speeds[3]));
            steadyStep = std::max(steadyStep, maxStep);
        }
        constexpr std::array<SDL_Scancode, 6> BlockKeys{
            SDL_SCANCODE_A, SDL_SCANCODE_D, SDL_SCANCODE_W, SDL_SCANCODE_D, SDL_SCANCODE_A, SDL_SCANCODE_W};
        float transitionAnkle{0.0F};
        float transitionKnee{0.0F};
        float transitionStep{0.0F};
        std::uint32_t transitionTicks{0U};
        std::uint32_t switches{0U};
        std::uint32_t previousClip{0xFFFFFFFFU};
        for (const SDL_Scancode blockKey : BlockKeys)
        {
            keys.fill(false);
            keys[blockKey] = true;
            for (std::uint32_t index{0U}; index < BlockTicks; ++index)
            {
                tick();
                capture();
                measure();
                const Anim::MotionReport& report{InOutApp.MotionReport};
                if (report.SelectedClip != previousClip)
                {
                    ++switches;
                    previousClip = report.SelectedClip;
                }
                if (report.TransitionActive)
                {
                    ++transitionTicks;
                    transitionAnkle = std::max(transitionAnkle, std::max(speeds[0], speeds[2]));
                    transitionKnee = std::max(transitionKnee, std::max(speeds[1], speeds[3]));
                    transitionStep = std::max(transitionStep, maxStep);
                }
            }
        }
        const float ratio{(steadyAnkle > 1.0e-4F) ? (transitionAnkle / steadyAnkle) : 0.0F};
        const bool ratioOk{(ratio > 0.0F) && (ratio <= 1.20F)};
        const bool stepOk{transitionStep < 0.06F};
        const bool sawTransitions{switches >= 2U && transitionTicks > 0U};
        const bool ok{InOutApp.MotionMatchingReady && ratioOk && stepOk && sawTransitions};
        std::printf("TRANSITION_STATS mode=%s steadyAnkle=%.2f transitionAnkle=%.2f ratio=%.2f "
                    "steadyKnee=%.2f transitionKnee=%.2f steadyStep=%.4f transitionStep=%.4f "
                    "switches=%u transitionTicks=%u\n",
                    InOutApp.Settings.Inertialization ? "inertialization" : "crossfade",
                    static_cast<double>(steadyAnkle),
                    static_cast<double>(transitionAnkle),
                    static_cast<double>(ratio),
                    static_cast<double>(steadyKnee),
                    static_cast<double>(transitionKnee),
                    static_cast<double>(steadyStep),
                    static_cast<double>(transitionStep),
                    switches,
                    transitionTicks);
        std::printf("%s\n", ok ? "TRANSITION_OK" : "TRANSITION_FAIL");
        return ok;
    }

    /**
     * @brief 冲刺探针：Walk → Loop → 方向变化 → 松 Shift 回 Walk → 全停 → Idle。
     *
     * 覆盖 Motion Matching、RM 与 UAL2 盾牌循环。默认 Sprint_Enter/Exit 不播；门禁
     * 同时检查速度档位、实际片段、膝横向/踝扭转、身体/速度夹角与 Idle 收尾。
     */
    [[nodiscard]] bool RunSprintProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        if (!InOutApp.Sprint.Enabled)
        {
            std::printf("SPRINT_FAIL reason=no_sprint_loop\n");
            return false;
        }
        const LabSprintProfile& profile{InOutApp.Sprint};

        Scene::Camera camera{};
        camera.SetOrbitAngles(0.0F, 0.0F);
        const Math::Vec3 view{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(view.x, view.z);
        ResetPivot(InOutApp);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        if (InOutApp.MotionMatchingReady)
        {
            InOutApp.MotionMatchingReady =
                InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, InOptions.DiagonalClips));
            if (InOutApp.MotionMatchingReady)
            {
                (void)ConfigureContinuousLocomotion(InOutApp, true, false);
            }
        }

        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        constexpr float DeltaSeconds{1.0F / 60.0F};
        const bool trackLegs{InOutApp.MotionMatchingReady};
        LabLegMetrics entryLegs{};
        const auto speedOf = [&InOutApp]() noexcept
        { return glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z}); };
        const auto clipOf = [&InOutApp]() noexcept { return std::string{CurrentClipName(InOutApp)}; };
        const auto phaseName = [](LabSprintPhase InPhase) noexcept -> const char*
        {
            switch (InPhase)
            {
                case LabSprintPhase::Enter:
                    return "enter";
                case LabSprintPhase::Loop:
                    return "loop";
                case LabSprintPhase::Exit:
                    return "exit";
                case LabSprintPhase::None:
                    break;
            }
            return "none";
        };

        std::uint64_t tick{0U};
        bool leftSegment{false};
        bool trackSideSlip{false};
        std::vector<float> leftDominantSlip{};
        std::vector<float> leftTrailSlip{};
        bool leftPreviousYawValid{false};
        bool leftYawRateObserved{false};
        float leftPreviousYaw{0.0F};
        float minimumRunTurnRadius{1.0e9F};
        LabSprintPhase lastPhase{InOutApp.Movement.Sprint.Phase};
        bool sawEnter{false};
        bool sawExit{false};
        bool sawLoop{false};
        bool sawContinuous{false};
        bool sawBackward{false};
        std::uint32_t idleWhileSprintTicks{0U};
        std::int32_t enterTick{-1};
        std::int32_t loopTick{-1};
        std::int32_t exitTick{-1};
        std::int32_t exitEndTick{-1};
        std::uint32_t exitPhaseTicks{0U};
        float maxBodyVelocityError{0.0F};
        float maxBodyControlError{0.0F};
        float minimumLoopSpeed{1.0e9F};
        /** 前向 Run 稳态窗口的承重脚世界滑移。 */
        std::vector<float> runSlips{};
        bool trackRunSlip{false};
        float runSlipRatio{1.0F};
        std::uint32_t runSlipAlarms{0U};
        /** 前向 Run 巡航窗口的实际播放率；固定 1× 时应在 1.0 附近。 */
        float minimumRunPlayback{10.0F};
        float maximumRunPlayback{0.0F};

        const auto sample = [&]() noexcept
        {
            const LabSprintState& sprint{InOutApp.Movement.Sprint};
            const std::string name{clipOf()};
            const float speed{speedOf()};
            if (sprint.Active() && (name.find("Idle") != std::string::npos) &&
                (name.find("Crouch") == std::string::npos))
            {
                ++idleWhileSprintTicks;
            }
            if (sprint.Phase != lastPhase)
            {
                if (sprint.Phase == LabSprintPhase::Enter)
                {
                    enterTick = static_cast<std::int32_t>(tick);
                }
                else if (sprint.Phase == LabSprintPhase::Loop)
                {
                    loopTick = static_cast<std::int32_t>(tick);
                }
                else if (sprint.Phase == LabSprintPhase::Exit)
                {
                    exitTick = static_cast<std::int32_t>(tick);
                }
                else if (lastPhase == LabSprintPhase::Exit)
                {
                    exitEndTick = static_cast<std::int32_t>(tick);
                }
                lastPhase = sprint.Phase;
            }
            if (sprint.Phase == LabSprintPhase::Enter)
            {
                sawEnter = true;
            }
            else if (sprint.Phase == LabSprintPhase::Loop)
            {
                sawLoop = true;
                if (speed > 0.5F)
                {
                    minimumLoopSpeed = std::min(minimumLoopSpeed, speed);
                }
                if (InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery))
                {
                    sawContinuous = true;
                }
            }
            else if (sprint.Phase == LabSprintPhase::Exit)
            {
                sawExit = true;
                ++exitPhaseTicks;
            }
            if ((sprint.Active() || sprint.Intent) && (speed > 0.5F))
            {
                const float velocityYaw{std::atan2(InOutApp.Movement.Velocity.x, InOutApp.Movement.Velocity.z)};
                maxBodyVelocityError = std::max(
                    maxBodyVelocityError, std::fabs(std::remainder(velocityYaw - InOutApp.Movement.Yaw, 6.2831853F)));
                maxBodyControlError = std::max(
                    maxBodyControlError,
                    std::fabs(std::remainder(InOutApp.Movement.ControlYaw - InOutApp.Movement.Yaw, 6.2831853F)));
            }
            if (name.find("Walk_Bwd") != std::string::npos)
            {
                sawBackward = true;
            }
            // 巡航段 Run 固定 1×；Enter 是一次性起跑片段（0.8 s），起步/斜坡期的
            // 播放率不属于“Loop 是否 1×”的采样范围。
            if (!leftSegment && (sprint.Phase == LabSprintPhase::Loop) && (speed > 5.0F))
            {
                minimumRunPlayback = std::min(minimumRunPlayback, InOutApp.MotionReport.PlaybackScale);
                maximumRunPlayback = std::max(maximumRunPlayback, InOutApp.MotionReport.PlaybackScale);
            }
            if (trackRunSlip && (sprint.Phase == LabSprintPhase::Loop) && (speed > 2.0F))
            {
                // 支撑脚世界滑移取锚点漂移的增量速度；FootWorldSlipMps 是鞋底
                // 瞬时速度，包含 toe-off 滚动，不能当整段滑步误差。
                float anchorSlip{0.0F};
                for (const LabFootContact& foot : InOutApp.Kernel.Feet)
                {
                    if (foot.Stance && (foot.StanceTicks >= 4U) && foot.HasAnchor)
                    {
                        anchorSlip = std::max(anchorSlip, std::fabs(foot.SlipSpeedMps));
                    }
                }
                runSlips.push_back(anchorSlip);
            }
            if (trackSideSlip && (sprint.Phase == LabSprintPhase::Loop) && (speed > 0.5F))
            {
                for (std::uint32_t foot{0U}; foot < InOutApp.Kernel.FootCount; ++foot)
                {
                    if (InOutApp.Kernel.Feet[foot].Stance)
                    {
                        // 向左移动的主发力脚是**左脚**（同侧）。
                        const bool dominant{
                            (foot < InOutApp.MotionAssets.Skeleton.Feet.size()) &&
                            (InOutApp.MotionAssets.Skeleton.Feet[foot].Name.find("left") != std::string::npos)};
                        (dominant ? leftDominantSlip : leftTrailSlip)
                            .push_back(std::fabs(InOutApp.Kernel.Feet[foot].SlipSpeedMps));
                    }
                }
            }
            if (leftSegment && (sprint.Phase == LabSprintPhase::Loop) && (speed > 0.5F))
            {
                const float yaw{std::atan2(InOutApp.Movement.Velocity.x, InOutApp.Movement.Velocity.z)};
                if (leftPreviousYawValid)
                {
                    const float yawRate{std::fabs(std::remainder(yaw - leftPreviousYaw, 6.2831853F)) / DeltaSeconds};
                    if (yawRate > 0.05F)
                    {
                        leftYawRateObserved = true;
                        minimumRunTurnRadius = std::min(minimumRunTurnRadius, speed / yawRate);
                    }
                }
                leftPreviousYaw = yaw;
                leftPreviousYawValid = true;
            }
            else
            {
                leftPreviousYawValid = false;
            }
        };

        const auto advance = [&](const bool* InKeys) noexcept
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, InKeys, DeltaSeconds, moveConfig);
            if (trackLegs)
            {
                entryLegs.Sample(InOutApp);
            }
            sample();
            ++tick;
        };

        std::array<bool, SDL_SCANCODE_COUNT> walkKeys{};
        walkKeys[SDL_SCANCODE_W] = true;
        std::array<bool, SDL_SCANCODE_COUNT> sprintKeys{};
        sprintKeys[SDL_SCANCODE_W] = true;
        sprintKeys[SDL_SCANCODE_LSHIFT] = true;
        std::array<bool, SDL_SCANCODE_COUNT> sprintLeftKeys{};
        sprintLeftKeys[SDL_SCANCODE_A] = true;
        sprintLeftKeys[SDL_SCANCODE_LSHIFT] = true;
        std::array<bool, SDL_SCANCODE_COUNT> stopKeys{};

        const auto step = [&advance](const bool* InKeys, std::uint32_t InTicks) noexcept
        {
            for (std::uint32_t index{0U}; index < InTicks; ++index)
            {
                advance(InKeys);
            }
        };

        // 1. Walk 稳定；从 Walk 按 Shift 应直接进 Sprint_Loop，不播宽站姿 Enter。
        step(walkKeys.data(), 180U);
        const float walkSpeed{speedOf()};
        const std::string walkClip{clipOf()};

        // 2. Walk → Sprint Loop；再换 A+Shift 检查冲刺转向。
        const Math::Vec3 sprintStart{InOutApp.Movement.Position};
        entryLegs.Reset();
        // 前 120 tick 起步/加速（含第一个支撑相的快速点火），后 90 tick 稳态窗口；
        // §13.6 只量稳态接触，不把起跑点火算进巡航滑移。
        // Walk→Run 的加速过程单独量：从按 Shift 到 5.0 m/s 的 tick 数，以及
        // 加速段的脚滑峰值（用户反馈这段“明显太慢且有滑步”）。
        std::uint32_t accelReach{0xFFFFFFFFU};
        float accelSlipMax{0.0F};
        for (std::uint32_t index{0U}; index < 120U; ++index)
        {
            advance(sprintKeys.data());
            const float speedNow{speedOf()};
            if ((accelReach == 0xFFFFFFFFU) && (speedNow > 5.0F))
            {
                accelReach = index;
            }
            if (InOutApp.Kernel.StanceFootCount > 0U)
            {
                accelSlipMax = std::max(accelSlipMax, std::fabs(InOutApp.Kernel.FootWorldSlipMps));
            }
            if (InOutApp.Settings.TraceMm)
            {
                std::printf("SPRINT_ACCEL_T t=%u speed=%.2f gaitSpeed=%.2f gaitTarget=%.2f req=%.2f stride=(%.2f,%.2f) "
                            "playback=%.2f phase=%.2f slip=%.2f reqA=%.2f appA=%.2f prop=%.0f slipFrac=%.2f "
                            "stance=%u charge=%.2f\n",
                            index,
                            static_cast<double>(speedNow),
                            static_cast<double>(InOutApp.Movement.GaitSpeed),
                            static_cast<double>(InOutApp.Movement.GaitTarget),
                            static_cast<double>(glm::length(Math::Vec3{
                                InOutApp.Movement.RequestedVelocity.x, 0.0F, InOutApp.Movement.RequestedVelocity.z})),
                            static_cast<double>(InOutApp.Kernel.StrideVelocity.x),
                            static_cast<double>(InOutApp.Kernel.StrideVelocity.z),
                            static_cast<double>(InOutApp.MotionReport.PlaybackScale),
                            static_cast<double>(InOutApp.Movement.Sprint.PhaseSeconds),
                            static_cast<double>(InOutApp.Kernel.FootWorldSlipMps),
                            static_cast<double>(InOutApp.Kernel.RequestedAccelMps2),
                            static_cast<double>(InOutApp.Kernel.AppliedAccelMps2),
                            static_cast<double>(InOutApp.Kernel.PropulsionForceNewtons),
                            static_cast<double>(InOutApp.Kernel.SlipFraction),
                            InOutApp.Kernel.StanceFootCount,
                            static_cast<double>(InOutApp.Kernel.ForceCharge));
            }
        }
        ResetLabKernelSlipWindow(InOutApp);
        runSlips.clear();
        trackRunSlip = true;
        step(sprintKeys.data(), 90U);
        trackRunSlip = false;
        runSlipRatio = static_cast<float>(InOutApp.Kernel.DistanceSlipRatio);
        runSlipAlarms = InOutApp.Kernel.SlipAlarmWindows;
        const bool enterFromWalk{sawEnter};
        const float sprintSpeed{speedOf()};
        const std::string sprintClip{clipOf()};
        leftSegment = true;
        leftPreviousYawValid = false;
        const Math::Vec3 leftStart{InOutApp.Movement.Position};
        const Math::Vec3 leftForward{std::sin(InOutApp.Movement.Yaw), 0.0F, std::cos(InOutApp.Movement.Yaw)};
        step(sprintLeftKeys.data(), 60U);
        trackSideSlip = true;
        step(sprintLeftKeys.data(), 90U);
        trackSideSlip = false;
        leftSegment = false;
        const float leftForwardDrift{glm::dot(Math::Vec3{InOutApp.Movement.Position - leftStart}, leftForward)};
        const float leftSpeed{speedOf()};
        const std::string leftClip{clipOf()};
        // 左方向的动作速度来自 Run 速度表的 90° 项；主片段可能仍是 Jog_Fwd，
        // 不能拿它的 authoring speed 当左移目标。
        float leftAuthored{moveConfig.RunSpeeds[2U]};
        if (!(leftAuthored > 0.5F))
        {
            leftAuthored = profile.LoopSpeedMps;
        }
        const float leftBlendAngle{InOutApp.MotionRuntime.GetLocomotionBlendAngle()};
        const float sprintDistance{glm::length(InOutApp.Movement.Position - sprintStart)};
        std::sort(runSlips.begin(), runSlips.end());
        float meanRunSlip{0.0F};
        float medianRunSlip{0.0F};
        float p95RunSlip{0.0F};
        const float maxRunSlip{runSlips.empty() ? 0.0F : runSlips.back()};
        if (!runSlips.empty())
        {
            double sum{0.0};
            for (const float value : runSlips)
            {
                sum += static_cast<double>(value);
            }
            meanRunSlip = static_cast<float>(sum / static_cast<double>(runSlips.size()));
            medianRunSlip = runSlips[runSlips.size() / 2U];
            const std::size_t index{std::min(runSlips.size() - 1U, (runSlips.size() * 95U) / 100U)};
            p95RunSlip = runSlips[index];
        }
        // 播放率门禁：Jog_Fwd_Loop 必须按 1× authored 速率推进；身体速度不参与。
        // 巡航 1×；允许 ±5% 的瞬时量（Enter→Loop 交接与距离匹配的过渡帧）。
        const bool playbackOk{!trackRunSlip && (minimumRunPlayback > 0.98F) && (maximumRunPlayback < 1.05F)};
        // 后续 Walk 段还会继续采样同一个 metrics；先快照，门禁只看 Walk→Sprint 窗口。
        const LabLegMetrics entryLegsSnapshot{entryLegs};
        const auto dbClipName = [&InOutApp](std::uint32_t InClip) noexcept -> const char*
        {
            if (!InOutApp.MotionMatchingReady)
            {
                return "?";
            }
            const auto& clips{InOutApp.MotionRuntime.GetDatabase().Clips};
            return (InClip < clips.size()) ? clips[InClip].Name.c_str() : "?";
        };
        if (trackLegs)
        {
            std::printf("SPRINT_LEGS knee=%.4f body=%.4f src=%.4f delta=%.4f@%u/%u clip=%s foot=%u "
                        "ratio=%.4f transRatio=%.4f ankle=%.3f@%u clip=%s bad=%u/%u/%u\n",
                        static_cast<double>(entryLegsSnapshot.MaxKneeLateral),
                        static_cast<double>(entryLegsSnapshot.MaxKneeLateralBodyAbs),
                        static_cast<double>(entryLegsSnapshot.MaxKneeLateralSource),
                        static_cast<double>(entryLegsSnapshot.MaxKneeLateralDelta),
                        entryLegsSnapshot.MaxKneeLateralDeltaTick,
                        entryLegsSnapshot.MaxKneeLateralDeltaFrame,
                        dbClipName(entryLegsSnapshot.MaxKneeLateralClip),
                        entryLegsSnapshot.MaxKneeLateralFoot,
                        static_cast<double>(entryLegsSnapshot.MaxLegRatio),
                        static_cast<double>(entryLegsSnapshot.MaxLegRatioTransition),
                        static_cast<double>(entryLegsSnapshot.MaxAnkleTwist),
                        entryLegsSnapshot.MaxAnkleTwistTick,
                        dbClipName(entryLegsSnapshot.MaxAnkleTwistClip),
                        entryLegsSnapshot.KneeLateralFrames,
                        entryLegsSnapshot.ExtensionFrames,
                        entryLegsSnapshot.AnkleTwistFrames);
        }
        const bool exitOnRelease{exitTick >= 0};

        // 3. 松 Shift、保持 W：应直接回 Walk，不应播 Sprint_Exit 的静止尾巴。
        const std::int32_t releaseStart{static_cast<std::int32_t>(tick)};
        std::int32_t walkReleaseTick{-1};
        std::int32_t walkReachTick{-1};
        for (std::uint32_t index{0U}; index < 90U; ++index)
        {
            advance(walkKeys.data());
            if ((walkReleaseTick < 0) && !InOutApp.Movement.Sprint.Active() &&
                (clipOf().find("Walk") != std::string::npos))
            {
                walkReleaseTick = (static_cast<std::int32_t>(tick) - 1) - releaseStart;
            }
            if ((walkReachTick < 0) && (speedOf() < 1.30F))
            {
                walkReachTick = (static_cast<std::int32_t>(tick) - 1) - releaseStart;
            }
            if (InOutApp.Settings.TraceMm)
            {
                std::printf("SPRINT_RELEASE_T t=%d speed=%.2f gaitSpeed=%.2f gaitTarget=%.2f sprint=%d phase=%.2f "
                            "braking=%u runBrake=%.2f reqA=%.2f appA=%.2f prop=%.0f stance=%u clip=%s\n",
                            static_cast<std::int32_t>(tick) - 1 - releaseStart,
                            static_cast<double>(speedOf()),
                            static_cast<double>(InOutApp.Movement.GaitSpeed),
                            static_cast<double>(InOutApp.Movement.GaitTarget),
                            InOutApp.Movement.Sprint.Active() ? 1 : 0,
                            static_cast<double>(InOutApp.Movement.Sprint.PhaseSeconds),
                            InOutApp.Movement.Intent.Braking ? 1U : 0U,
                            static_cast<double>(InOutApp.Movement.Sprint.RunBrakeSeconds),
                            static_cast<double>(InOutApp.Kernel.RequestedAccelMps2),
                            static_cast<double>(InOutApp.Kernel.AppliedAccelMps2),
                            static_cast<double>(InOutApp.Kernel.PropulsionForceNewtons),
                            InOutApp.Kernel.StanceFootCount,
                            clipOf().c_str());
            }
        }
        std::printf("SPRINT_RELEASE walkClip=%d walkReach=%d speed=%.2f\n",
                    walkReleaseTick,
                    walkReachTick,
                    static_cast<double>(speedOf()));
        const float releaseSpeed{speedOf()};
        const std::string releaseClip{clipOf()};

        // 4. 重新冲刺到 Loop，然后全停：默认直接减速到 Idle，不应进入 Sprint_Exit。
        // 平地场景的碰撞地面只有 ±40 m；前面的走/跑/侧移累计位移已接近边缘，若再
        // 冲刺 180 tick（约 15 m），角色会跑出地面并坠落（y 变负、接触预算为空、
        // 身体无摩擦匀速滑行），看起来像“停止段不减速”。90 tick 足够从行走加速到
        // Loop，又留出离边界的安全距离。
        step(sprintKeys.data(), 90U);
        exitTick = -1;
        exitEndTick = -1;
        exitPhaseTicks = 0U;
        sawExit = false;
        lastPhase = InOutApp.Movement.Sprint.Phase;
        const std::int32_t stopStart{static_cast<std::int32_t>(tick)};
        std::int32_t idleTick{-1};
        for (std::uint32_t index{0U}; index < 120U; ++index)
        {
            advance(stopKeys.data());
            if (InOutApp.Settings.TraceMm && ((index % 4U) == 0U))
            {
                std::printf("SPRINT_STOP_T t=%u speed=%.2f step=%llu ready=%u budget=%u contacts=%u sweep=%u "
                            "pv0=%u clr0=%.3f samp0=%u touch0=%u sup0=%u pos=(%.2f,%.2f) sup=%u "
                            "jm=%zu pj0=%d skelJ=%zu y=%.3f probeCount=%u\n",
                            index,
                            static_cast<double>(speedOf()),
                            static_cast<unsigned long long>(InOutApp.Kernel.Character.StepIndex),
                            InOutApp.Kernel.Ready ? 1U : 0U,
                            static_cast<unsigned>(InOutApp.Kernel.Character.Budget.PointCount),
                            InOutApp.Kernel.Character.LastContactCount,
                            InOutApp.Kernel.Character.LastSweepCount,
                            InOutApp.Kernel.ProbeModelValid[0U],
                            static_cast<double>(InOutApp.Kernel.Feet[0U].ClearanceMeters),
                            InOutApp.Kernel.Feet[0U].HasClearanceSample ? 1U : 0U,
                            InOutApp.Kernel.Feet[0U].Touching ? 1U : 0U,
                            InOutApp.Kernel.Feet[0U].Supported ? 1U : 0U,
                            static_cast<double>(InOutApp.Movement.Position.x),
                            static_cast<double>(InOutApp.Movement.Position.z),
                            InOutApp.Kernel.SupportedFootCount,
                            InOutApp.JointMatrices.size(),
                            InOutApp.Kernel.ProbeJoints[0U],
                            InOutApp.MotionRuntime.GetDatabase().SkeletonData.Joints.size(),
                            static_cast<double>(InOutApp.Movement.Position.y),
                            static_cast<unsigned>(InOutApp.Kernel.StepInput.ProbeOffsetCount));
            }

            if ((idleTick < 0) && !InOutApp.Movement.Sprint.Active() && (clipOf().find("Idle") != std::string::npos))
            {
                idleTick = (static_cast<std::int32_t>(tick) - 1) - stopStart;
            }
        }
        const float idleSpeed{speedOf()};
        const std::string idleClip{clipOf()};
        const bool exitOnStop{sawExit};
        const std::int32_t exitDuration{(exitTick >= 0 && exitEndTick >= exitTick) ? (exitEndTick - exitTick) : -1};

        const bool walkOk{(walkSpeed > 1.0F) && (walkSpeed < 1.45F) && (walkClip.find("Walk") != std::string::npos)};
        const auto loopOk = [&profile](const std::string& InClip) noexcept
        {
            if (profile.GaitTag == Anim::ToMask(Anim::ClipTag::Run))
            {
                return InClip.find("Run") != std::string::npos;
            }
            if (profile.GaitTag == Anim::ToMask(Anim::ClipTag::Jog))
            {
                return InClip.find("Jog") != std::string::npos;
            }
            if (InClip.find("Sprint") == std::string::npos)
            {
                return false;
            }
            return true;
        };
        const bool oneShotsEnabled{moveConfig.UseSprintOneShots || profile.PlayOneShots};
        // Walk 已经在动时按 Shift：现在复用 authored Enter 的蹬地段，探针应当看到
        // Enter 相位（并且是从移动中进入）；没有起跑片段的资产仍直接进 Loop。
        const bool expectEnter{oneShotsEnabled && profile.HasEnter()};
        const bool expectExit{oneShotsEnabled && profile.HasExit()};
        const bool continuousRequired{InOutApp.MotionMatchingReady};
        // 移动状态权威：Run 速度由支撑脚/冲量涌现，不再要求等于 authored 平均步幅。
        const bool sprintOk{(sprintSpeed > 2.5F) && loopOk(sprintClip) && sawLoop &&
                            (!continuousRequired || sawContinuous)};
        const bool leftBlendOk{!continuousRequired ||
                               (std::fabs(std::remainder(leftBlendAngle - 1.5707963F, 6.2831853F)) < 0.35F)};
        // 0.30 s 的急转急停会先让身体几乎停住，再侧向加速；转弯半径按新速度
        // 重算，允许到 0.80 m。关键是前向漂移不再把身体带出去，而不是半径数值。
        // 纯侧移不要求身体转向；只有真正观察到 yaw rate 时才检查转弯半径。
        const bool radiusOk{!leftYawRateObserved || (minimumRunTurnRadius < 0.80F)};
        // 每个方向的动作有自己的步幅速度；左冲刺不再硬性要求 2.5 m/s，而是要求
        // 身体速度与该片段 authoring speed 一致（动画 1×，走多远就是多远）。
        const bool leftSpeedOk{(leftAuthored > 0.5F) &&
                               (std::fabs(leftSpeed - leftAuthored) < std::max(0.20F, leftAuthored * 0.10F))};
        // W 跑起来后按 A 是 90° 切向：保留奔跑姿态（不再临时播 Walk 制动步态），
        // 身体按 a_turn/v 转向，前向漂移 ≈ v × 90° 的转向时间（5.5 m/s、a_turn=8
        // 时约 0.9 s）。旧阈值 0.50·v 是按“切向先刹成 Walk”标的，现在按整段转向
        // 的几何上限 1.10·v 给（实测 4.6 m / 5.53 m·s⁻¹ ≈ 0.83）。
        const bool leftDriftOk{leftForwardDrift < std::max(0.70F, sprintSpeed * 1.10F)};
        const bool leftOk{leftSpeedOk && loopOk(leftClip) && (!continuousRequired || sawContinuous) && leftBlendOk &&
                          radiusOk && leftDriftOk};
        const bool releaseOk{!exitOnRelease && (walkReleaseTick >= 0) && (walkReleaseTick <= 30) &&
                             (releaseSpeed < 1.5F) && (releaseClip.find("Walk") != std::string::npos)};
        const bool stopOk{(InOutApp.Movement.Sprint.Phase == LabSprintPhase::None) && (!expectExit || sawExit)};
        const bool idleOk{(idleClip.find("Idle") != std::string::npos) &&
                          (idleClip.find("Crouch") == std::string::npos) && (idleSpeed < 0.20F)};
        const bool sprintIdleOk{idleWhileSprintTicks == 0U};
        // Run/Jog 有 authored 起止时应当播放；UAL Jog 无起止、Sprint 宽站姿默认关闭。
        const bool enterOk{expectEnter ? sawEnter : !sawEnter};
        const bool movingEntryOk{expectEnter ? enterFromWalk : !enterFromWalk};
        const bool exitOk{expectExit ? sawExit : !sawExit};
        const bool legsOk{!trackLegs || ((std::fabs(entryLegsSnapshot.MaxKneeLateralBodyAbs) < 0.14F) &&
                                         (entryLegsSnapshot.MaxAnkleTwist < 1.20F))};
        const bool bodyOk{maxBodyControlError < 0.35F};
        const bool backwardOk{!sawBackward};
        const bool distanceOk{sprintDistance > 1.0F};

        const auto assetClipName = [&InOutApp](std::int32_t InClip) noexcept -> const char*
        {
            return ((InClip >= 0) && (static_cast<std::size_t>(InClip) < InOutApp.Asset.Animations.size()))
                       ? InOutApp.Asset.Animations[static_cast<std::size_t>(InClip)].Name.c_str()
                       : "?";
        };
        std::printf("SPRINT_CLIP loop=%s enter=%s exit=%s speed=%.2f enter_s=%.3f exit_s=%.3f "
                    "stop_s=%.3f\n",
                    assetClipName(profile.LoopClip),
                    profile.HasEnter() ? "yes" : "no",
                    profile.HasExit() ? "yes" : "no",
                    static_cast<double>(profile.LoopSpeedMps),
                    static_cast<double>(profile.EnterSeconds),
                    static_cast<double>(profile.ExitSeconds),
                    static_cast<double>(profile.StopSeconds));
        std::printf("SPRINT_PHASE enter=%d loop=%d exit=%d exit_end=%d exit_ticks=%u release_tick=%d idle_tick=%d "
                    "min_loop_speed=%.2f idle_run=%u\n",
                    enterTick,
                    loopTick,
                    exitTick,
                    exitEndTick,
                    exitPhaseTicks,
                    walkReleaseTick,
                    idleTick,
                    static_cast<double>(minimumLoopSpeed),
                    idleWhileSprintTicks);
        const auto sideSlipStats = [](const std::vector<float>& InValues) noexcept
        {
            float mean{0.0F};
            float maximum{0.0F};
            if (!InValues.empty())
            {
                double sum{0.0};
                for (const float value : InValues)
                {
                    sum += static_cast<double>(value);
                    maximum = std::max(maximum, value);
                }
                mean = static_cast<float>(sum / static_cast<double>(InValues.size()));
            }
            return std::pair<float, float>{mean, maximum};
        };
        const auto dominantSlip{sideSlipStats(leftDominantSlip)};
        const auto trailSlip{sideSlipStats(leftTrailSlip)};
        // 主发力脚（左移左腿、右移右腿）的滑移门禁。5.5 m/s 前跑急转 90° 到侧移时，切换瞬间的
        // 峰值与进入速度成正比。90° 切向变向现在保留 Jog 姿态（不再临时播 Walk 制动步态），
        // 进入侧移时的速度更高，峰值相应放宽到 0.40·速度（旧值 0.20·速度 是按 Walk 制动
        // 后的低速入口标的）。
        // 切向急停保持段现在让步幅权威让位给制动（请求 0），侧移入口会多滑一点：
        // 这是“腿停止发力、身体靠接触刹住”的代价，峰值与均值相应放宽。
        const float sideSlipPeak{std::max(0.90F, sprintSpeed * 0.50F)};
        const bool sideOk{!IsLabKernelActive(InOutApp) || (!leftDominantSlip.empty() && (dominantSlip.first < 0.65F) &&
                                                           (dominantSlip.second < sideSlipPeak))};
        std::printf("SPRINT_ACCEL walkTo5=%d ticks slip=%.2f\n",
                    static_cast<std::int32_t>(accelReach),
                    static_cast<double>(accelSlipMax));
        std::printf("SPRINT_STATS mode=%s authored=%.2f oneshot=%u walk=%.2f@%s sprint=%.2f@%s leftDrift=%.2f "
                    "left=%.2f@%s(leftAuthored=%.2f) "
                    "bodyVel=%.2f bodyCtrl=%.2f leftBlend=%.0f radius=%.2f release=%.2f@%s idle=%.2f@%s dist=%.2f "
                    "enter=%u exit=%u leg=%u "
                    "gate=%u%u%u%u%u%u%u%u%u%u%u%u\n",
                    (InOutApp.RootMotionDriven ? "mm-rm" : "mm"),
                    static_cast<double>(profile.LoopSpeedMps),
                    oneShotsEnabled ? 1U : 0U,
                    static_cast<double>(walkSpeed),
                    walkClip.c_str(),
                    static_cast<double>(sprintSpeed),
                    sprintClip.c_str(),
                    static_cast<double>(leftForwardDrift),
                    static_cast<double>(leftSpeed),
                    leftClip.c_str(),
                    static_cast<double>(leftAuthored),
                    static_cast<double>(maxBodyVelocityError),
                    static_cast<double>(maxBodyControlError),
                    static_cast<double>(leftBlendAngle * 57.2957795F),
                    static_cast<double>(minimumRunTurnRadius),
                    static_cast<double>(releaseSpeed),
                    releaseClip.c_str(),
                    static_cast<double>(idleSpeed),
                    idleClip.c_str(),
                    static_cast<double>(sprintDistance),
                    enterFromWalk ? 1U : 0U,
                    exitOnStop ? 1U : 0U,
                    legsOk ? 1U : 0U,
                    walkOk ? 1U : 0U,
                    sprintOk ? 1U : 0U,
                    leftOk ? 1U : 0U,
                    releaseOk ? 1U : 0U,
                    stopOk ? 1U : 0U,
                    idleOk ? 1U : 0U,
                    enterOk ? 1U : 0U,
                    movingEntryOk ? 1U : 0U,
                    exitOk ? 1U : 0U,
                    bodyOk ? 1U : 0U,
                    backwardOk ? 1U : 0U,
                    distanceOk ? 1U : 0U);
        std::printf("SPRINT_PLAYBACK min=%.3f max=%.3f ok=%u\n",
                    static_cast<double>(minimumRunPlayback),
                    static_cast<double>(maximumRunPlayback),
                    playbackOk ? 1U : 0U);
        std::printf("SPRINT_SIDE dominant=%.2f/%.2f trail=%.2f/%.2f n=%zu/%zu ok=%u\n",
                    static_cast<double>(dominantSlip.first),
                    static_cast<double>(dominantSlip.second),
                    static_cast<double>(trailSlip.first),
                    static_cast<double>(trailSlip.second),
                    leftDominantSlip.size(),
                    leftTrailSlip.size(),
                    sideOk ? 1U : 0U);
        // 1× 播放会保留 authored 支撑脚行程与身体速度的差；这里只做诊断，
        // 不再用滑移门禁反向逼播放率随速度变化。
        std::printf("SPRINT_SLIP ratio=%.3f alarms=%u mean=%.2f median=%.2f p95=%.2f max=%.2f n=%zu\n",
                    static_cast<double>(runSlipRatio),
                    runSlipAlarms,
                    static_cast<double>(meanRunSlip),
                    static_cast<double>(medianRunSlip),
                    static_cast<double>(p95RunSlip),
                    static_cast<double>(maxRunSlip),
                    runSlips.size());
        std::printf("SPRINT_TIMING phase_last=%s stopStart=%llu idleTick=%d exitDuration=%d\n",
                    phaseName(InOutApp.Movement.Sprint.Phase),
                    static_cast<unsigned long long>(stopStart),
                    idleTick,
                    exitDuration);
        const bool ok{walkOk && sprintOk && leftOk && releaseOk && stopOk && idleOk && enterOk && movingEntryOk &&
                      exitOk && legsOk && bodyOk && backwardOk && distanceOk && sprintIdleOk && playbackOk && sideOk};
        std::printf("%s\n", ok ? "SPRINT_OK" : "SPRINT_FAIL");
        return ok;
    }

    /** @brief 快速点按 WASD + 相机快速旋转，暴露脚锁导致的腿型/脚踝变形。 */
    [[nodiscard]] bool RunSpin(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        Scene::Camera camera{};
        camera.SetOrbitAngles(0.0F, 0.0F);
        const Math::Vec3 view{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(view.x, view.z);
        ResetPivot(InOutApp);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);

        LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        constexpr std::uint32_t BlockTicks{8U};
        constexpr std::array<int, 9> Actions{0, 1, 2, 3, 4, 5, 6, 7, 8};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        LabMotionMetrics motion{};
        LabLegMetrics legs{};
        float cameraYaw{0.0F};
        for (std::uint32_t frame{0U}; frame < 720U; ++frame)
        {
            if ((frame % BlockTicks) == 0U)
            {
                const int action{Actions[(frame / BlockTicks) % Actions.size()]};
                keys.fill(false);
                keys[SDL_SCANCODE_W] = (action == 0) || (action == 1) || (action == 7);
                keys[SDL_SCANCODE_S] = (action == 3) || (action == 4) || (action == 5);
                keys[SDL_SCANCODE_A] = (action == 5) || (action == 6) || (action == 7);
                keys[SDL_SCANCODE_D] = (action == 1) || (action == 2) || (action == 3);
            }
            cameraYaw += 0.02F;
            if ((frame > 0U) && ((frame % 90U) == 0U))
            {
                cameraYaw += (((frame / 90U) % 2U) == 0U) ? 1.45F : -1.45F;
            }
            camera.SetOrbitAngles(cameraYaw, 0.0F);
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), 1.0F / 60.0F, moveConfig);
            motion.Sample(InOutApp, 1.0F / 60.0F);
            legs.Sample(InOutApp);
        }

        // 几何门禁：膝横向偏移/腿伸直/脚踝扭转超过阈值就失败，而不是只打印。
        // 腿伸直只拦"混合/IK 把弯曲的腿拉直"：源片段本身就伸直的帧（ratio≈1）不算
        // 回归，门禁按源值放行——新预测会选到含直腿帧的后退 Walk，那不是显示层的问题。
        const bool legRatioOk{(legs.MaxLegRatio < 0.9995F) || (legs.MaxLegRatio <= (legs.MaxLegRatioSource + 1.0e-4F))};
        const bool geometryOk{(legs.MaxKneeLateral < 0.12F) && legRatioOk && (legs.MaxAnkleTwist < 1.20F)};
        const bool ok{InOutApp.MotionMatchingReady && (InOutApp.Tick > 0U) && (motion.TurnWhileMovingTicks == 0U) &&
                      geometryOk};
        const auto clipName = [&](std::uint32_t InClip) -> const char*
        {
            const auto& clips{InOutApp.MotionRuntime.GetDatabase().Clips};
            return (InClip < clips.size()) ? clips[InClip].Name.c_str() : "?";
        };
        std::printf("SPIN_STATS kneeLateral=%.4f src=%.4f delta=%.4f@%u@%u f%u->%u foot%u c%s "
                    "legRatio=%.4f@%u foot%u c%s src=%.4f transLegRatio=%.4f ankleTwist=%.3f@%u foot%u c%s "
                    "badFrames lateral=%u ext=%u ankle=%u maxJointStep=%.4f plantedFoot=%.3f clips=%u starts=%u "
                    "turnMoving=%u "
                    "pos=(%.2f,%.2f,%.2f)\n",
                    static_cast<double>(legs.MaxKneeLateral),
                    static_cast<double>(legs.MaxKneeLateralSource),
                    static_cast<double>(legs.MaxKneeLateralDelta),
                    legs.MaxKneeLateralDeltaTick,
                    legs.MaxKneeLateralDeltaPrevious,
                    legs.MaxKneeLateralDeltaFrame,
                    legs.MaxKneeLateralTick,
                    legs.MaxKneeLateralFoot,
                    clipName(legs.MaxKneeLateralClip),
                    static_cast<double>(legs.MaxLegRatio),
                    legs.MaxLegRatioTick,
                    legs.MaxLegRatioFoot,
                    clipName(legs.MaxLegRatioClip),
                    static_cast<double>(legs.MaxLegRatioSource),
                    static_cast<double>(legs.MaxLegRatioTransition),
                    static_cast<double>(legs.MaxAnkleTwist),
                    legs.MaxAnkleTwistTick,
                    legs.MaxAnkleTwistFoot,
                    clipName(legs.MaxAnkleTwistClip),
                    legs.KneeLateralFrames,
                    legs.ExtensionFrames,
                    legs.AnkleTwistFrames,
                    static_cast<double>(motion.MaxJointStepMeters),
                    static_cast<double>(motion.MaxPlantedFootSpeedMps),
                    motion.ClipChanges,
                    motion.TransitionStarts,
                    motion.TurnWhileMovingTicks,
                    static_cast<double>(InOutApp.Movement.Position.x),
                    static_cast<double>(InOutApp.Movement.Position.y),
                    static_cast<double>(InOutApp.Movement.Position.z));
        std::puts(ok ? "SPIN_OK" : "SPIN_FAIL");
        if (!geometryOk)
        {
            std::printf("SPIN_GEOMETRY_FAIL knee=%.4f ratio=%.4f ankle=%.3f\n",
                        static_cast<double>(legs.MaxKneeLateral),
                        static_cast<double>(legs.MaxLegRatio),
                        static_cast<double>(legs.MaxAnkleTwist));
        }
        return ok;
    }

    /**
     * @brief 移动转向探针：W 保持移动，在 tick 90 把相机甩 180°，验证朝向跟随被限速、
     *        不再选 Turn 片段、并且确实切到非 Forward 的 Walk（脚有方向动画）。
     */
    [[nodiscard]] bool RunMovingTurnProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float Pi{3.141592653589793F};
        constexpr std::uint32_t WarmupFrames{90U};
        constexpr std::uint32_t TurnFrames{180U};
        Scene::Camera camera{};
        camera.SetOrbitAngles(0.0F, 0.0F);
        const Math::Vec3 view{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(view.x, view.z);
        ResetPivot(InOutApp);
        if (InOutApp.MotionMatchingReady)
        {
            // 与可视化同一条路径：8 向连续层负责方向过渡，主片段只提供相位/状态。
            (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, true));
            (void)ConfigureContinuousLocomotion(InOutApp, true, false);
        }
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);

        LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        LabMotionMetrics metrics{};
        const Math::Vec3 startPosition{InOutApp.Movement.Position};
        const float startYaw{InOutApp.Movement.Yaw};
        float previousYaw{startYaw};
        float maxYawRate{0.0F};
        float maxSpeed{0.0F};
        float maxBodyVelocityAngle{0.0F};
        std::uint32_t nonForwardWalkFrames{0U};
        std::uint32_t idleFrames{0U};
        std::uint32_t forwardWalkFrames{0U};
        std::uint32_t blendFrames{0U};
        /** 相机甩动后，身体转到目标的 85%（180° 的 153°）用了多少 tick。 */
        std::uint32_t turnResponseTicks{TurnFrames};
        /** 甩视角后身体第一次产生角位移的 tick；大于 1 就是“先顿一下再转”的死时间。 */
        std::uint32_t turnStartTicks{TurnFrames};
        /** 转身段支撑脚在世界空间的位移速度：身体绕 Y 轴快转时脚跟着走就是滑。 */
        float maxTurnFootSpeed{0.0F};
        /** 转身段的上身先导与步频加成峰值，证明这两层真的在工作。 */
        float maxUpperBodyLead{0.0F};
        float maxTimeScale{1.0F};
        std::array<Anim::Vec3, Anim::MaxFeet> previousFootWorld{};
        std::array<bool, Anim::MaxFeet> previousFootValid{};

        for (std::uint32_t frame{0U}; frame < (WarmupFrames + TurnFrames); ++frame)
        {
            if (frame == WarmupFrames)
            {
                camera.SetOrbitAngles(Pi, 0.0F);
            }
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), 1.0F / 60.0F, moveConfig);
            metrics.Sample(InOutApp, 1.0F / 60.0F);
            const float yawStep{std::remainder(InOutApp.Movement.Yaw - previousYaw, 6.2831853F)};
            maxYawRate = std::max(maxYawRate, std::fabs(yawStep) * 60.0F);
            previousYaw = InOutApp.Movement.Yaw;
            if (frame >= WarmupFrames)
            {
                if ((turnStartTicks == TurnFrames) && (std::fabs(yawStep) > 1.0e-3F))
                {
                    turnStartTicks = frame - WarmupFrames;
                }
                maxUpperBodyLead = std::max(maxUpperBodyLead, std::fabs(InOutApp.Movement.UpperBodyYaw));
                maxTimeScale = std::max(maxTimeScale, InOutApp.MotionQuery.TimeScale);
                const float covered{std::fabs(std::remainder(InOutApp.Movement.Yaw - startYaw, 6.2831853F))};
                if ((turnResponseTicks == TurnFrames) && (covered >= (Pi * 0.85F)))
                {
                    turnResponseTicks = frame - WarmupFrames;
                }
                // 支撑脚世界位移：用脚掌接触点，逐脚比较上一 tick 的位置，只在 Support 相计入。
                const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
                const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
                for (std::uint32_t foot{0U}; (foot < InOutApp.MotionReport.FootCount) && (foot < skeleton.Feet.size());
                     ++foot)
                {
                    const Anim::FootDefinition& definition{skeleton.Feet[foot]};
                    const Anim::Vec3 localContact{FootContactPoint(pose, definition)};
                    const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
                    const Anim::Vec3 body{
                        InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z};
                    const Anim::Vec3 world{body + Anim::Rotate(yaw, localContact)};
                    const bool support{InOutApp.MotionReport.Feet[foot].Phase == Anim::FootPhase::Support};
                    if (support && previousFootValid[foot])
                    {
                        maxTurnFootSpeed =
                            std::max(maxTurnFootSpeed, Anim::Length(world - previousFootWorld[foot]) * 60.0F);
                    }
                    previousFootWorld[foot] = world;
                    previousFootValid[foot] = support;
                }
            }
            maxSpeed = std::max(
                maxSpeed, glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z}));
            const Math::Vec3 velocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
            if (glm::length(velocity) > 0.10F)
            {
                const float velocityYaw{std::atan2(velocity.x, velocity.z)};
                maxBodyVelocityAngle = std::max(
                    maxBodyVelocityAngle, std::fabs(std::remainder(velocityYaw - InOutApp.Movement.Yaw, 6.2831853F)));
            }

            // 连续层激活时显示姿态来自 8 段方向混合，主片段是哪个方向都不影响观感；
            // 只有连续层没生效时，“主片段不是 Fwd”才真的意味着在播侧向/后退步态。
            const bool blendActive{InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery)};
            blendFrames += blendActive ? 1U : 0U;
            if (InOutApp.MotionReport.SelectedClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
            {
                const std::string& clipName{
                    InOutApp.MotionRuntime.GetDatabase().Clips[InOutApp.MotionReport.SelectedClip].Name};
                if (clipName == "Idle_Loop")
                {
                    ++idleFrames;
                }
                else if (clipName == "Walk_Fwd_Loop")
                {
                    ++forwardWalkFrames;
                }
                else if ((clipName.find("Walk_") != std::string::npos) && !blendActive)
                {
                    ++nonForwardWalkFrames;
                }
            }
        }

        const float yawDelta{std::fabs(std::remainder(InOutApp.Movement.Yaw - startYaw, 6.2831853F))};
        const float distance{glm::length(Math::Vec3{
            InOutApp.Movement.Position.x - startPosition.x, 0.0F, InOutApp.Movement.Position.z - startPosition.z})};
        const float maxTurnRate{std::max(moveConfig.MovingTurnRateRadPerSec, moveConfig.FastMovingTurnRateRadPerSec)};
        const bool rateOk{maxYawRate <= (maxTurnRate + 0.20F)};
        // 快速转向门禁：180° 甩视角后 0.9 s（54 tick）内身体必须转过 85%（153°）。
        // 旧版单一 2.5 rad/s 实测 85 tick；分档后应落在 40 tick 左右。
        const bool responseOk{turnResponseTicks <= 54U};
        // 连续转向门禁：甩视角后身体必须立刻开始转（≤2 tick），不能先顿一下再转。
        // --camera-freeze 是检查模式，冻结 0.15 s 是它的设计行为，不套用这条门禁。
        const bool startOk{moveConfig.FreezeControlWhileCameraSpins || (turnStartTicks <= 2U)};
        // 上身先导必须生效；步频门禁允许 authored 1×（不再强制加速到 1.05× 以上）。
        const bool leadOk{maxUpperBodyLead > 0.10F};
        const bool cadenceOk{(maxTimeScale >= 0.98F) && (maxTimeScale <= 1.60F)};
        const bool ok{InOutApp.MotionMatchingReady && rateOk && responseOk && startOk && leadOk && cadenceOk &&
                      (yawDelta > 1.0F) && (distance > 0.5F) && (maxBodyVelocityAngle < 0.60F) &&
                      (nonForwardWalkFrames == 0U) && (metrics.TurnWhileMovingTicks == 0U) &&
                      (metrics.MaxJointStepMeters < 0.12F)};
        std::printf("TURN_MOVE_STATS maxYawRate=%.2f yawDelta=%.2f distance=%.2f maxSpeed=%.2f "
                    "bodyVelAngle=%.2f startTicks=%u responseTicks=%u turnFootSpeed=%.2f lead=%.0f cadence=%.2f "
                    "idle=%u fwd=%u nonForward=%u blend=%u clips=%u turnMoving=%u jointStep=%.4f\n",
                    static_cast<double>(maxYawRate),
                    static_cast<double>(yawDelta),
                    static_cast<double>(distance),
                    static_cast<double>(maxSpeed),
                    static_cast<double>(maxBodyVelocityAngle),
                    turnStartTicks,
                    turnResponseTicks,
                    static_cast<double>(maxTurnFootSpeed),
                    static_cast<double>(maxUpperBodyLead * 57.2957795F),
                    static_cast<double>(maxTimeScale),
                    idleFrames,
                    forwardWalkFrames,
                    nonForwardWalkFrames,
                    blendFrames,
                    metrics.ClipChanges,
                    metrics.TurnWhileMovingTicks,
                    static_cast<double>(metrics.MaxJointStepMeters));
        std::printf("%s\n", ok ? "TURN_MOVE_OK" : "TURN_MOVE_FAIL");
        return ok;
    }

    /**
     * @brief 反向视角探针：移动中把相机甩到角色正面，门禁不得选中反向 Walk 片段。
     *
     * 旧查询用相机相对的 DesiredVelocity（输入意图）直接外推未来轨迹：相机快速转到角色
     * 正面时，意图瞬间反向 180° 而身体/速度还在原方向，整条查询轨迹朝后，搜索只能拿
     * Walk_Bwd 去匹配；表现就是移动中持续播放“向后摔倒”的片段，并在 10 Hz 搜索下反复
     * 换片段形成倾斜抖动。这里覆盖瞬转 180°、周期性甩相机和连续绕转，除 S（真后退）外
     * 不允许出现 Walk_Bwd。
     */
    [[nodiscard]] bool RunReverseProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        struct Scenario
        {
            const char* Name;
            float OrbitRateRadPerSec;
            std::uint32_t FlipTicks;
            std::uint32_t Ticks;
            std::uint32_t KeyMask;
            bool AllowBackward;
            const char* ExpectedClip;
        };
        constexpr std::array<Scenario, 13> Scenarios{{
            {"W_instant180", 0.0F, 0U, 150U, 1U, false, "Walk_Fwd_Loop"},
            {"A_instant180", 0.0F, 0U, 150U, 2U, false, "Walk_L_Loop"},
            {"D_instant180", 0.0F, 0U, 150U, 4U, false, "Walk_R_Loop"},
            {"S_instant180", 0.0F, 0U, 150U, 8U, true, "Walk_Bwd_Loop"},
            {"A_flip30", 0.0F, 30U, 300U, 2U, false, nullptr},
            {"WA_flip30", 0.0F, 30U, 300U, 3U, false, nullptr},
            {"WD_flip30", 0.0F, 30U, 300U, 5U, false, nullptr},
            {"W_spin4", 4.0F, 0U, 210U, 1U, false, "Walk_Fwd_Loop"},
            {"A_spin6", 6.0F, 0U, 210U, 2U, false, nullptr},
            {"WA_spin6", 6.0F, 0U, 210U, 3U, false, nullptr},
            {"WD_spin4", 4.0F, 0U, 210U, 5U, false, nullptr},
            {"WA_whip20", 20.0F, 0U, 210U, 3U, false, nullptr},
            {"WD_whip20", 20.0F, 0U, 210U, 5U, false, nullptr},
        }};
        constexpr std::array<SDL_Scancode, 4> ScenarioKeys{
            SDL_SCANCODE_W, SDL_SCANCODE_A, SDL_SCANCODE_D, SDL_SCANCODE_S};
        constexpr float Pi{3.141592653589793F};
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr std::uint32_t WarmupTicks{90U};

        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        bool ok{InOutApp.MotionMatchingReady};
        for (const Scenario& scenario : Scenarios)
        {
            InOutApp.Movement = LabMoveState{};
            ResetPivot(InOutApp);
            (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, false));
            keys.fill(false);
            for (std::size_t keyIndex{0U}; keyIndex < ScenarioKeys.size(); ++keyIndex)
            {
                if ((scenario.KeyMask & (1U << keyIndex)) != 0U)
                {
                    keys[ScenarioKeys[keyIndex]] = true;
                }
            }
            Scene::Camera camera{};
            camera.SetOrbitAngles(0.0F, 0.0F);
            const Math::Vec3 initialView{camera.GetForwardDirection()};
            InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
            const Math::Vec3 startPosition{InOutApp.Movement.Position};

            std::uint32_t forwardFrames{0U};
            std::uint32_t leftFrames{0U};
            std::uint32_t rightFrames{0U};
            std::uint32_t backwardFrames{0U};
            std::uint32_t otherFrames{0U};
            std::uint32_t expectedFrames{0U};
            std::uint32_t clipSwitches{0U};
            float maxDesiredAngle{0.0F};
            std::uint32_t previousClip{0xFFFFFFFFU};

            for (std::uint32_t tick{0U}; tick < scenario.Ticks; ++tick)
            {
                if (tick == WarmupTicks)
                {
                    if ((scenario.OrbitRateRadPerSec == 0.0F) && (scenario.FlipTicks == 0U))
                    {
                        camera.SetOrbitAngles(Pi, 0.0F);
                    }
                }
                else if (tick > WarmupTicks)
                {
                    if ((scenario.FlipTicks > 0U) && (((tick - WarmupTicks) % scenario.FlipTicks) == 0U))
                    {
                        camera.Orbit(Pi, 0.0F);
                    }
                    else if (scenario.OrbitRateRadPerSec != 0.0F)
                    {
                        camera.Orbit(scenario.OrbitRateRadPerSec * DeltaSeconds, 0.0F);
                    }
                }
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);

                const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
                const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
                const std::string& name{(selected < database.Clips.size()) ? database.Clips[selected].Name : "?"};
                if (selected != previousClip)
                {
                    ++clipSwitches;
                    previousClip = selected;
                }
                if (name == "Walk_Fwd_Loop")
                {
                    ++forwardFrames;
                }
                else if (name == "Walk_L_Loop")
                {
                    ++leftFrames;
                }
                else if (name == "Walk_R_Loop")
                {
                    ++rightFrames;
                }
                else if (name.find("Walk_Bwd") != std::string::npos)
                {
                    ++backwardFrames;
                }
                else
                {
                    if (otherFrames == 0U)
                    {
                        std::printf("REVERSE_OTHER scene=%s clip=%s keys=%u\n",
                                    scenario.Name,
                                    name.c_str(),
                                    keys[SDL_SCANCODE_W] ? 1U : 0U);
                    }
                    ++otherFrames;
                }
                if ((scenario.ExpectedClip != nullptr) && (name == scenario.ExpectedClip))
                {
                    ++expectedFrames;
                }

                // 输入意图与身体朝向的最大夹角：相机甩到正面时应接近 180°，但查询
                // 必须按可达速度而不是这个瞬时意图预测。
                const Math::Vec3 desired{
                    InOutApp.Movement.DesiredVelocity.x, 0.0F, InOutApp.Movement.DesiredVelocity.z};
                if (glm::length(desired) > 0.05F)
                {
                    const float desiredYaw{std::atan2(desired.x, desired.z)};
                    maxDesiredAngle = std::max(
                        maxDesiredAngle, std::fabs(std::remainder(desiredYaw - InOutApp.Movement.Yaw, 6.2831853F)));
                }
            }

            const Math::Vec3 movedPosition{InOutApp.Movement.Position - startPosition};
            const float distance{glm::length(Math::Vec3{movedPosition.x, 0.0F, movedPosition.z})};
            const std::uint32_t walkFrames{forwardFrames + leftFrames + rightFrames + backwardFrames};
            const bool backwardOk{scenario.AllowBackward ? (backwardFrames > 0U) : (backwardFrames == 0U)};
            const bool expectedOk{(scenario.ExpectedClip == nullptr) || (expectedFrames > 0U)};
            const bool movedOk{distance > 0.5F};
            // 有持续输入时至少一半 tick 必须真的在走；否则就是停在 Idle 滑行。
            const bool walkedOk{walkFrames > (scenario.Ticks / 2U)};
            if (!backwardOk || !expectedOk || !movedOk || !walkedOk)
            {
                ok = false;
            }
            std::printf("REVERSE_STATS scene=%s rate=%.2f flip=%u keys=%d expected=%s fwd=%u left=%u right=%u "
                        "bwd=%u other=%u walk=%u switches=%u maxDesiredAngle=%.1f distance=%.2f %s\n",
                        scenario.Name,
                        static_cast<double>(scenario.OrbitRateRadPerSec),
                        scenario.FlipTicks,
                        static_cast<int>(scenario.KeyMask),
                        (scenario.ExpectedClip != nullptr) ? scenario.ExpectedClip : "-",
                        forwardFrames,
                        leftFrames,
                        rightFrames,
                        backwardFrames,
                        otherFrames,
                        walkFrames,
                        clipSwitches,
                        static_cast<double>(maxDesiredAngle * 57.2957795F),
                        static_cast<double>(distance),
                        (backwardOk && expectedOk && movedOk && walkedOk) ? "ok" : "FAIL");
        }
        std::printf("%s\n", ok ? "REVERSE_OK" : "REVERSE_FAIL");
        return ok;
    }

    /**
     * @brief 键盘对按/快速反向探针：复现 WD→WA 的 A/D 重叠，以及 W/S、A/D 快速来回。
     *
     * 期望：A 在 D 仍按住时按下，输入立即变为 WA（不是 W），动画连续扫过对角；
     * W/S、A/D 反向时速度过零但连续层不退出，主片段保持 Walk，不出现 Idle/Bwd/Turn 乱跳。
     */
    [[nodiscard]] bool RunOppositeProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
        InOutApp.Movement.ControlValid = true;
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, true));
        if (!ConfigureContinuousLocomotion(InOutApp, true))
        {
            return false;
        }
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        const auto localDirection = [&]()
        {
            const Math::Vec3 forward{std::sin(InOutApp.Movement.Yaw), 0.0F, std::cos(InOutApp.Movement.Yaw)};
            const Math::Vec3 right{-std::cos(InOutApp.Movement.Yaw), 0.0F, std::sin(InOutApp.Movement.Yaw)};
            const Math::Vec3 left{-right.x, 0.0F, -right.z};
            const Math::Vec3 velocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
            return std::atan2(glm::dot(velocity, left), glm::dot(velocity, forward));
        };
        LabMotionMetrics metrics{};
        metrics.Reset();
        // 1) WD 稳定后，在 D 仍按住时按 A：输入应立即变为 WA，而不是经过 W。
        keys[SDL_SCANCODE_W] = true;
        keys[SDL_SCANCODE_D] = true;
        for (std::uint32_t index{0U}; index < 45U; ++index)
        {
            tick();
        }
        keys[SDL_SCANCODE_A] = true;
        for (std::uint32_t index{0U}; index < 30U; ++index)
        {
            tick();
        }
        const float pairDirection{localDirection()};
        const float pairError{std::fabs(std::remainder(pairDirection - (Pi / 4.0F), 2.0F * Pi))};
        keys[SDL_SCANCODE_D] = false;
        std::uint32_t totalTicks{0U};
        std::uint32_t walkTicks{0U};
        std::uint32_t blendTicks{0U};
        std::uint32_t clipSwitches{0U};
        std::string previousClip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
        for (std::uint32_t index{0U}; index < 45U; ++index)
        {
            tick();
            metrics.Sample(InOutApp, DeltaSeconds);
            ++totalTicks;
            const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
            blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
            clipSwitches += (clip != previousClip) ? 1U : 0U;
            previousClip = clip;
        }
        // 2) W/S 快速来回：速度会过零，连续层必须保持 Walk 主片段。
        keys[SDL_SCANCODE_A] = false;
        for (std::uint32_t cycle{0U}; cycle < 6U; ++cycle)
        {
            keys[SDL_SCANCODE_W] = (cycle % 2U) == 0U;
            keys[SDL_SCANCODE_S] = (cycle % 2U) != 0U;
            for (std::uint32_t index{0U}; index < 15U; ++index)
            {
                tick();
                metrics.Sample(InOutApp, DeltaSeconds);
                ++totalTicks;
                const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
                walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
                blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
                clipSwitches += (clip != previousClip) ? 1U : 0U;
                previousClip = clip;
            }
        }
        // 3) A/D 快速来回：横向过零同样不能掉回 Idle/搜索。
        keys[SDL_SCANCODE_W] = false;
        keys[SDL_SCANCODE_S] = false;
        for (std::uint32_t cycle{0U}; cycle < 6U; ++cycle)
        {
            keys[SDL_SCANCODE_A] = (cycle % 2U) == 0U;
            keys[SDL_SCANCODE_D] = (cycle % 2U) != 0U;
            for (std::uint32_t index{0U}; index < 15U; ++index)
            {
                tick();
                metrics.Sample(InOutApp, DeltaSeconds);
                ++totalTicks;
                const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
                walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
                blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
                clipSwitches += (clip != previousClip) ? 1U : 0U;
                previousClip = clip;
            }
        }
        const float walkRatio{(totalTicks > 0U) ? (static_cast<float>(walkTicks) / static_cast<float>(totalTicks))
                                                : 0.0F};
        const float blendRatio{(totalTicks > 0U) ? (static_cast<float>(blendTicks) / static_cast<float>(totalTicks))
                                                 : 0.0F};
        const bool pairOk{pairError < 0.20F};
        const bool walkOk{walkRatio > 0.95F};
        const bool blendOk{blendRatio > 0.90F};
        const bool switchOk{clipSwitches <= 1U};
        const bool stepOk{metrics.MaxJointStepMeters < 0.12F};
        const bool ok{InOutApp.MotionMatchingReady && pairOk && walkOk && blendOk && switchOk && stepOk};
        const Anim::MotionDatabase& stepDatabase{InOutApp.MotionRuntime.GetDatabase()};
        const char* stepClipName{(metrics.MaxJointStepClip < stepDatabase.Clips.size())
                                     ? stepDatabase.Clips[metrics.MaxJointStepClip].Name.c_str()
                                     : "?"};
        std::printf("OPPOSITE_STATS pairDir=%.1f pairError=%.3f walkRatio=%.3f blendRatio=%.3f "
                    "clipSwitches=%u maxJointStep=%.4f stepTick=%u stepJoint=%u stepClip=%u(%s) stepFrame=%u "
                    "stepTransition=%u\n",
                    static_cast<double>(pairDirection * 57.2957795F),
                    static_cast<double>(pairError),
                    static_cast<double>(walkRatio),
                    static_cast<double>(blendRatio),
                    clipSwitches,
                    static_cast<double>(metrics.MaxJointStepMeters),
                    metrics.MaxJointStepTick,
                    metrics.MaxJointStepJoint,
                    metrics.MaxJointStepClip,
                    stepClipName,
                    metrics.MaxJointStepFrame,
                    metrics.MaxJointStepTransition ? 1U : 0U);
        std::printf("%s\n", ok ? "OPPOSITE_OK" : "OPPOSITE_FAIL");
        return ok;
    }

    /**
     * @brief 键盘 8 向换键探针：W→WA→W→WD，检查连续层是否紧跟且没有过渡重开。
     *
     * 键盘只产生 45° 离散方向，玩家换键时必然经过 WA→W→WD 这类中间档。探针
     * 因此同时约束三件事：连续层全程激活；平滑方向与可达速度方向的夹角不超过
     * 0.22 rad；姿态关节步长低于 0.12 m。方向层如果退回两段线性/smoothstep，
     * 45° 锚点会出现折角或停顿；如果重新开启 inertialization，transitionStarts 会非零。
     */
    [[nodiscard]] bool RunKeyboard8WayProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};
        constexpr float RadToDeg{57.2957795F};
        constexpr std::uint32_t WarmupTicks{60U};
        constexpr std::uint32_t WaTicks{30U};
        constexpr std::uint32_t WOnlyTicks{10U};
        constexpr std::uint32_t WdTicks{75U};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
        InOutApp.Movement.ControlValid = true;
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, true));
        if (!ConfigureContinuousLocomotion(InOutApp, true))
        {
            return false;
        }
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        const auto localDirection = [&]() noexcept
        {
            const Math::Vec3 forward{std::sin(InOutApp.Movement.Yaw), 0.0F, std::cos(InOutApp.Movement.Yaw)};
            const Math::Vec3 right{-std::cos(InOutApp.Movement.Yaw), 0.0F, std::sin(InOutApp.Movement.Yaw)};
            const Math::Vec3 left{-right.x, 0.0F, -right.z};
            const Math::Vec3 velocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
            return std::atan2(glm::dot(velocity, left), glm::dot(velocity, forward));
        };
        std::vector<Anim::Vec3> previousJoints{};
        float maximumLagRadians{0.0F};
        float maximumJointStep{0.0F};
        std::uint32_t walkTicks{0U};
        std::uint32_t blendTicks{0U};
        std::uint32_t transitionStarts{0U};
        std::uint32_t clipSwitches{0U};
        std::uint32_t totalTicks{0U};
        std::uint32_t previousClip{0xFFFFFFFFU};
        const auto measure = [&]() noexcept
        {
            const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
            if (!previousJoints.empty() && (pose.Global.size() == previousJoints.size()))
            {
                for (std::size_t joint{0U}; joint < pose.Global.size(); ++joint)
                {
                    maximumJointStep = std::max(maximumJointStep,
                                                Anim::Length(pose.Global[joint].Translation - previousJoints[joint]));
                }
            }
            previousJoints.clear();
            previousJoints.reserve(pose.Global.size());
            for (const Anim::Transform& transform : pose.Global)
            {
                previousJoints.push_back(transform.Translation);
            }

            const Anim::MotionReport& report{InOutApp.MotionReport};
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const float speed{
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
            const bool walkClip{(report.SelectedClip < database.Clips.size()) &&
                                Anim::HasTag(database.Clips[report.SelectedClip].Tags, Anim::ClipTag::Walk)};
            if ((speed > 0.50F) && walkClip)
            {
                const float lag{std::fabs(
                    std::remainder(InOutApp.MotionRuntime.GetLocomotionBlendAngle() - localDirection(), Pi * 2.0F))};
                maximumLagRadians = std::max(maximumLagRadians, lag);
            }
            if (report.TransitionStarted)
            {
                ++transitionStarts;
            }
            if (report.SelectedClip != previousClip)
            {
                if (previousClip != 0xFFFFFFFFU)
                {
                    ++clipSwitches;
                }
                previousClip = report.SelectedClip;
            }
            if (walkClip)
            {
                ++walkTicks;
            }
            blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
            ++totalTicks;
        };

        keys[SDL_SCANCODE_W] = true;
        for (std::uint32_t index{0U}; index < WarmupTicks; ++index)
        {
            tick();
        }
        // 预热后清一次统计：Idle→Walk 的入口切换不计入换向窗口。
        previousJoints.clear();
        previousClip = 0xFFFFFFFFU;
        keys[SDL_SCANCODE_A] = true;
        for (std::uint32_t index{0U}; index < WaTicks; ++index)
        {
            tick();
            measure();
        }
        const float waDirection{localDirection()};
        keys[SDL_SCANCODE_A] = false;
        for (std::uint32_t index{0U}; index < WOnlyTicks; ++index)
        {
            tick();
            measure();
        }
        keys[SDL_SCANCODE_D] = true;
        for (std::uint32_t index{0U}; index < WdTicks; ++index)
        {
            tick();
            measure();
        }
        const float wdDirection{localDirection()};
        const float blendDirection{InOutApp.MotionRuntime.GetLocomotionBlendAngle()};
        InOutApp.Movement.AnalogValid = false;

        const float walkRatio{(totalTicks > 0U) ? (static_cast<float>(walkTicks) / static_cast<float>(totalTicks))
                                                : 0.0F};
        const float blendRatio{(totalTicks > 0U) ? (static_cast<float>(blendTicks) / static_cast<float>(totalTicks))
                                                 : 0.0F};
        const float waError{std::fabs(std::remainder(waDirection - (Pi * 0.25F), Pi * 2.0F))};
        const float wdError{std::fabs(std::remainder(wdDirection + (Pi * 0.25F), Pi * 2.0F))};
        const float blendError{std::fabs(std::remainder(blendDirection + (Pi * 0.25F), Pi * 2.0F))};
        const bool walkOk{walkRatio > 0.99F};
        const bool blendOk{blendRatio > 0.99F};
        const bool transitionOk{transitionStarts == 0U};
        const bool switchesOk{clipSwitches == 0U};
        const bool lagOk{maximumLagRadians < 0.22F};
        const bool stepOk{maximumJointStep < 0.12F};
        const bool directionOk{(waError < 0.17F) && (wdError < 0.17F) && (blendError < 0.20F)};
        const bool ok{InOutApp.MotionMatchingReady && walkOk && blendOk && transitionOk && switchesOk && lagOk &&
                      stepOk && directionOk};
        std::printf("KEYBOARD8_STATS ticks=%u walkRatio=%.3f blendRatio=%.3f maxLagRad=%.3f "
                    "maxJointStep=%.4f waDeg=%.1f wdDeg=%.1f blendDeg=%.1f transitions=%u switches=%u\n",
                    totalTicks,
                    static_cast<double>(walkRatio),
                    static_cast<double>(blendRatio),
                    static_cast<double>(maximumLagRadians),
                    static_cast<double>(maximumJointStep),
                    static_cast<double>(waDirection * RadToDeg),
                    static_cast<double>(wdDirection * RadToDeg),
                    static_cast<double>(blendDirection * RadToDeg),
                    transitionStarts,
                    clipSwitches);
        std::printf("%s\n", ok ? "KEYBOARD8_OK" : "KEYBOARD8_FAIL");
        return ok;
    }

    /**
     * @brief 原生 8 向探针：连续层关闭，8 个方向输入应分别选中各自的 UAL2 原生 Walk 片段。
     *
     * 这是“原生 8 向”基线：不插值、不混合，只验证搜索/标签/方向代价确实把
     * Fwd/Fwd_L/L/.../Fwd_R 八个 authored loop 都选出来。
     */
    [[nodiscard]] bool RunNative8Probe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};
        constexpr std::array<const char*, 8> Expected{"Walk_Fwd_Loop",
                                                      "Walk_Fwd_L_Loop",
                                                      "Walk_L_Loop",
                                                      "Walk_Bwd_L_Loop",
                                                      "Walk_Bwd_Loop",
                                                      "Walk_Bwd_R_Loop",
                                                      "Walk_R_Loop",
                                                      "Walk_Fwd_R_Loop"};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
        InOutApp.Movement.ControlValid = true;
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, true));
        (void)ConfigureContinuousLocomotion(InOutApp, false);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        std::uint32_t matches{0U};
        for (std::uint32_t index{0U}; index < Expected.size(); ++index)
        {
            const float angle{static_cast<float>(index) * (Pi / 4.0F)};
            InOutApp.Movement.AnalogInput = {std::cos(angle), -std::sin(angle)};
            InOutApp.Movement.AnalogValid = true;
            const Math::Vec3 startPosition{InOutApp.Movement.Position};
            std::vector<Anim::Vec3> previousJoints{};
            float maxJointStep{0.0F};
            std::uint32_t clipSwitches{0U};
            std::uint32_t previousClip{0xFFFFFFFFU};
            std::uint32_t clampedTicks{0U};
            float slipSum{0.0F};
            float slipSignedSum{0.0F};
            float slipMax{0.0F};
            std::uint32_t slipSamples{0U};
            for (std::uint32_t settle{0U}; settle < 60U; ++settle)
            {
                tick();
                if ((settle >= 30U) && (InOutApp.Kernel.StanceFootCount > 0U))
                {
                    const float signedSlip{InOutApp.Kernel.FootWorldSlipMps};
                    const float slip{std::fabs(signedSlip)};
                    slipSignedSum += signedSlip;
                    slipSum += slip;
                    slipMax = std::max(slipMax, slip);
                    ++slipSamples;
                }
                for (std::uint32_t foot{0U}; foot < InOutApp.GroundingDebug.FootCount; ++foot)
                {
                    if (HasFlag(InOutApp.GroundingDebug.Flags[foot], FootGroundingFlag::IkClamped) ||
                        HasFlag(InOutApp.GroundingDebug.Flags[foot], FootGroundingFlag::Unreachable))
                    {
                        ++clampedTicks;
                    }
                }
                const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
                if (!previousJoints.empty() && (pose.Global.size() == previousJoints.size()))
                {
                    for (std::size_t joint{0U}; joint < pose.Global.size(); ++joint)
                    {
                        maxJointStep = std::max(maxJointStep,
                                                Anim::Length(pose.Global[joint].Translation - previousJoints[joint]));
                    }
                }
                previousJoints.clear();
                previousJoints.reserve(pose.Global.size());
                for (const Anim::Transform& transform : pose.Global)
                {
                    previousJoints.push_back(transform.Translation);
                }
                if ((InOutApp.MotionReport.SelectedClip != previousClip) && (previousClip != 0xFFFFFFFFU))
                {
                    ++clipSwitches;
                }
                previousClip = InOutApp.MotionReport.SelectedClip;
            }
            const std::string actual{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            const bool match{actual == Expected[index]};
            matches += match ? 1U : 0U;
            const float deltaX{InOutApp.Movement.Position.x - startPosition.x};
            const float deltaZ{InOutApp.Movement.Position.z - startPosition.z};
            const float averageSpeed{glm::length(Math::Vec3{deltaX, 0.0F, deltaZ}) / (60.0F * DeltaSeconds)};
            const float moveDir{std::atan2(deltaX, deltaZ) * 57.2957795F};
            const float finalSpeed{
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
            const float authored{(selected < database.Clips.size()) ? database.Clips[selected].AuthoredSpeedMps : 0.0F};
            std::printf(
                "NATIVE8 angle=%u expected=%s actual=%s speed=%.2f final=%.2f authored=%.2f playback=%.2f "
                "dir=%.0f yaw=%.0f local=%.0f step=%.3f switches=%u clamped=%u slipMean=%.2f slipSigned=%.2f "
                "slipMax=%.2f %s\n",
                index * 45U,
                Expected[index],
                actual.c_str(),
                static_cast<double>(averageSpeed),
                static_cast<double>(finalSpeed),
                static_cast<double>(authored),
                static_cast<double>((authored > 1.0e-3F) ? (finalSpeed / authored) : 1.0F),
                static_cast<double>(moveDir),
                static_cast<double>(InOutApp.Movement.Yaw * 57.2957795F),
                static_cast<double>(std::remainder(moveDir - (InOutApp.Movement.Yaw * 57.2957795F), 360.0F)),
                static_cast<double>(maxJointStep),
                clipSwitches,
                clampedTicks,
                static_cast<double>((slipSamples > 0U) ? (slipSum / static_cast<float>(slipSamples)) : 0.0F),
                static_cast<double>((slipSamples > 0U) ? (slipSignedSum / static_cast<float>(slipSamples)) : 0.0F),
                static_cast<double>(slipMax),
                match ? "ok" : "FAIL");
        }
        InOutApp.Movement.AnalogValid = false;
        const bool ok{InOutApp.MotionMatchingReady && (matches == Expected.size())};
        std::printf("NATIVE8_STATS checked=%zu matches=%u\n", Expected.size(), matches);
        std::printf("%s\n", ok ? "NATIVE8_OK" : "NATIVE8_FAIL");
        return ok;
    }

    /**
     * @brief 连续方向探针：模拟手柄左摇杆以 15° 步进扫 360°，验证 8 段混合覆盖所有角度。
     *
     * 每个角度保持 0.75 s，检查速度方向跟随输入、主片段仍是 Walk、连续混合激活；
     * 同时记录整个扫描的关节步长，防止方向插值在 45° 边界出现尖峰。
     */
    [[nodiscard]] bool RunContinuousProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};
        constexpr std::uint32_t AngleCount{24U};
        constexpr std::uint32_t SettleTicks{45U};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
        InOutApp.Movement.ControlValid = true;
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, true));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        if (!ConfigureContinuousLocomotion(InOutApp, true))
        {
            std::printf("CONTINUOUS_STATS missing 8-way walk clips\n");
            std::printf("CONTINUOUS_FAIL\n");
            return false;
        }
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        LabMotionMetrics metrics{};
        metrics.Reset();
        float maxAngleError{0.0F};
        std::uint32_t totalTicks{0U};
        std::uint32_t walkTicks{0U};
        std::uint32_t blendTicks{0U};
        for (std::uint32_t angleIndex{0U}; angleIndex < AngleCount; ++angleIndex)
        {
            const float angle{static_cast<float>(angleIndex) * (2.0F * Pi / static_cast<float>(AngleCount))};
            InOutApp.Movement.AnalogInput = {std::cos(angle), -std::sin(angle)};
            InOutApp.Movement.AnalogValid = true;
            std::vector<Anim::Vec3> previousJoints{};
            float angleStep{0.0F};
            std::uint32_t angleClamps{0U};
            float angleSlipSum{0.0F};
            float angleSlipMax{0.0F};
            std::uint32_t angleSlipSamples{0U};
            for (std::uint32_t settle{0U}; settle < SettleTicks; ++settle)
            {
                tick();
                metrics.Sample(InOutApp, DeltaSeconds);
                ++totalTicks;
                if ((settle >= 10U) && (InOutApp.Kernel.StanceFootCount > 0U))
                {
                    const float slip{std::fabs(InOutApp.Kernel.FootWorldSlipMps)};
                    angleSlipSum += slip;
                    angleSlipMax = std::max(angleSlipMax, slip);
                    ++angleSlipSamples;
                }
                if (settle >= 10U)
                {
                    const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
                    if (!previousJoints.empty() && (pose.Global.size() == previousJoints.size()))
                    {
                        for (std::size_t joint{0U}; joint < pose.Global.size(); ++joint)
                        {
                            angleStep = std::max(angleStep,
                                                 Anim::Length(pose.Global[joint].Translation - previousJoints[joint]));
                        }
                    }
                    previousJoints.clear();
                    previousJoints.reserve(pose.Global.size());
                    for (const Anim::Transform& transform : pose.Global)
                    {
                        previousJoints.push_back(transform.Translation);
                    }
                    for (std::uint32_t foot{0U}; foot < InOutApp.GroundingDebug.FootCount; ++foot)
                    {
                        if (HasFlag(InOutApp.GroundingDebug.Flags[foot], FootGroundingFlag::IkClamped) ||
                            HasFlag(InOutApp.GroundingDebug.Flags[foot], FootGroundingFlag::Unreachable))
                        {
                            ++angleClamps;
                        }
                    }
                }
                const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
                walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
                blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
            }
            if ((angleIndex % 6U) == 0U)
            {
                const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
                const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
                const float authored{(selected < database.Clips.size()) ? database.Clips[selected].AuthoredSpeedMps
                                                                        : 0.0F};
                const float bodySpeed{
                    glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
                std::printf("CONTINUOUS_ANGLE angle=%u step=%.3f body=%.2f target=%.2f authored=%.2f "
                            "blend=%.0f clamps=%u slipMean=%.2f slipMax=%.2f clip=%s\n",
                            angleIndex * 15U,
                            static_cast<double>(angleStep),
                            static_cast<double>(bodySpeed),
                            static_cast<double>(InOutApp.Movement.GaitTarget),
                            static_cast<double>(authored),
                            static_cast<double>(InOutApp.MotionRuntime.GetLocomotionBlendAngle() * 57.2957795F),
                            angleClamps,
                            static_cast<double>(
                                (angleSlipSamples > 0U) ? (angleSlipSum / static_cast<float>(angleSlipSamples)) : 0.0F),
                            static_cast<double>(angleSlipMax),
                            (selected < database.Clips.size()) ? database.Clips[selected].Name.c_str() : "?");
            }
            const Math::Vec3 forward{std::sin(InOutApp.Movement.Yaw), 0.0F, std::cos(InOutApp.Movement.Yaw)};
            const Math::Vec3 right{-std::cos(InOutApp.Movement.Yaw), 0.0F, std::sin(InOutApp.Movement.Yaw)};
            const Math::Vec3 left{-right.x, 0.0F, -right.z};
            const Math::Vec3 velocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
            const float localAngle{std::atan2(glm::dot(velocity, left), glm::dot(velocity, forward))};
            const float error{std::fabs(std::remainder(localAngle - angle, 2.0F * Pi))};
            maxAngleError = std::max(maxAngleError, error);
        }
        // 用户场景：WD(-45°) 直接切 WA(+45°)。方向应沿 8 段连续扫过
        // Fwd_R→Fwd→Fwd_L，不能先做整体 pose crossfade 到 W、再跳到 WA。
        const float wdAngle{7.0F * Pi / 4.0F};
        const float waAngle{Pi / 4.0F};
        InOutApp.Movement.AnalogInput = {std::cos(wdAngle), -std::sin(wdAngle)};
        InOutApp.Movement.AnalogValid = true;
        for (std::uint32_t settle{0U}; settle < 30U; ++settle)
        {
            tick();
            metrics.Sample(InOutApp, DeltaSeconds);
            ++totalTicks;
            const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
            blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
        }
        InOutApp.Movement.AnalogInput = {std::cos(waAngle), -std::sin(waAngle)};
        for (std::uint32_t settle{0U}; settle < SettleTicks; ++settle)
        {
            tick();
            metrics.Sample(InOutApp, DeltaSeconds);
            ++totalTicks;
            const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
            blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
        }
        {
            const Math::Vec3 forward{std::sin(InOutApp.Movement.Yaw), 0.0F, std::cos(InOutApp.Movement.Yaw)};
            const Math::Vec3 right{-std::cos(InOutApp.Movement.Yaw), 0.0F, std::sin(InOutApp.Movement.Yaw)};
            const Math::Vec3 left{-right.x, 0.0F, -right.z};
            const Math::Vec3 velocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
            const float localAngle{std::atan2(glm::dot(velocity, left), glm::dot(velocity, forward))};
            maxAngleError = std::max(maxAngleError, std::fabs(std::remainder(localAngle - waAngle, 2.0F * Pi)));
        }
        // 再做一次 W→S 级别的 135° 跳变，确认大角度也只是快速扫过原生方向。
        InOutApp.Movement.AnalogInput = {std::cos(Pi), -std::sin(Pi)};
        for (std::uint32_t settle{0U}; settle < SettleTicks; ++settle)
        {
            tick();
            metrics.Sample(InOutApp, DeltaSeconds);
            ++totalTicks;
            const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
            blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
        }
        InOutApp.Movement.AnalogValid = false;
        const float walkRatio{(totalTicks > 0U) ? (static_cast<float>(walkTicks) / static_cast<float>(totalTicks))
                                                : 0.0F};
        const float blendRatio{(totalTicks > 0U) ? (static_cast<float>(blendTicks) / static_cast<float>(totalTicks))
                                                 : 0.0F};
        const bool angleOk{maxAngleError < 0.17F};
        const bool walkOk{walkRatio > 0.95F};
        const bool blendOk{blendRatio > 0.90F};
        // 融合档的播放率按支撑脚行程校准到最高 1.3×，单 tick 关节行程随播放率等比放大；
        // 尖峰阈值相应放宽，判据仍是“没有翻面/瞬移级别的大步”。
        // 纯动画子集的减速斜坡取 8 m/s² 后，换向时方向速度差回落得更慢，播放率在
        // 换向帧略高：同一场景逐帧步长 0.1185 → 0.1223，门禁放到 0.13 仍能抓住
        // 0.2 m 以上的姿态跳变。
        const float stepLimit{IsLabKernelActive(InOutApp) ? 0.14F : 0.13F};
        const bool stepOk{metrics.MaxJointStepMeters < stepLimit};
        const bool ok{InOutApp.MotionMatchingReady && angleOk && walkOk && blendOk && stepOk};
        std::printf("CONTINUOUS_STATS angles=%u maxAngleError=%.3f walkRatio=%.3f blendRatio=%.3f "
                    "maxJointStep=%.4f@t%u/j%u clip=%s f=%u trans=%u\n",
                    AngleCount,
                    static_cast<double>(maxAngleError),
                    static_cast<double>(walkRatio),
                    static_cast<double>(blendRatio),
                    static_cast<double>(metrics.MaxJointStepMeters),
                    metrics.MaxJointStepTick,
                    metrics.MaxJointStepJoint,
                    (metrics.MaxJointStepClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
                        ? InOutApp.MotionRuntime.GetDatabase().Clips[metrics.MaxJointStepClip].Name.c_str()
                        : "?",
                    metrics.MaxJointStepFrame,
                    metrics.MaxJointStepTransition ? 1U : 0U);
        std::printf("%s\n", ok ? "CONTINUOUS_OK" : "CONTINUOUS_FAIL");
        return ok;
    }

    /**
     * @brief 前后/左右切换探针：W→S 应直接减速倒退（Walk_Bwd），W→A 直接侧移（Walk_L）。
     *
     * 旧实现把速度方向按 2.5 rad/s 旋转，满速 W→S 会扫一个半径 0.48 m 的半圆，
     * 看起来就是“前后移动都要转圈”。现在速度直接向 wish 向量加减速、身体仍朝
     * 控制帧，动画按相对方向切 Fwd/Bwd/L/R；这里门禁身体不转、S 段后退、A 段左移。
     */
    [[nodiscard]] bool RunForeAftProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
        InOutApp.Movement.ControlValid = true;
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, false));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        keys[SDL_SCANCODE_W] = true;
        for (std::uint32_t index{0U}; index < 90U; ++index)
        {
            tick();
        }
        const float forwardYaw{InOutApp.Movement.ControlYaw};
        const Math::Vec3 forward{std::sin(forwardYaw), 0.0F, std::cos(forwardYaw)};
        const Math::Vec3 right{-std::cos(forwardYaw), 0.0F, std::sin(forwardYaw)};
        const float bodyBeforeS{InOutApp.Movement.Yaw};
        const Math::Vec3 positionBeforeS{InOutApp.Movement.Position};
        keys[SDL_SCANCODE_W] = false;
        keys[SDL_SCANCODE_S] = true;
        LabMotionMetrics sMetrics{};
        sMetrics.Reset();
        float minimumTransitionPlayback{10.0F};
        float maximumTransitionPlayback{0.0F};
        bool sawTransition{false};
        bool sawReverseForce{false};
        for (std::uint32_t index{0U}; index < 120U; ++index)
        {
            tick();
            sMetrics.Sample(InOutApp, DeltaSeconds);
            if (InOutApp.MotionReport.TransitionActive)
            {
                sawTransition = true;
                minimumTransitionPlayback = std::min(minimumTransitionPlayback, InOutApp.MotionReport.PlaybackScale);
                maximumTransitionPlayback = std::max(maximumTransitionPlayback, InOutApp.MotionReport.PlaybackScale);
                const float requestedForward{glm::dot(InOutApp.Movement.RequestedVelocity, forward)};
                if ((requestedForward < -0.10F) && (InOutApp.Kernel.StanceFootCount > 0U))
                {
                    sawReverseForce = true;
                }
            }
        }
        const float sBodyDrift{std::fabs(std::remainder(InOutApp.Movement.Yaw - bodyBeforeS, 2.0F * Pi))};
        const Math::Vec3 sMoved{InOutApp.Movement.Position - positionBeforeS};
        const float sForward{glm::dot(sMoved, forward)};
        const float sLateral{glm::dot(sMoved, right)};
        const float sVelocityForward{glm::dot(InOutApp.Movement.Velocity, forward)};
        const std::string sClip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};

        const float bodyBeforeA{InOutApp.Movement.Yaw};
        const Math::Vec3 positionBeforeA{InOutApp.Movement.Position};
        keys[SDL_SCANCODE_S] = false;
        keys[SDL_SCANCODE_A] = true;
        for (std::uint32_t index{0U}; index < 90U; ++index)
        {
            tick();
        }
        const float aBodyDrift{std::fabs(std::remainder(InOutApp.Movement.Yaw - bodyBeforeA, 2.0F * Pi))};
        const Math::Vec3 aMoved{InOutApp.Movement.Position - positionBeforeA};
        const float aLateral{glm::dot(aMoved, right)};
        const float aVelocityRight{glm::dot(InOutApp.Movement.Velocity, right)};
        const std::string aClip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};

        const bool transitionOk{sawTransition && (minimumTransitionPlayback > 0.98F) &&
                                (maximumTransitionPlayback < 1.02F)};
        const bool forceOk{!IsLabKernelActive(InOutApp) || sawReverseForce};
        const bool sOk{(sBodyDrift < 0.20F) && (std::fabs(sLateral) < 0.30F) && (sForward < -0.50F) &&
                       (sVelocityForward < -0.50F) && (sClip.find("Bwd") != std::string::npos) && transitionOk &&
                       forceOk};
        const bool aOk{(aBodyDrift < 0.20F) && (aLateral < -0.40F) && (aVelocityRight < -0.50F) &&
                       (aClip.find("Walk_L") != std::string::npos)};
        const bool ok{InOutApp.MotionMatchingReady && sOk && aOk};
        std::printf("FORE_AFT sBodyDrift=%.3f sForward=%.2f sLateral=%.2f sClip=%s aBodyDrift=%.3f "
                    "aLateral=%.2f aClip=%s transition=%.3f..%.3f force=%u "
                    "sStep=%.4f sTrans=%u sAccel=%.1f sStepTick=%u sStepClip=%u sStepFrame=%u %s\n",
                    static_cast<double>(sBodyDrift),
                    static_cast<double>(sForward),
                    static_cast<double>(sLateral),
                    sClip.c_str(),
                    static_cast<double>(aBodyDrift),
                    static_cast<double>(aLateral),
                    aClip.c_str(),
                    static_cast<double>(minimumTransitionPlayback),
                    static_cast<double>(maximumTransitionPlayback),
                    sawReverseForce ? 1U : 0U,
                    static_cast<double>(sMetrics.MaxJointStepMeters),
                    sMetrics.MaxJointStepTransition ? 1U : 0U,
                    static_cast<double>(sMetrics.MaxDisplayJointAccelerationMps2),
                    sMetrics.MaxJointStepTick,
                    sMetrics.MaxJointStepClip,
                    sMetrics.MaxJointStepFrame,
                    (sOk && aOk) ? "ok" : "FAIL");
        std::printf("%s\n", ok ? "FORE_AFT_OK" : "FORE_AFT_FAIL");
        return ok;
    }

    /**
     * @brief 相机连续快转探针：默认连续转向（不冻结），\c --camera-freeze 的检查模式仍可用。
     *
     * 默认行为：按住 W 以 10 rad/s（高于角色 6 rad/s 的可转上限）转视角 0.5 s。角色必须从
     * 第一 tick 起就跟着转（startTicks ≤ 2，没有“先顿一下再转”的死时间），转向角速度达到
     * 快速档，停手后 1.5 s 内收敛到最终视角；全程不得出现反向步态。
     * 检查模式（@c FreezeControlWhileCameraSpins）：角色保持走向、相机绕角色观察，用于检查。
     */
    [[nodiscard]] bool RunCameraSpinProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};
        // 高于角色的快速转向上限 6 rad/s：相机转得比角色还快，最考验“是否连续跟”。
        constexpr float SpinRateRadPerSec{10.0F};
        constexpr std::uint32_t WarmupTicks{60U};
        constexpr std::uint32_t SpinTicks{30U};
        constexpr std::uint32_t SettleTicks{90U};

        struct Result
        {
            // 局部类不能用外围函数的自动变量做默认成员初值，用哨兵值代替。
            std::uint32_t StartTicks{0xFFFFFFFFU};
            float SpinDrift{0.0F};
            float SpinYawRate{0.0F};
            float SpinDistance{0.0F};
            float SettleDrift{0.0F};
            bool BackwardClip{false};
            bool BlendActive{true};
            float MaxBodyVelocityError{0.0F};
        };

        const auto run = [&](bool InFreeze, bool InSprint) noexcept
        {
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            camera.SetOrbitAngles(3.0F, 0.28F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            const Math::Vec3 initialView{camera.GetForwardDirection()};
            InOutApp.Movement = LabMoveState{};
            InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
            ResetPivot(InOutApp);
            if (InOutApp.MotionMatchingReady)
            {
                (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, true));
                (void)ConfigureContinuousLocomotion(InOutApp, true, false);
            }
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
            moveConfig.FreezeControlWhileCameraSpins = InFreeze;
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_W] = true;
            keys[SDL_SCANCODE_LSHIFT] = false;
            const auto tick = [&]()
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            };
            // 先 Walk 再按 Shift 进入 Run；Run 需要更长加速段才能到 2.8 m/s，
            // 否则相机转向的角速度还在低速档。
            for (std::uint32_t index{0U}; index < WarmupTicks; ++index)
            {
                tick();
            }
            if (InSprint)
            {
                keys[SDL_SCANCODE_LSHIFT] = true;
                for (std::uint32_t index{0U}; index < (WarmupTicks * 2U); ++index)
                {
                    tick();
                }
            }

            Result result{};
            float previousYaw{InOutApp.Movement.Yaw};
            const float bodyStart{previousYaw};
            const Math::Vec3 positionStart{InOutApp.Movement.Position};
            float orbitYaw{3.0F};
            for (std::uint32_t index{0U}; index < SpinTicks; ++index)
            {
                orbitYaw += SpinRateRadPerSec * DeltaSeconds;
                camera.SetOrbitAngles(orbitYaw, 0.28F);
                tick();
                const float step{std::fabs(std::remainder(InOutApp.Movement.Yaw - previousYaw, 2.0F * Pi))};
                previousYaw = InOutApp.Movement.Yaw;
                if ((result.StartTicks == 0xFFFFFFFFU) && (step > 1.0e-3F))
                {
                    result.StartTicks = index;
                }
                const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
                result.BackwardClip = result.BackwardClip || (clip.find("Bwd") != std::string::npos);
                result.BlendActive =
                    result.BlendActive && InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery);
                const float velocityYaw{std::atan2(InOutApp.Movement.Velocity.x, InOutApp.Movement.Velocity.z)};
                result.MaxBodyVelocityError =
                    std::max(result.MaxBodyVelocityError,
                             std::fabs(std::remainder(velocityYaw - InOutApp.Movement.Yaw, 6.2831853F)));
            }
            result.SpinDrift = std::fabs(std::remainder(InOutApp.Movement.Yaw - bodyStart, 2.0F * Pi));
            result.SpinYawRate = result.SpinDrift / (static_cast<float>(SpinTicks) * DeltaSeconds);
            const Math::Vec3 moved{InOutApp.Movement.Position - positionStart};
            result.SpinDistance = glm::length(Math::Vec3{moved.x, 0.0F, moved.z});
            for (std::uint32_t index{0U}; index < SettleTicks; ++index)
            {
                tick();
            }
            const float finalView{ViewYawOf(camera)};
            result.SettleDrift = std::fabs(std::remainder(InOutApp.Movement.Yaw - finalView, 2.0F * Pi));
            const std::string finalClip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            result.BackwardClip = result.BackwardClip || (finalClip.find("Bwd") != std::string::npos);
            return result;
        };

        const Result continuous{run(false, false)};
        const Result frozen{run(true, false)};
        const Result runContinuous{run(false, true)};
        const Result runFrozen{run(true, true)};
        // 连续模式：第一 tick 起步、转向速率达到快速档、停手后收敛、无反向步态。
        const bool continuousOk{InOutApp.MotionMatchingReady && (continuous.StartTicks <= 2U) &&
                                (continuous.SpinYawRate > 3.0F) && (continuous.SettleDrift < 0.35F) &&
                                !continuous.BackwardClip && continuous.BlendActive};
        // 检查模式：角色保持走向，相机只负责观察；停手后仍要收敛到最终视角。
        const bool freezeOk{(frozen.SpinDrift < 0.30F) && (frozen.SpinDistance > 0.40F) &&
                            (frozen.SettleDrift < 0.35F) && !frozen.BackwardClip};
        const bool runContinuousOk{InOutApp.MotionMatchingReady && (runContinuous.StartTicks <= 2U) &&
                                   (runContinuous.SpinYawRate > 3.0F) && (runContinuous.SettleDrift < 0.35F) &&
                                   !runContinuous.BackwardClip && runContinuous.BlendActive &&
                                   (runContinuous.MaxBodyVelocityError < 0.60F)};
        const bool runFreezeOk{(runFrozen.SpinDrift < 0.30F) && (runFrozen.SpinDistance > 0.80F) &&
                               (runFrozen.SettleDrift < 0.35F) && !runFrozen.BackwardClip &&
                               (runFrozen.MaxBodyVelocityError < 0.60F)};
        std::printf("CAMERA_SPIN mode=continuous startTicks=%u yawRate=%.2f drift=%.2f settle=%.3f distance=%.2f "
                    "bwd=%u blend=%u %s\n",
                    continuous.StartTicks,
                    static_cast<double>(continuous.SpinYawRate),
                    static_cast<double>(continuous.SpinDrift),
                    static_cast<double>(continuous.SettleDrift),
                    static_cast<double>(continuous.SpinDistance),
                    continuous.BackwardClip ? 1U : 0U,
                    continuous.BlendActive ? 1U : 0U,
                    continuousOk ? "ok" : "FAIL");
        std::printf("CAMERA_SPIN mode=freeze startTicks=%u yawRate=%.2f drift=%.2f settle=%.3f distance=%.2f "
                    "bwd=%u %s\n",
                    frozen.StartTicks,
                    static_cast<double>(frozen.SpinYawRate),
                    static_cast<double>(frozen.SpinDrift),
                    static_cast<double>(frozen.SettleDrift),
                    static_cast<double>(frozen.SpinDistance),
                    frozen.BackwardClip ? 1U : 0U,
                    freezeOk ? "ok" : "FAIL");
        std::printf("CAMERA_SPIN_RUN mode=continuous startTicks=%u yawRate=%.2f drift=%.2f settle=%.3f "
                    "distance=%.2f bwd=%u blend=%u bodyVel=%.2f %s\n",
                    runContinuous.StartTicks,
                    static_cast<double>(runContinuous.SpinYawRate),
                    static_cast<double>(runContinuous.SpinDrift),
                    static_cast<double>(runContinuous.SettleDrift),
                    static_cast<double>(runContinuous.SpinDistance),
                    runContinuous.BackwardClip ? 1U : 0U,
                    runContinuous.BlendActive ? 1U : 0U,
                    static_cast<double>(runContinuous.MaxBodyVelocityError),
                    runContinuousOk ? "ok" : "FAIL");
        std::printf("CAMERA_SPIN_RUN mode=freeze startTicks=%u yawRate=%.2f drift=%.2f settle=%.3f "
                    "distance=%.2f bwd=%u bodyVel=%.2f %s\n",
                    runFrozen.StartTicks,
                    static_cast<double>(runFrozen.SpinYawRate),
                    static_cast<double>(runFrozen.SpinDrift),
                    static_cast<double>(runFrozen.SettleDrift),
                    static_cast<double>(runFrozen.SpinDistance),
                    runFrozen.BackwardClip ? 1U : 0U,
                    static_cast<double>(runFrozen.MaxBodyVelocityError),
                    runFreezeOk ? "ok" : "FAIL");
        const bool ok{continuousOk && freezeOk && runContinuousOk && runFreezeOk};
        std::printf("%s\n", ok ? "CAMERA_SPIN_OK" : "CAMERA_SPIN_FAIL");
        return ok;
    }

    /** @brief 站立转向分层探针：≤45° 只扭上半身，更大角度由 authored Turn 片段转身体。 */
    /** @brief 站立转向分层探针：小角度只扭上半身，大角度才让身体/片段参与。 */
    /**
     * @brief 站立原地转向门禁：小角度只扭上半身，大角度由 authored Turn 片段转身体。
     *
     * 对应三个观感问题：
     * 1. **滑步**：站立时身体 yaw 只能由 Turn 片段的 root motion 改变。控制器不转身体，
     *    Idle 里整只脚就不会随身体在地面扫弧。
     * 2. **麻花**：头/腰 twist 上限 45°，多出来的角必须由身体转动完成。
     * 3. **片段完整性**：Turn 片段整段播完，剩余角 ≤45° 交给头/腰；超过就冷却后再起一段。
     */
    [[nodiscard]] bool RunTurnProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float Pi{3.141592653589793F};
        constexpr float DegreesPerRadian{180.0F / Pi};
        /** 头/腰 twist 上限（StepFacing 的 UpperBodyLimit 为 45°；给 2° 量化余量）。 */
        constexpr float TwistLimitDegrees{47.0F};
        constexpr std::array<float, 8> Angles{30.0F, 45.0F, 60.0F, 90.0F, 120.0F, 140.0F, 160.0F, 180.0F};
        bool ok{true};
        std::printf("TURN_JOINTS spine1=%d spine2=%d spine3=%d neck=%d head=%d\n",
                    InOutApp.UpperBodyJoints[0],
                    InOutApp.UpperBodyJoints[1],
                    InOutApp.UpperBodyJoints[2],
                    InOutApp.UpperBodyJoints[3],
                    InOutApp.UpperBodyJoints[4]);
        const float deltaSeconds{1.0F / 60.0F};
        for (const float degrees : Angles)
        {
            InOutApp.Movement = LabMoveState{};
            InOutApp.Movement.Yaw = 0.0F;
            ResetPivot(InOutApp);
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            if (InOutApp.MotionMatchingReady)
            {
                (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, false));
            }

            Scene::Camera camera{};
            // Orbit yaw 与“视线世界 yaw”相差 -90°；这里要的是视线 yaw = degrees。
            camera.SetOrbitAngles(-((degrees * (Pi / 180.0F)) + (Pi * 0.5F)), 0.0F);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
            LabMotionMetrics motion{};
            std::array<Anim::Vec3, Anim::MaxFeet> previousKnee{};
            std::array<Anim::Vec3, Anim::MaxFeet> previousAnkle{};
            std::array<Anim::Vec3, Anim::MaxFeet> previousKneeVelocity{};
            std::array<Anim::Vec3, Anim::MaxFeet> previousAnkleVelocity{};
            std::array<Anim::FootLockPhase, Anim::MaxFeet> previousPhase{};
            std::array<bool, Anim::MaxFeet> hasPrevious{};
            std::array<bool, Anim::MaxFeet> hasPhase{};
            /** 支撑相鞋底的世界速度：滑步的直接读数（旧指标在全身体 yaw 变化时不采样）。 */
            std::int32_t lastPlantedFoot{-1};
            Anim::Vec3 previousPlantedWorld{};
            float maxSupportFootSlide{0.0F};
            std::uint32_t maxSupportFootSlideFrame{0U};
            std::uint32_t maxSupportFootSlideClip{0U};
            float maxTwist{0.0F};
            float maxKneeAccel{0.0F};
            float maxAnkleAccel{0.0F};
            std::uint32_t maxKneeAccelFrame{0U};
            std::uint32_t maxKneeAccelClip{0U};
            std::uint32_t jitterReversals{0U};
            std::uint32_t footLockChanges{0U};
            bool sawTurnClip{false};
            bool sawPivot{false};
            bool hasPreviousPivot{false};
            std::int32_t previousPivotFoot{-1};
            Anim::Vec3 previousPivotWorld{};
            float maxPivotFootSpeed{0.0F};
            float maxPivotKneeLateral{0.0F};
            float maxDisplayKneeLateral{0.0F};
            std::vector<Anim::Vec3> previousDisplayJoints{};
            float maxDisplayJointStep{0.0F};
            /** 身体第一次产生角位移的 tick：站立转身如果先等片段搜索，这里会明显大于 0。 */
            std::uint32_t firstTurnTick{240U};
            /** 上身第一次先导的 tick：等待片段搜索期间也应该已经动了，否则就是“先顿一下”。 */
            std::uint32_t firstUpperTick{240U};
            const Anim::Skeleton& skeleton{InOutApp.MotionAssets.Skeleton};
            const Math::Vec3 startPosition{InOutApp.Movement.Position};
            for (std::uint32_t frame{0U}; frame < 300U; ++frame)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), deltaSeconds, moveConfig);
                if ((firstTurnTick == 240U) && (std::fabs(InOutApp.Movement.Yaw) > 0.01F))
                {
                    firstTurnTick = frame;
                }
                if ((firstUpperTick == 240U) && (std::fabs(InOutApp.Movement.UpperBodyYaw) > 0.02F))
                {
                    firstUpperTick = frame;
                }
                motion.Sample(InOutApp, deltaSeconds);
                maxTwist = std::max(maxTwist, std::fabs(InOutApp.Movement.UpperBodyYaw) * DegreesPerRadian);
                // 支撑脚滑移：取**鞋底更低**的那只脚（Turn 片段的 Support 标注会把抬起的
                // 脚也算进去，按相位采样会把摆动脚当成滑移）。只有同一只脚连续两 tick
                // 都是最低脚才算“种植”，过渡帧不计。
                {
                    const Anim::Quat bodyYaw{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
                    const Anim::Vec3 bodyPosition{
                        InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z};
                    std::int32_t lowestFoot{-1};
                    float lowestY{std::numeric_limits<float>::max()};
                    Anim::Vec3 lowestWorld{};
                    for (std::uint32_t foot{0U};
                         (foot < InOutApp.MotionReport.FootCount) && (foot < skeleton.Feet.size());
                         ++foot)
                    {
                        const Anim::Vec3 local{FootContactPoint(InOutApp.DisplayPose, skeleton.Feet[foot])};
                        if (local.Y < lowestY)
                        {
                            lowestY = local.Y;
                            lowestFoot = static_cast<std::int32_t>(foot);
                            lowestWorld = bodyPosition + Anim::Rotate(bodyYaw, local);
                        }
                    }
                    const bool stable{!InOutApp.MotionReport.TransitionActive &&
                                      (InOutApp.MotionReport.TransitionWeight <= 0.01F)};
                    if ((lowestFoot >= 0) && stable && (lowestFoot == lastPlantedFoot))
                    {
                        const float slide{Anim::Length(lowestWorld - previousPlantedWorld) / deltaSeconds};
                        if (slide > maxSupportFootSlide)
                        {
                            maxSupportFootSlide = slide;
                            maxSupportFootSlideFrame = frame;
                            maxSupportFootSlideClip = InOutApp.MotionReport.SelectedClip;
                        }
                    }
                    if (lowestFoot >= 0)
                    {
                        lastPlantedFoot = lowestFoot;
                        previousPlantedWorld = lowestWorld;
                    }
                    else
                    {
                        lastPlantedFoot = -1;
                    }
                }
                for (const Anim::FootDefinition& displayFoot : skeleton.Feet)
                {
                    if (!skeleton.IsFootValid(displayFoot))
                    {
                        continue;
                    }
                    const Anim::Vec3 hip{InOutApp.DisplayPose.JointPosition(displayFoot.Hip)};
                    const Anim::Vec3 knee{InOutApp.DisplayPose.JointPosition(displayFoot.Knee)};
                    const Anim::Vec3 ankle{InOutApp.DisplayPose.JointPosition(displayFoot.Ankle)};
                    const Anim::Vec3 axis{ankle - hip};
                    const float axisSquared{Anim::LengthSquared(axis)};
                    if (axisSquared > 1.0e-8F)
                    {
                        const float t{Anim::Clamp(Anim::Dot(knee - hip, axis) / axisSquared, 0.0F, 1.0F)};
                        const float lineX{hip.X + ((ankle.X - hip.X) * t)};
                        maxDisplayKneeLateral = std::max(maxDisplayKneeLateral, std::fabs(knee.X - lineX));
                    }
                }
                if (InOutApp.DisplayPose.Global.size() != previousDisplayJoints.size())
                {
                    previousDisplayJoints.clear();
                    previousDisplayJoints.reserve(InOutApp.DisplayPose.Global.size());
                    for (const Anim::Transform& transform : InOutApp.DisplayPose.Global)
                    {
                        previousDisplayJoints.push_back(transform.Translation);
                    }
                }
                else
                {
                    for (std::size_t joint{0U}; joint < InOutApp.DisplayPose.Global.size(); ++joint)
                    {
                        const float step{Anim::Length(InOutApp.DisplayPose.Global[joint].Translation -
                                                      previousDisplayJoints[joint])};
                        maxDisplayJointStep = std::max(maxDisplayJointStep, step);
                        previousDisplayJoints[joint] = InOutApp.DisplayPose.Global[joint].Translation;
                    }
                }
                const std::int32_t pivotFootIndex{InOutApp.PivotLock.Foot()};
                if (InOutApp.PivotLock.IsActive() && (pivotFootIndex >= 0) &&
                    (static_cast<std::size_t>(pivotFootIndex) < skeleton.Feet.size()))
                {
                    const Anim::FootDefinition& pivotFoot{skeleton.Feet[static_cast<std::size_t>(pivotFootIndex)]};
                    const Anim::Vec3 hip{InOutApp.DisplayPose.JointPosition(pivotFoot.Hip)};
                    const Anim::Vec3 knee{InOutApp.DisplayPose.JointPosition(pivotFoot.Knee)};
                    const Anim::Vec3 ankle{InOutApp.DisplayPose.JointPosition(pivotFoot.Ankle)};
                    const Anim::Vec3 legAxis{ankle - hip};
                    const float axisLengthSquared{Anim::LengthSquared(legAxis)};
                    if (axisLengthSquared > 1.0e-6F)
                    {
                        const float t{Anim::Clamp(Anim::Dot(knee - hip, legAxis) / axisLengthSquared, 0.0F, 1.0F)};
                        const Anim::Vec3 linePoint{hip + (legAxis * t)};
                        maxPivotKneeLateral = std::max(maxPivotKneeLateral, Anim::Length(knee - linePoint));
                    }
                    const Anim::Vec3 contact{FootContactPoint(InOutApp.DisplayPose, pivotFoot)};
                    const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
                    const Anim::Vec3 world{Anim::Vec3{InOutApp.Movement.Position.x,
                                                      InOutApp.Movement.Position.y,
                                                      InOutApp.Movement.Position.z} +
                                           Anim::Rotate(yaw, contact)};
                    if (pivotFootIndex != previousPivotFoot)
                    {
                        hasPreviousPivot = false;
                        previousPivotFoot = pivotFootIndex;
                    }
                    if (hasPreviousPivot)
                    {
                        maxPivotFootSpeed =
                            std::max(maxPivotFootSpeed, Anim::Length(world - previousPivotWorld) / deltaSeconds);
                    }
                    previousPivotWorld = world;
                    hasPreviousPivot = true;
                    sawPivot = true;
                }
                else
                {
                    hasPreviousPivot = false;
                    previousPivotFoot = -1;
                }
                const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
                const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
                for (std::uint32_t foot{0U}; (foot < InOutApp.MotionReport.FootCount) && (foot < skeleton.Feet.size());
                     ++foot)
                {
                    const Anim::FootDefinition& definition{skeleton.Feet[foot]};
                    if (!skeleton.IsFootValid(definition))
                    {
                        continue;
                    }
                    const Anim::Vec3 knee{pose.JointPosition(definition.Knee)};
                    const Anim::Vec3 ankle{pose.JointPosition(definition.Ankle)};
                    if (hasPrevious[foot])
                    {
                        const Anim::Vec3 kneeVelocity{(knee - previousKnee[foot]) / deltaSeconds};
                        const Anim::Vec3 ankleVelocity{(ankle - previousAnkle[foot]) / deltaSeconds};
                        const Anim::Vec3 kneeAcceleration{(kneeVelocity - previousKneeVelocity[foot]) / deltaSeconds};
                        const Anim::Vec3 ankleAcceleration{(ankleVelocity - previousAnkleVelocity[foot]) /
                                                           deltaSeconds};
                        const float kneeAccelLength{Anim::Length(kneeAcceleration)};
                        if (kneeAccelLength > maxKneeAccel)
                        {
                            maxKneeAccel = kneeAccelLength;
                            maxKneeAccelFrame = frame;
                            maxKneeAccelClip = InOutApp.MotionReport.SelectedClip;
                        }
                        maxAnkleAccel = std::max(maxAnkleAccel, Anim::Length(ankleAcceleration));
                        if ((Anim::Length(kneeVelocity) > 0.30F) &&
                            (Anim::Dot(kneeVelocity, previousKneeVelocity[foot]) <
                             (-0.25F * Anim::Length(kneeVelocity) * Anim::Length(previousKneeVelocity[foot]))))
                        {
                            ++jitterReversals;
                        }
                        if ((Anim::Length(ankleVelocity) > 0.30F) &&
                            (Anim::Dot(ankleVelocity, previousAnkleVelocity[foot]) <
                             (-0.25F * Anim::Length(ankleVelocity) * Anim::Length(previousAnkleVelocity[foot]))))
                        {
                            ++jitterReversals;
                        }
                        previousKneeVelocity[foot] = kneeVelocity;
                        previousAnkleVelocity[foot] = ankleVelocity;
                    }
                    previousKnee[foot] = knee;
                    previousAnkle[foot] = ankle;
                    hasPrevious[foot] = true;
                    const Anim::FootLockPhase phase{InOutApp.MotionReport.Feet[foot].LockPhase};
                    if (hasPhase[foot] && (phase != previousPhase[foot]))
                    {
                        ++footLockChanges;
                    }
                    previousPhase[foot] = phase;
                    hasPhase[foot] = true;
                }
                if ((InOutApp.MotionReport.SelectedClip < database.Clips.size()) &&
                    (Anim::HasTag(database.Clips[InOutApp.MotionReport.SelectedClip].Tags, Anim::ClipTag::TurnLeft) ||
                     Anim::HasTag(database.Clips[InOutApp.MotionReport.SelectedClip].Tags, Anim::ClipTag::TurnRight)))
                {
                    sawTurnClip = true;
                }
            }
            const float bodyDegrees{InOutApp.Movement.Yaw * DegreesPerRadian};
            const float upperDegrees{InOutApp.Movement.UpperBodyYaw * DegreesPerRadian};
            // 角色实际朝向 = 身体 + 头/腰 twist：这才是“看相机”的角。
            const float facingDegrees{std::remainder(bodyDegrees + upperDegrees, 360.0F)};
            const float facingError{std::fabs(std::remainder(facingDegrees - degrees, 360.0F))};
            // 原地转身不允许把身体推走：接触点随身体转时如果有净摩擦，融合档会漂。
            const Math::Vec3 moved{InOutApp.Movement.Position - startPosition};
            const float drift{glm::length(Math::Vec3{moved.x, 0.0F, moved.z})};
            float headYawDegrees{0.0F};
            float pelvisYawDegrees{0.0F};
            Anim::Pose probePose{InOutApp.DisplayPose};
            if (probePose.IsValid(skeleton.Joints.size()))
            {
                probePose.ComputeGlobals(skeleton);
                std::int32_t head{FindJointAny(skeleton, {"Head", "head", "head_01", "neck_01"})};
                std::int32_t pelvis{skeleton.FindJoint("pelvis")};
                if (pelvis < 0)
                {
                    pelvis = skeleton.FindJoint("spine_01");
                }
                if ((head >= 0) && (pelvis >= 0))
                {
                    const Anim::Vec3 headForward{
                        Anim::Rotate(probePose.JointRotation(head), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    const Anim::Vec3 pelvisForward{
                        Anim::Rotate(probePose.JointRotation(pelvis), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    headYawDegrees = Anim::YawFromDirection(headForward) * DegreesPerRadian;
                    pelvisYawDegrees = Anim::YawFromDirection(pelvisForward) * DegreesPerRadian;
                }
            }
            std::printf("TURN_PROBE angle=%.0f bodyYaw=%.1f upperYaw=%.1f headYaw=%.1f pelvisYaw=%.1f "
                        "turnClip=%u footSlide=%.3f twist=%.1f jointStep=%.3f kneeAccel=%.1f ankleAccel=%.1f "
                        "reversals=%u lockChanges=%u pivot=%u pivotSpeed=%.3f pivotKnee=%.3f "
                        "displayKnee=%.3f displayStep=%.3f drift=%.3f startTick=%u upperStart=%u kneeFrame=%u "
                        "kneeClip=%s\n",
                        degrees,
                        static_cast<double>(bodyDegrees),
                        static_cast<double>(upperDegrees),
                        static_cast<double>(headYawDegrees),
                        static_cast<double>(pelvisYawDegrees),
                        sawTurnClip ? 1U : 0U,
                        static_cast<double>(maxSupportFootSlide),
                        static_cast<double>(maxTwist),
                        static_cast<double>(motion.MaxJointStepMeters),
                        static_cast<double>(maxKneeAccel),
                        static_cast<double>(maxAnkleAccel),
                        jitterReversals,
                        footLockChanges,
                        sawPivot ? 1U : 0U,
                        static_cast<double>(maxPivotFootSpeed),
                        static_cast<double>(maxPivotKneeLateral),
                        static_cast<double>(maxDisplayKneeLateral),
                        static_cast<double>(maxDisplayJointStep),
                        static_cast<double>(drift),
                        firstTurnTick,
                        firstUpperTick,
                        maxKneeAccelFrame,
                        (maxKneeAccelClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
                            ? InOutApp.MotionRuntime.GetDatabase().Clips[maxKneeAccelClip].Name.c_str()
                            : "?");
            if (InOutApp.Settings.TraceMm && (maxSupportFootSlide > 0.10F))
            {
                const Anim::MotionDatabase& slideDatabase{InOutApp.MotionRuntime.GetDatabase()};
                std::printf("TURN_SLIDE_PEAK angle=%.0f frame=%u clip=%s slide=%.3f\n",
                            degrees,
                            maxSupportFootSlideFrame,
                            (maxSupportFootSlideClip < slideDatabase.Clips.size())
                                ? slideDatabase.Clips[maxSupportFootSlideClip].Name.c_str()
                                : "?",
                            static_cast<double>(maxSupportFootSlide));
            }
            const bool smallTurn{(degrees <= 45.0F)};
            if (smallTurn)
            {
                // 小角度只扭上半身：身体 yaw 必须是 0（否则就是整只脚在地上扫），
                // 头/腰要把目标角覆盖掉，且不能超过 45° 上限。
                if ((std::fabs(bodyDegrees) > 3.0F) || (std::fabs(upperDegrees) < (degrees * 0.80F)) || sawTurnClip)
                {
                    std::printf("TURN_SMALL_FAIL angle=%.0f body=%.1f upper=%.1f clip=%u\n",
                                degrees,
                                static_cast<double>(bodyDegrees),
                                static_cast<double>(upperDegrees),
                                sawTurnClip ? 1U : 0U);
                    ok = false;
                }
                // 身体不转、腿不动：支撑脚不允许在地面上有可见滑移。
                if (maxSupportFootSlide > 0.12F)
                {
                    std::printf(
                        "TURN_SLIDE_FAIL angle=%.0f slide=%.3f\n", degrees, static_cast<double>(maxSupportFootSlide));
                    ok = false;
                }
            }
            else
            {
                if (!sawTurnClip)
                {
                    std::printf("TURN_CLIP_FAIL angle=%.0f\n", degrees);
                    ok = false;
                }
                // 身体 + 头/腰必须把剩余角吃掉；差 >7° 说明片段/上限选择让角色没看住相机。
                if (facingError > 7.0F)
                {
                    std::printf("TURN_FACING_FAIL angle=%.0f facing=%.1f error=%.1f\n",
                                degrees,
                                static_cast<double>(facingDegrees),
                                static_cast<double>(facingError));
                    ok = false;
                }
                // 身体转动必须来自 authored 片段，不能靠控制器原地拧：支撑脚滑移按
                // 片段 pivot 的实测上界给（Turn180 的脚掌 pivot 比 Turn90 大）。
                // `--no-rm-turn` 是非默认 fallback：片段没有 root yaw，身体由控制器按
                // 片段速率补，片尾混回 Idle 时脚会有一次可见回弹，不作为质量门禁。
                const float slideLimit{InOptions.NoRootMotionTurns ? 12.0F : 1.60F};
                if (maxSupportFootSlide > slideLimit)
                {
                    std::printf(
                        "TURN_SLIDE_FAIL angle=%.0f slide=%.3f\n", degrees, static_cast<double>(maxSupportFootSlide));
                    ok = false;
                }
            }
            // 原地转身不能改变水平位置（融合档里脚随身体扫过时若产生净摩擦，身体会被推走）。
            if (drift > 0.20F)
            {
                std::printf("TURN_DRIFT_FAIL angle=%.0f drift=%.3f\n", degrees, static_cast<double>(drift));
                ok = false;
            }
            if (maxTwist > TwistLimitDegrees)
            {
                std::printf("TURN_TWIST_FAIL angle=%.0f twist=%.1f limit=%.1f\n",
                            degrees,
                            static_cast<double>(maxTwist),
                            static_cast<double>(TwistLimitDegrees));
                ok = false;
            }
            if ((degrees > 45.0F) && (footLockChanges > 0U))
            {
                // Turn 期间不应再开脚锁 IK；一旦相位切换重新出现，腿部抖动会回来。
                ok = false;
            }
            // Turn180 的 authored 膝横向约 0.157 m；只要 >133° 就会走这条片段。
            const float displayKneeLimit{(degrees > 133.0F) ? 0.18F : 0.14F};
            if ((degrees > 45.0F) && (maxDisplayKneeLateral > displayKneeLimit))
            {
                std::printf("TURN_DISPLAY_KNEE_FAIL angle=%.0f lateral=%.3f limit=%.3f\n",
                            degrees,
                            static_cast<double>(maxDisplayKneeLateral),
                            static_cast<double>(displayKneeLimit));
                ok = false;
            }
        }
        // 慢速拖拽相机：转身请求必须在“相机慢慢转”的路径上也能起片段，不能靠控制器
        // 以 2.5 rad/s 直接拧身体（那就是整只脚在地上扫弧的来源）。
        for (const float degrees : {30.0F, 120.0F, 180.0F})
        {
            InOutApp.Movement = LabMoveState{};
            ResetPivot(InOutApp);
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, false));
            Scene::Camera camera{};
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
            bool sawTurn{false};
            const Anim::Skeleton& skeleton{InOutApp.MotionAssets.Skeleton};
            float maxSupportFootSlide{0.0F};
            std::int32_t lastPlantedFoot{-1};
            Anim::Vec3 previousPlantedWorld{};
            // UAL 的 Turn90/180 片段是 2.0 s / 1.67 s：慢速拖拽 + 片段需要 >4 s 窗口。
            for (std::uint32_t frame{0U}; frame < 360U; ++frame)
            {
                const float target{degrees * (Pi / 180.0F) * std::min(1.0F, static_cast<float>(frame) / 120.0F)};
                camera.SetOrbitAngles(-(target + (Pi * 0.5F)), 0.0F);
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), deltaSeconds, moveConfig);
                const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
                if ((InOutApp.MotionReport.SelectedClip < database.Clips.size()) &&
                    (Anim::HasTag(database.Clips[InOutApp.MotionReport.SelectedClip].Tags, Anim::ClipTag::TurnLeft) ||
                     Anim::HasTag(database.Clips[InOutApp.MotionReport.SelectedClip].Tags, Anim::ClipTag::TurnRight)))
                {
                    sawTurn = true;
                }
                const Anim::Quat bodyYaw{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
                const Anim::Vec3 bodyPosition{
                    InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z};
                std::int32_t lowestFoot{-1};
                float lowestY{std::numeric_limits<float>::max()};
                Anim::Vec3 lowestWorld{};
                for (std::uint32_t foot{0U}; (foot < InOutApp.MotionReport.FootCount) && (foot < skeleton.Feet.size());
                     ++foot)
                {
                    const Anim::Vec3 local{FootContactPoint(InOutApp.DisplayPose, skeleton.Feet[foot])};
                    if (local.Y < lowestY)
                    {
                        lowestY = local.Y;
                        lowestFoot = static_cast<std::int32_t>(foot);
                        lowestWorld = bodyPosition + Anim::Rotate(bodyYaw, local);
                    }
                }
                const bool stable{!InOutApp.MotionReport.TransitionActive &&
                                  (InOutApp.MotionReport.TransitionWeight <= 0.01F)};
                if ((lowestFoot >= 0) && stable && (lowestFoot == lastPlantedFoot))
                {
                    maxSupportFootSlide =
                        std::max(maxSupportFootSlide, Anim::Length(lowestWorld - previousPlantedWorld) / deltaSeconds);
                }
                if (lowestFoot >= 0)
                {
                    lastPlantedFoot = lowestFoot;
                    previousPlantedWorld = lowestWorld;
                }
                else
                {
                    lastPlantedFoot = -1;
                }
                if (InOutApp.Settings.TraceMm && (frame % 5U) == 0U)
                {
                    const char* traceClip{(InOutApp.MotionReport.SelectedClip < database.Clips.size())
                                              ? database.Clips[InOutApp.MotionReport.SelectedClip].Name.c_str()
                                              : "?"};
                    std::printf("TURN_SLOW_T f=%u clip=%s t=%.2f dur=%.2f trans=%.2f active=%u timer=%.2f "
                                "body=%.1f view=%.1f upper=%.1f\n",
                                frame,
                                traceClip,
                                static_cast<double>(InOutApp.MotionReport.FrameTime),
                                static_cast<double>(database.Clips[InOutApp.MotionReport.SelectedClip].Duration),
                                static_cast<double>(InOutApp.MotionReport.TransitionWeight),
                                InOutApp.Movement.TurnActive ? 1U : 0U,
                                static_cast<double>(InOutApp.Movement.TurnRequestTimer),
                                static_cast<double>(InOutApp.Movement.Yaw * DegreesPerRadian),
                                static_cast<double>(target * DegreesPerRadian),
                                static_cast<double>(InOutApp.Movement.UpperBodyYaw * DegreesPerRadian));
                }
            }
            const float body{InOutApp.Movement.Yaw * DegreesPerRadian};
            const float upper{InOutApp.Movement.UpperBodyYaw * DegreesPerRadian};
            const float facing{std::remainder(body + upper, 360.0F)};
            const float facingError{std::fabs(std::remainder(facing - degrees, 360.0F))};
            std::printf("TURN_SLOW angle=%.0f bodyYaw=%.1f upperYaw=%.1f turnClip=%u slide=%.3f facingError=%.1f\n",
                        degrees,
                        static_cast<double>(body),
                        static_cast<double>(upper),
                        sawTurn ? 1U : 0U,
                        static_cast<double>(maxSupportFootSlide),
                        static_cast<double>(facingError));
            if (degrees <= 45.0F)
            {
                if ((std::fabs(body) > 3.0F) || (std::fabs(upper) < (degrees * 0.80F)))
                {
                    ok = false;
                }
            }
            else if (facingError > 8.0F)
            {
                ok = false;
            }
        }
        {
            // 重定向：先请求 180°，转到一半把相机收回到 45°。片段按 authored 节奏播完，
            // 剩余角由头/腰或下一段转身消化；最终必须停住并看住相机，不能卡在 Turn 里。
            InOutApp.Movement = LabMoveState{};
            ResetPivot(InOutApp);
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, false));
            Scene::Camera camera{};
            camera.SetOrbitAngles(-(Pi + (Pi * 0.5F)), 0.0F);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
            for (std::uint32_t frame{0U}; frame < 30U; ++frame)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), deltaSeconds, moveConfig);
            }
            camera.SetOrbitAngles(-((Pi * 0.25F) + (Pi * 0.5F)), 0.0F);
            for (std::uint32_t frame{0U}; frame < 360U; ++frame)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), deltaSeconds, moveConfig);
            }
            const float body{InOutApp.Movement.Yaw * DegreesPerRadian};
            const float upper{InOutApp.Movement.UpperBodyYaw * DegreesPerRadian};
            const float facing{std::remainder(body + upper, 360.0F)};
            const float facingError{std::fabs(std::remainder(facing - 45.0F, 360.0F))};
            const bool retargetOk{!InOutApp.Movement.TurnActive && (facingError <= 8.0F)};
            std::printf("TURN_RETARGET bodyYaw=%.1f upperYaw=%.1f facing=%.1f active=%u ok=%u\n",
                        static_cast<double>(body),
                        static_cast<double>(upper),
                        static_cast<double>(facing),
                        InOutApp.Movement.TurnActive ? 1U : 0U,
                        retargetOk ? 1U : 0U);
            if (!retargetOk)
            {
                ok = false;
            }
        }
        std::puts(ok ? "TURN_PROBE_OK" : "TURN_PROBE_FAIL");
        return ok;
    }

    // ===== 地形测试体系 =====
    // 测试场（TestScene::BuildCourse）把墙、低障碍、楼梯、坡、高台与窄梁摆在同一张平面图上。
    // 探针从 CourseLayout 的锚点进入每个分区，按住 W 走固定 tick，再按布局里的高度与坡度
    // 断言实际位移与支撑面。布局只有一份：改地形时断言跟着改，不会出现“地形改了、探针还
    // 按旧高度验证”的静默漂移。

    /** 一次地形直行的采样结果。 */

    [[nodiscard]] bool RunHeadless(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        const std::uint32_t frames{(InOptions.FrameLimit > 0) ? static_cast<std::uint32_t>(InOptions.FrameLimit)
                                                              : 600U};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Position = InOptions.Spawn;
        SnapSpawnToGround(InOutApp);
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        ResetPivot(InOutApp);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);

        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        const Math::Vec3 startPosition{InOutApp.Movement.Position};
        const std::chrono::steady_clock::time_point tickStart{std::chrono::steady_clock::now()};
        for (std::uint32_t frame{0U}; frame < frames; ++frame)
        {
            TickLab(
                InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), InOptions.FixedDeltaSeconds, moveConfig);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        }

        const std::chrono::steady_clock::time_point tickEnd{std::chrono::steady_clock::now()};
        const double tickMicroseconds{
            static_cast<double>(std::chrono::duration_cast<std::chrono::microseconds>(tickEnd - tickStart).count()) /
            static_cast<double>(std::max(1U, frames))};
        const float distance{glm::length(Math::Vec3{
            InOutApp.Movement.Position.x - startPosition.x, 0.0F, InOutApp.Movement.Position.z - startPosition.z})};
        bool ok{true};
        if (!InOutApp.MotionMatchingReady)
        {
            std::printf("HEADLESS_FAIL mmReady=0\n");
            ok = false;
        }
        else if (InOutApp.MotionReport.EvaluatedFrames == 0U)
        {
            std::printf("HEADLESS_FAIL evaluated=0\n");
            ok = false;
        }
        if ((frames >= 10U) && (distance < 0.02F))
        {
            std::printf("HEADLESS_FAIL distance=%.4f\n", static_cast<double>(distance));
            ok = false;
        }
        std::printf("ANIM_HEADLESS mode=%s frames=%u clip=%s time=%.3f pos=(%.2f,%.2f,%.2f) yaw=%.2f "
                    "distance=%.3f mmReady=%u evaluated=%u tickUs=%.1f\n",
                    "mm",
                    frames,
                    CurrentClipName(InOutApp),
                    static_cast<double>(InOutApp.Player.GetTime()),
                    static_cast<double>(InOutApp.Movement.Position.x),
                    static_cast<double>(InOutApp.Movement.Position.y),
                    static_cast<double>(InOutApp.Movement.Position.z),
                    static_cast<double>(InOutApp.Movement.Yaw),
                    static_cast<double>(distance),
                    InOutApp.MotionMatchingReady ? 1U : 0U,
                    InOutApp.MotionReport.EvaluatedFrames,
                    tickMicroseconds);
        std::printf("%s\n", ok ? "HEADLESS_OK" : "HEADLESS_FAIL");
        return ok;
    }

    /** @brief Jog 后退对齐诊断：身体速度、RM 距离、片段与支撑脚滑移。 */
    [[nodiscard]] bool RunJogBackwardProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float DeltaSeconds{1.0F / 60.0F};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 view{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(view.x, view.z);
        InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
        InOutApp.Movement.ControlValid = true;
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, false));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        (void)ConfigureContinuousLocomotion(InOutApp, true, true);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_S] = true;
        keys[SDL_SCANCODE_LSHIFT] = true;
        for (std::uint32_t index{0U}; index < 180U; ++index)
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        }
        const auto& clips{InOutApp.MotionRuntime.GetDatabase().Clips};
        const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
        const char* clip{(selected < clips.size()) ? clips[selected].Name.c_str() : "?"};
        const float authored{(selected < clips.size()) ? clips[selected].AuthoredSpeedMps : 0.0F};
        const float speed{glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
        std::printf("JOG_BACK speed=%.2f authored=%.2f clip=%s root=%.2f slip=%.2f foot=%.2f playback=%.3f\n",
                    static_cast<double>(speed),
                    static_cast<double>(authored),
                    clip,
                    static_cast<double>(InOutApp.Movement.RootDistanceMps),
                    static_cast<double>(InOutApp.Kernel.FootWorldSlipMps),
                    static_cast<double>(InOutApp.Kernel.LastSpeedMps),
                    static_cast<double>(InOutApp.MotionReport.PlaybackScale));
        const bool ok{(speed > 0.50F) && (std::strstr(clip, "Bwd") != nullptr)};
        std::printf("%s\n", ok ? "JOG_BACK_OK" : "JOG_BACK_FAIL");
        return ok;
    }

}  // namespace Cbl::Demo::AnimationLab
// 相机竖直跟随是纯数学探针，不需要 LabApp/资产；放在文件末尾避免打断主探针。
namespace Cbl::Demo::AnimationLab
{

    [[nodiscard]] bool RunCameraFollowProbe() noexcept
    {
        constexpr float Dt{1.0F / 60.0F};
        constexpr float MaxAllowedStep{0.07F};
        struct Scenario
        {
            const char* Name;
            float StartY;
            float TargetY;
            float SettleLimit;
        };
        constexpr std::array<Scenario, 3> Scenarios{{
            {"stair_up", 1.0F, 1.18F, 0.01F},
            {"stair_down", 1.18F, 1.0F, 0.01F},
            {"platform_drop", 1.2F, 0.0F, 0.06F},
        }};

        bool ok{true};
        for (const Scenario& scenario : Scenarios)
        {
            Scene::CameraFollowState state{};
            Math::Vec3 target{0.0F, scenario.StartY, 0.0F};
            Math::Vec3 followed{Scene::SmoothFollowTarget(state, target, Dt)};
            float previous{followed.y};
            target.y = scenario.TargetY;
            float maxStep{0.0F};
            float settleError{0.0F};
            bool overshoot{false};
            for (int32_t tick{0}; tick < 120; ++tick)
            {
                followed = Scene::SmoothFollowTarget(state, target, Dt);
                const float step{std::fabs(followed.y - previous)};
                maxStep = std::max(maxStep, step);
                previous = followed.y;
                if (tick == 29)
                {
                    settleError = std::fabs(followed.y - scenario.TargetY);
                }
                if ((scenario.TargetY > scenario.StartY) && (followed.y > (scenario.TargetY + 1.0e-4F)))
                {
                    overshoot = true;
                }
                if ((scenario.TargetY < scenario.StartY) && (followed.y < (scenario.TargetY - 1.0e-4F)))
                {
                    overshoot = true;
                }
            }
            const bool scenarioOk{(maxStep <= MaxAllowedStep) && (settleError <= scenario.SettleLimit) && !overshoot};
            ok = ok && scenarioOk;
            std::printf("CAMERA_FOLLOW %s start=%.3f target=%.3f maxStep=%.4f settle=%.4f overshoot=%u %s\n",
                        scenario.Name,
                        static_cast<double>(scenario.StartY),
                        static_cast<double>(scenario.TargetY),
                        static_cast<double>(maxStep),
                        static_cast<double>(settleError),
                        overshoot ? 1U : 0U,
                        scenarioOk ? "PASS" : "FAIL");
        }
        std::printf("CAMERA_FOLLOW_PROBE %s\n", ok ? "OK" : "FAIL");
        return ok;
    }
}  // namespace Cbl::Demo::AnimationLab

namespace Cbl::Demo
{
}  // namespace Cbl::Demo
