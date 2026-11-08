// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AnimationLabMain.cpp
 * @brief 动画 Lab 的可视化壳：窗口、渲染、命令行、资产加载与交互循环。
 *
 * 仿真、探针与查询分别位于 Lab/ 下的独立翻译单元；本文件只保留可视化与
 * 进程入口，避免 7000 行单文件继续膨胀。
 */

#include <Demo/Animation/AnimationPlayer.h>
#include <Demo/Animation/MotionAdapter.h>
#include <Demo/Asset/GltfLoader.h>
#include <Demo/Kit/Core/Screenshot.h>
#include <Demo/Kit/Core/Window.h>
#include <Demo/Kit/Debug/DebugDraw.h>
#include <Demo/Kit/Math/Types.h>
#include <Demo/Kit/Render/SceneRenderer.h>
#include <Demo/Kit/Render/SkinnedModel.h>
#include <Demo/Kit/Scene/Camera.h>
#include <Demo/Kit/Scene/TestCourse.h>
#include <Demo/Kit/Scene/TestScene.h>

#include <Animation/Runtime.h>

#include <SDL3/SDL.h>
#include <glad/glad.h>
#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include <AnimationLab/Lab/LabRecording.h>
#include <AnimationLab/Lab/LabState.h>

#include <AnimationLab/Lab/LabInternal.h>
#include <AnimationLab/Lab/LabProbes.h>

namespace Cbl::Demo::AnimationLab
{
    namespace Anim = Cbl::Anim;
    namespace Asset = Cbl::Demo::Asset;
    namespace HostAnim = Cbl::Demo::Animation;
    namespace Core = Cbl::Demo::Core;
    namespace Debug = Cbl::Demo::Debug;
    namespace Math = Cbl::Demo::Math;
    namespace Render = Cbl::Demo::Render;
    namespace Scene = Cbl::Demo::Scene;

    namespace
    {
        void DrawFootGrounding(Debug::DebugDraw& InOutDraw, const FootGroundingDebug& InDebug) noexcept
        {
            constexpr Math::Vec3 StanceColor{0.20F, 0.95F, 0.35F};
            constexpr Math::Vec3 SwingColor{1.00F, 0.72F, 0.20F};
            constexpr Math::Vec3 ClampColor{1.00F, 0.25F, 0.20F};
            constexpr Math::Vec3 SurfaceColor{0.35F, 0.75F, 1.00F};
            for (std::uint32_t foot{0U}; foot < InDebug.FootCount; ++foot)
            {
                const bool clamped{HasFlag(InDebug.Flags[foot], FootGroundingFlag::IkClamped) ||
                                   HasFlag(InDebug.Flags[foot], FootGroundingFlag::Unreachable)};
                const Math::Vec3 color{
                    clamped ? ClampColor
                            : ((InDebug.Phase[foot] == FootGroundingPhase::Stance) ? StanceColor : SwingColor)};
                const Anim::Vec3 sole{InDebug.SoleWorld[foot]};
                const Anim::Vec3 target{InDebug.TargetWorld[foot]};
                const Math::Vec3 soleWorld{sole.X, sole.Y, sole.Z};
                const Math::Vec3 targetWorld{target.X, target.Y, target.Z};
                InOutDraw.AddLine(soleWorld, targetWorld, color);
                InOutDraw.AddCross(targetWorld, 0.05F, color);
                if (HasFlag(InDebug.Flags[foot], FootGroundingFlag::HasSurface))
                {
                    const Anim::Vec3 surface{InDebug.SurfacePoint[foot]};
                    const Anim::Vec3 normal{InDebug.SurfaceNormal[foot]};
                    const Math::Vec3 surfaceWorld{surface.X, surface.Y, surface.Z};
                    InOutDraw.AddLine(targetWorld, surfaceWorld, SurfaceColor);
                    InOutDraw.AddArrow(surfaceWorld,
                                       surfaceWorld + Math::Vec3{normal.X, normal.Y, normal.Z} * 0.15F,
                                       SurfaceColor,
                                       0.03F);
                }
            }
        }

        void DrawMotionTrajectory(Debug::DebugDraw& InOutDraw,
                                  const Anim::MotionQuery& InQuery,
                                  const Anim::MotionReport& InReport,
                                  const Anim::MotionDatabase& InDatabase,
                                  const Anim::TrajectoryPredictionResult& InPrediction) noexcept
        {
            const Math::Vec3 origin{InQuery.Position.X, InQuery.Position.Y + 0.04F, InQuery.Position.Z};
            const glm::mat3 yawMatrix{glm::mat3_cast(glm::angleAxis(InQuery.Yaw, Math::Vec3{0.0F, 1.0F, 0.0F}))};
            // 起点保持在角色脚下；路径随距离向侧面渐移，避免相机在正后方时整条线被身体挡住。
            constexpr float DebugLateralOffset{0.55F};
            const Math::Vec3 lateralAxis{yawMatrix * Math::Vec3{1.0F, 0.0F, 0.0F}};
            // 预测采样带地形高度：斜坡上把线段画在坡面之上，而不是埋进地面。
            const auto toWorld =
                [&yawMatrix, &origin, &lateralAxis](float InX, float InZ, float InHeight, float InLateral)
            {
                const Math::Vec3 offset{yawMatrix * Math::Vec3{InX, 0.0F, InZ}};
                const Math::Vec3 lateral{lateralAxis * InLateral};
                return Math::Vec3{origin.x + offset.x + lateral.x, InHeight + 0.04F, origin.z + offset.z + lateral.z};
            };

            constexpr Math::Vec3 QueryColor{0.15F, 0.85F, 1.0F};
            constexpr Math::Vec3 ContactColor{1.0F, 0.24F, 0.18F};
            Math::Vec3 previous{origin};
            if (const Anim::MotionFrame* frame{InDatabase.GetFrame(InReport.SelectedFrame)}; frame != nullptr)
            {
                constexpr Math::Vec3 CandidateColor{1.0F, 0.72F, 0.12F};
                previous = origin;
                for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
                {
                    const Math::Vec3 point{toWorld(frame->Features[(sample * 2U) + 0U],
                                                   frame->Features[(sample * 2U) + 1U],
                                                   InQuery.Position.Y,
                                                   DebugLateralOffset)};
                    InOutDraw.AddArrow(previous, point, CandidateColor, 0.04F);
                    InOutDraw.AddCross(point, 0.035F, CandidateColor);
                    previous = point;
                }
            }
            // 先画候选、再画查询：候选轨迹（橙）与蓝色预测线重合时，蓝色必须在上层。
            previous = origin;
            // 首个特征采样在 0.2 s；补画此前的实际积分点，避免高速转向时把弧线画成弦。
            for (std::uint32_t lead{0U}; lead < Anim::TrajectoryLeadInSampleCount; ++lead)
            {
                const float lateral{DebugLateralOffset * (static_cast<float>(lead + 1U) /
                                                          static_cast<float>(Anim::TrajectoryLeadInSampleCount + 1U))};
                const Math::Vec3 point{toWorld(InPrediction.LeadInPositions[lead].X,
                                               InPrediction.LeadInPositions[lead].Y,
                                               InPrediction.LeadInHeights[lead],
                                               lateral)};
                const bool contact{Anim::HasFlag(InPrediction.LeadInFlags[lead], Anim::TrajectorySampleFlag::Contact)};
                const Math::Vec3 color{contact ? ContactColor : QueryColor};
                InOutDraw.AddArrow(previous, point, color, contact ? 0.06F : 0.05F);
                InOutDraw.AddCross(point, contact ? 0.065F : 0.04F, color);
                previous = point;
            }
            bool firstContactDrawn{false};
            for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
            {
                const Math::Vec3 point{toWorld(InQuery.Trajectory[sample].Position.X,
                                               InQuery.Trajectory[sample].Position.Y,
                                               InPrediction.SampleHeights[sample],
                                               DebugLateralOffset)};
                // 接触段用红色：位置已被障碍物截断/沿墙滑动，不再是自由预测。
                const bool contact{Anim::HasFlag(InPrediction.Flags[sample], Anim::TrajectorySampleFlag::Contact)};
                const Math::Vec3 color{contact ? ContactColor : QueryColor};
                InOutDraw.AddArrow(previous, point, color, contact ? 0.06F : 0.05F);
                InOutDraw.AddCross(point, contact ? 0.065F : 0.04F, color);
                if (contact && !firstContactDrawn)
                {
                    // 首次接触加一根竖向标记，截图里能直接看出“预测在这里被挡住”。
                    InOutDraw.AddLine(point, point + Math::Vec3{0.0F, 0.30F, 0.0F}, ContactColor);
                    firstContactDrawn = true;
                }
                previous = point;
            }
        }

        void PrintUsage() noexcept
        {
            std::printf("CBLAnimationLab: motion matching animation lab\n"
                        "  --model PATH\n"
                        "  --supplement PATH\n"
                        "  --no-supplement\n"
                        "  --headless\n"
                        "  --frames N\n"
                        "  --hidden\n"
                        "  --monkey\n"
                        "  --steady\n"
                        "  --stop-probe\n"
                        "  --start-probe\n"
                        "  --transition-probe\n"
                        "  --run-probe / --sprint-probe (W walk -> Shift+W / Shift+A run -> release Shift/W)\n"
                        "  --crossfade (compare legacy source/target crossfade)\n"
                        "  --camera-freeze (freeze the control frame during over-speed camera spins; check mode)\n"
                        "  --camera-follow-probe (verify smoothed camera follow on stair steps/deep drops)\n"
                        "  --camera-steer (legacy: continuous steering is now the default)\n"
                        "  --camera-spin-probe\n"
                        "  --fore-aft-probe\n"
                        "  --continuous-probe\n"
                        "  --native-8-probe\n"
                        "  --opposite-probe\n"
                        "  --keyboard-8way-probe (keyboard W->WA->W->WD gate)\n"
                        "  --no-continuous (single-clip MM; default is 8-way continuous blend)\n"
                        "  --cost-probe\n"
                        "  --spin\n"
                        "  --turn-probe\n"
                        "  --turn-move-probe\n"
                        "  --reverse-probe\n"
                        "  --replay PATH (replay a recorded input CSV)\n"
                        "  --record-selftest\n"
                        "  --pivot-lock\n"
                        "  --no-pivot-lock\n"
                        "  --auto-walk\n"
                        "  --auto-sprint (hold W+Shift to inspect Run/Jog loop; legacy name)\n"
                        "  --auto-move-turn (hold W and pan the camera to inspect moving turns)\n"
                        "  --auto-spin\n"
                        "  --auto-turn\n"
                        "  --rm (requires --mm)\n"
                        "  --no-rm-turn\n"
                        "  --scene flat|full|course (interactive default: course)\n"
                        "  --terrain-probe (walk every course zone; forces course when --scene is unset)\n"
                        "  --prediction-probe (wall stop/slide + 0.45 m block; requires --mm)\n"
                        "  --diagonal (native 8-way Walk search; default)\n"
                        "  --no-diagonal (4-cardinal Walk search A/B)\n"
                        "  --seed N\n"
                        "  --spawn X,Z (start position; default 0,0)\n"
                        "  --move-turn-rate RAD (moving turn rate for small corrections; default 2.5)\n"
                        "  --fast-turn-rate RAD (moving turn rate for large turns; default 6.0)\n"
                        "  --cam-yaw RAD (orbit eye azimuth; default 3.0)\n"
                        "  --cam-pitch RAD (orbit eye elevation; default 0.28)\n"
                        "  --cam-distance M (orbit distance; default 5.5)\n"
                        "  --no-mm\n"
                        "  --no-trajectory\n"
                        "  --no-foot-grounding\n"
                        "  --foot-debug\n"
                        "  --fixed-control-yaw <rad> (debug side view)\n"
                        "  --fixed-dt 0.0166667\n"
                        "  --screenshot PATH\n");
        }

        [[nodiscard]] bool ParseOptions(int argc, char** argv, Options& OutOptions) noexcept
        {
            for (int index{1}; index < argc; ++index)
            {
                const char* argument{argv[index]};
                if ((std::strcmp(argument, "--model") == 0) && ((index + 1) < argc))
                {
                    OutOptions.ModelPath = argv[++index];
                    continue;
                }
                if ((std::strcmp(argument, "--supplement") == 0) && ((index + 1) < argc))
                {
                    OutOptions.SupplementPath = argv[++index];
                    continue;
                }
                if (std::strcmp(argument, "--no-supplement") == 0)
                {
                    OutOptions.NoSupplement = true;
                    continue;
                }
                if ((std::strcmp(argument, "--fixed-dt") == 0) && ((index + 1) < argc))
                {
                    OutOptions.FixedDeltaSeconds = static_cast<float>(std::atof(argv[++index]));
                    if (!(OutOptions.FixedDeltaSeconds > 0.0F))
                    {
                        return false;
                    }
                    continue;
                }
                if ((std::strcmp(argument, "--frames") == 0) && ((index + 1) < argc))
                {
                    OutOptions.FrameLimit = std::max(0, std::atoi(argv[++index]));
                    continue;
                }
                if ((std::strcmp(argument, "--screenshot") == 0) && ((index + 1) < argc))
                {
                    OutOptions.ScreenshotPath = argv[++index];
                    continue;
                }
                if (std::strcmp(argument, "--headless") == 0)
                {
                    OutOptions.Headless = true;
                    continue;
                }
                if (std::strcmp(argument, "--hidden") == 0)
                {
                    OutOptions.Hidden = true;
                    continue;
                }
                if (std::strcmp(argument, "--monkey") == 0)
                {
                    OutOptions.Monkey = true;
                    continue;
                }
                if (std::strcmp(argument, "--steady") == 0)
                {
                    OutOptions.Steady = true;
                    continue;
                }
                if (std::strcmp(argument, "--stop-probe") == 0)
                {
                    OutOptions.StopProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--start-probe") == 0)
                {
                    OutOptions.StartProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--transition-probe") == 0)
                {
                    OutOptions.TransitionProbe = true;
                    continue;
                }
                if ((std::strcmp(argument, "--sprint-probe") == 0) || (std::strcmp(argument, "--run-probe") == 0))
                {
                    OutOptions.SprintProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--crossfade") == 0)
                {
                    OutOptions.CrossfadeTransition = true;
                    continue;
                }
                if (std::strcmp(argument, "--camera-steer") == 0)
                {
                    // 历史选项：持续转向从 2026-11 起是默认行为。保留解析以免旧脚本报错。
                    continue;
                }
                if (std::strcmp(argument, "--camera-freeze") == 0)
                {
                    OutOptions.CameraFreeze = true;
                    continue;
                }
                if (std::strcmp(argument, "--camera-spin-probe") == 0)
                {
                    OutOptions.CameraSpinProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--camera-follow-probe") == 0)
                {
                    OutOptions.CameraFollowProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--fore-aft-probe") == 0)
                {
                    OutOptions.ForeAftProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--continuous-probe") == 0)
                {
                    OutOptions.ContinuousProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--native-8-probe") == 0)
                {
                    OutOptions.Native8Probe = true;
                    continue;
                }
                if (std::strcmp(argument, "--opposite-probe") == 0)
                {
                    OutOptions.OppositeProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--keyboard-8way-probe") == 0)
                {
                    OutOptions.Keyboard8WayProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--no-continuous") == 0)
                {
                    OutOptions.Continuous = false;
                    continue;
                }
                if (std::strcmp(argument, "--cost-probe") == 0)
                {
                    OutOptions.CostProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--auto-walk") == 0)
                {
                    OutOptions.AutoWalk = true;
                    continue;
                }
                if (std::strcmp(argument, "--auto-sprint") == 0)
                {
                    OutOptions.AutoSprint = true;
                    continue;
                }
                if (std::strcmp(argument, "--auto-move-turn") == 0)
                {
                    OutOptions.AutoMoveTurn = true;
                    continue;
                }
                if (std::strcmp(argument, "--spin") == 0)
                {
                    OutOptions.Spin = true;
                    continue;
                }
                if (std::strcmp(argument, "--turn-probe") == 0)
                {
                    OutOptions.TurnProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--turn-move-probe") == 0)
                {
                    OutOptions.MovingTurnProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--reverse-probe") == 0)
                {
                    OutOptions.ReverseProbe = true;
                    continue;
                }
                if ((std::strcmp(argument, "--replay") == 0) && ((index + 1) < argc))
                {
                    OutOptions.ReplayPath = argv[++index];
                    continue;
                }
                if (std::strcmp(argument, "--record-selftest") == 0)
                {
                    OutOptions.RecordSelfTest = true;
                    continue;
                }

                if (std::strcmp(argument, "--pivot-lock") == 0)
                {
                    OutOptions.PivotLock = true;
                    continue;
                }
                if (std::strcmp(argument, "--no-pivot-lock") == 0)
                {
                    OutOptions.PivotLock = false;
                    continue;
                }
                if (std::strcmp(argument, "--auto-spin") == 0)
                {
                    OutOptions.AutoSpin = true;
                    continue;
                }
                if (std::strcmp(argument, "--auto-turn") == 0)
                {
                    OutOptions.AutoTurn = true;
                    continue;
                }
                if (std::strcmp(argument, "--rm") == 0)
                {
                    OutOptions.RootMotionAssets = true;
                    continue;
                }
                if (std::strcmp(argument, "--no-rm-turn") == 0)
                {
                    OutOptions.NoRootMotionTurns = true;
                    continue;
                }
                if ((std::strcmp(argument, "--scene") == 0) && ((index + 1) < argc))
                {
                    const char* scene{argv[++index]};
                    if (std::strcmp(scene, "flat") == 0)
                    {
                        OutOptions.Scene = LabScene::Flat;
                    }
                    else if (std::strcmp(scene, "full") == 0)
                    {
                        OutOptions.Scene = LabScene::Full;
                    }
                    else if (std::strcmp(scene, "course") == 0)
                    {
                        OutOptions.Scene = LabScene::Course;
                    }
                    else
                    {
                        std::fprintf(stderr, "unknown scene: %s\n", scene);
                        return false;
                    }
                    OutOptions.SceneSpecified = true;
                    continue;
                }
                if (std::strcmp(argument, "--prediction-probe") == 0)
                {
                    OutOptions.PredictionProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--terrain-probe") == 0)
                {
                    OutOptions.TerrainProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--diagonal") == 0)
                {
                    OutOptions.DiagonalClips = true;
                    continue;
                }
                if (std::strcmp(argument, "--no-diagonal") == 0)
                {
                    OutOptions.DiagonalClips = false;
                    continue;
                }
                if (std::strcmp(argument, "--mm") == 0)
                {
                    OutOptions.MotionMatching = true;
                    continue;
                }
                if (std::strcmp(argument, "--no-mm") == 0)
                {
                    OutOptions.MotionMatching = false;
                    continue;
                }
                if (std::strcmp(argument, "--no-foot-grounding") == 0)
                {
                    OutOptions.FootGrounding = false;
                    continue;
                }
                if (std::strcmp(argument, "--foot-debug") == 0)
                {
                    OutOptions.DrawFootGrounding = true;
                    continue;
                }
                if (std::strcmp(argument, "--fixed-control-yaw") == 0)
                {
                    if ((index + 1) >= argc)
                    {
                        std::fprintf(stderr, "--fixed-control-yaw requires a value\n");
                        return false;
                    }
                    char* end{nullptr};
                    const float value{std::strtof(argv[++index], &end)};
                    if ((end == argv[index]) || !std::isfinite(value))
                    {
                        std::fprintf(stderr, "invalid --fixed-control-yaw\n");
                        return false;
                    }
                    OutOptions.FixedControlYaw = value;
                    OutOptions.FixedControlYawSet = true;
                    continue;
                }
                if (std::strcmp(argument, "--no-trajectory") == 0)
                {
                    OutOptions.DrawTrajectory = false;
                    continue;
                }
                if ((std::strcmp(argument, "--seed") == 0) && ((index + 1) < argc))
                {
                    OutOptions.Seed = static_cast<std::uint32_t>(std::max(1, std::atoi(argv[++index])));
                    continue;
                }
                if ((std::strcmp(argument, "--move-turn-rate") == 0) && ((index + 1) < argc))
                {
                    OutOptions.MoveTurnRate = static_cast<float>(std::atof(argv[++index]));
                    if (!(OutOptions.MoveTurnRate > 0.0F))
                    {
                        std::fprintf(stderr, "--move-turn-rate must be positive\n");
                        return false;
                    }
                    continue;
                }
                if ((std::strcmp(argument, "--fast-turn-rate") == 0) && ((index + 1) < argc))
                {
                    OutOptions.FastTurnRate = static_cast<float>(std::atof(argv[++index]));
                    if (!(OutOptions.FastTurnRate > 0.0F))
                    {
                        std::fprintf(stderr, "--fast-turn-rate must be positive\n");
                        return false;
                    }
                    continue;
                }
                if ((std::strcmp(argument, "--spawn") == 0) && ((index + 1) < argc))
                {
                    const char* value{argv[++index]};
                    float spawnX{0.0F};
                    float spawnZ{0.0F};
                    if (std::sscanf(value, "%f,%f", &spawnX, &spawnZ) != 2)
                    {
                        std::fprintf(stderr, "invalid --spawn (expected x,z): %s\n", value);
                        return false;
                    }
                    OutOptions.Spawn = Math::Vec3{spawnX, 0.0F, spawnZ};
                    continue;
                }
                if ((std::strcmp(argument, "--cam-yaw") == 0) && ((index + 1) < argc))
                {
                    OutOptions.CameraYaw = static_cast<float>(std::atof(argv[++index]));
                    continue;
                }
                if ((std::strcmp(argument, "--cam-pitch") == 0) && ((index + 1) < argc))
                {
                    OutOptions.CameraPitch = static_cast<float>(std::atof(argv[++index]));
                    continue;
                }
                if ((std::strcmp(argument, "--cam-distance") == 0) && ((index + 1) < argc))
                {
                    OutOptions.CameraDistance = static_cast<float>(std::atof(argv[++index]));
                    continue;
                }
                std::fprintf(stderr, "unknown argument: %s\n", argument);
                return false;
            }
            return true;
        }

        [[nodiscard]] std::string DefaultSecondaryModelPath(bool InRootMotion)
        {
            const char* fileName{InRootMotion ? "UAL2_RM.glb" : "UAL2.glb"};
#ifdef CBL_DEMO_ASSET_DIR
            return std::string{CBL_DEMO_ASSET_DIR} + "/UniversalAnimationLibrary2/" + fileName;
#else
            return std::string{"Demo/Assets/UniversalAnimationLibrary2/"} + fileName;
#endif
        }

        [[nodiscard]] bool FileExists(const char* InPath) noexcept
        {
            if (InPath == nullptr)
            {
                return false;
            }
            std::FILE* stream{std::fopen(InPath, "rb")};
            if (stream == nullptr)
            {
                return false;
            }
            (void)std::fclose(stream);
            return true;
        }

        /**
     * @brief 从数据库解析 8 个方向 Walk 循环，配置运行时连续方向混合。
     *
     * 方向约定：0=前，+45°=左前，+90°=左，+180°=后，-90°=右；与 UAL 的
     * Walk_Fwd/Fwd_L/.../Fwd_R 命名一致。缺失任一片段时关闭混合并打印。
     */

        [[nodiscard]] std::string ResolveModelPath(const Options& InOptions) noexcept
        {
            if (!InOptions.ModelPath.empty())
            {
                return InOptions.ModelPath;
            }
            const char* fileName{InOptions.RootMotionAssets ? "UAL1_RM.glb" : "UAL1.glb"};
#ifdef CBL_DEMO_ASSET_DIR
            return std::string{CBL_DEMO_ASSET_DIR} + "/UniversalAnimationLibrary/" + fileName;
#else
            return std::string{"Demo/Assets/UniversalAnimationLibrary/"} + fileName;
#endif
        }

        [[nodiscard]] std::string ResolveRootMotionTurnPath(const char* InDirectory, const char* InFileName) noexcept
        {
#ifdef CBL_DEMO_ASSET_DIR
            return std::string{CBL_DEMO_ASSET_DIR} + "/" + InDirectory + "/" + InFileName;
#else
            return std::string{"Demo/Assets/"} + InDirectory + "/" + InFileName;
#endif
        }

        /**
     * @brief 直接读取 UAL1，并把 UAL2 的 Walk/Turn 片段合并到同一骨架；不生成新资产。
     */

        [[nodiscard]] bool LoadLab(LabApp& InOutApp, const Options& InOptions) noexcept
        {
            InOutApp.RootMotionDriven = InOptions.RootMotionAssets;
            InOutApp.PivotLockEnabled = InOptions.PivotLock;
            InOutApp.SceneKind = InOptions.Scene;
            const std::string modelPath{ResolveModelPath(InOptions)};
            InOutApp.ModelPath = modelPath;
            if (!Asset::LoadGltf(modelPath.c_str(), InOutApp.Asset))
            {
                std::fprintf(stderr, "asset load failed: %s\n", modelPath.c_str());
                return false;
            }

            if (!InOptions.NoSupplement)
            {
                const std::string secondaryPath{InOptions.SupplementPath.empty()
                                                    ? DefaultSecondaryModelPath(InOptions.RootMotionAssets)
                                                    : InOptions.SupplementPath};
                if (FileExists(secondaryPath.c_str()))
                {
                    if (!Asset::LoadAnimationSupplement(secondaryPath.c_str(), InOutApp.Asset))
                    {
                        std::fprintf(stderr, "animation supplement load failed: %s\n", secondaryPath.c_str());
                    }
                    else
                    {
                        InOutApp.SupplementPath = secondaryPath;
                    }
                }
                else
                {
                    std::fprintf(stderr, "animation supplement missing: %s\n", secondaryPath.c_str());
                }
            }

            InOutApp.Animations = BuildAnimationSet(InOutApp.Asset);
            if ((InOutApp.Animations.Idle < 0) ||
                (static_cast<std::size_t>(InOutApp.Animations.Idle) >= InOutApp.Asset.Animations.size()))
            {
                std::fprintf(stderr, "asset has no Idle_Loop or Idle animation: %s\n", modelPath.c_str());
                return false;
            }

            // 片段分类只依赖资产名，加载时算一次；Tick 路径不再做字符串搜索。
            InOutApp.ClipMeta.assign(InOutApp.Asset.Animations.size(), LabClipMeta{});
            for (std::size_t index{0U}; index < InOutApp.Asset.Animations.size(); ++index)
            {
                const std::string& name{InOutApp.Asset.Animations[index].Name};
                LabClipMeta& meta{InOutApp.ClipMeta[index]};
                if (name.find("Turn180") != std::string::npos)
                {
                    meta.TurnClip = true;
                    meta.Turn180 = true;
                    meta.TurnRateRadPerSec = 1.88F;
                }
                else if (name.find("Turn90") != std::string::npos)
                {
                    meta.TurnClip = true;
                    meta.TurnRateRadPerSec = 0.79F;
                }
            }

            InOutApp.Player.Initialize(InOutApp.Asset);
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            InOutApp.Player.Evaluate(InOutApp.JointMatrices);
            switch (InOptions.Scene)
            {
                case LabScene::Full:
                    InOutApp.Scene.Build();
                    break;
                case LabScene::Course:
                    InOutApp.Scene.BuildCourse();
                    break;
                case LabScene::Flat:
                default:
                    InOutApp.Scene.BuildFlat();
                    break;
            }

            std::string motionError{};
            if (!HostAnim::BuildMotionAssets(InOutApp.Player, InOutApp.Asset, InOutApp.MotionAssets, motionError))
            {
                std::fprintf(stderr, "motion asset build failed: %s\n", motionError.c_str());
            }
            else
            {
                const Anim::Skeleton& skeleton{InOutApp.MotionAssets.Skeleton};
                const std::int32_t neck{FindJointAny(skeleton, {"neck_01", "neck"})};
                const std::int32_t head{FindJointAny(skeleton, {"Head", "head", "head_01"})};
                InOutApp.UpperBodyJoints = {skeleton.FindJoint("spine_01"),
                                            skeleton.FindJoint("spine_02"),
                                            skeleton.FindJoint("spine_03"),
                                            neck,
                                            head};
                ResetPivot(InOutApp);
                if (!InOptions.NoRootMotionTurns)
                {
                    constexpr const char* RootMotionAssets[2][2]{{"UniversalAnimationLibrary", "UAL1_RM.glb"},
                                                                 {"UniversalAnimationLibrary2", "UAL2_RM.glb"}};
                    for (const auto& rootMotion : RootMotionAssets)
                    {
                        const std::string rootMotionPath{ResolveRootMotionTurnPath(rootMotion[0], rootMotion[1])};
                        if (!FileExists(rootMotionPath.c_str()))
                        {
                            continue;
                        }
                        Asset::GltfAsset rootMotionAsset{};
                        if (!Asset::LoadGltf(rootMotionPath.c_str(), rootMotionAsset))
                        {
                            continue;
                        }
                        std::string appendError{};
                        if (HostAnim::AppendRootMotionTurnClips(
                                InOutApp.MotionAssets, InOutApp.Asset, rootMotionAsset, appendError))
                        {
                            std::printf("RM turn clips: merged %s\n", rootMotionPath.c_str());
                        }
                        else
                        {
                            std::fprintf(stderr, "RM turn clips unavailable: %s\n", appendError.c_str());
                        }
                    }
                }
                Anim::MotionDatabase database{};
                const Anim::DatabaseBuildResult build{HostAnim::BuildMotionDatabase(InOutApp.MotionAssets, database)};
                for (const std::string& warning : build.Warnings)
                {
                    std::printf("motion matching warning: %s\n", warning.c_str());
                }
                if (!build.Success)
                {
                    std::fprintf(stderr, "motion database build failed: %s\n", build.Error.c_str());
                }
                else
                {
                    if (InOptions.RootMotionAssets)
                    {
                        PrepareSprintDatabaseForRootMotion(database);
                    }
                    if (!InOutApp.MotionRuntime.Initialize(std::move(database),
                                                           MakeMotionConfig(InOutApp, InOptions.DiagonalClips)))
                    {
                        std::fprintf(stderr, "motion runtime initialization failed\n");
                    }
                    else
                    {
                        InOutApp.MotionMatchingReady = true;
                        std::printf("motion matching ready: %u frames / %zu clips\n",
                                    InOutApp.MotionRuntime.GetDatabase().FrameCount(),
                                    InOutApp.MotionRuntime.GetDatabase().Clips.size());
                    }
                }
            }
            // 奔跑/冲刺片段与速度在数据库可用后解析一次；缺失片段在这里统一降级。
            ResolveSprintProfile(InOutApp);
            return true;
        }

    }  // namespace

    [[nodiscard]] LabMoveConfig MakeMoveConfig(const LabApp& InApp) noexcept
    {
        LabMoveConfig config{};
        config.RootMotionDriven = InApp.RootMotionDriven;
        // UAL1_RM / UAL2_RM 也包含 Run/Jog 片段，但其根速度与原地步幅不一致；
        // LoadLab 在 Initialize 前把步态帧速度改写为 2.8/0，步态位移由输入积分，
        // Walk/Turn 仍消费 RootDelta（见 PrepareSprintDatabaseForRootMotion）。
        config.Sprint = InApp.Sprint;
        config.EnableSprintSteering = true;
        config.FreezeControlWhileCameraSpins = InApp.Settings.CameraFreeze;
        config.FixedControlYaw = InApp.Settings.FixedControlYaw;
        config.FixedControlYawSet = InApp.Settings.FixedControlYawSet;
        // 不再把速度方向按 2.5 rad/s 旋转：W→S 会在满速下扫一个半径 ~0.48 m 的
        // 半圆，看起来就是“前后移动都要转圈”。现在速度直接向 wish 向量加减速：
        // S 先减速到 0 再倒退，A/D 直接侧移；身体仍朝控制帧，动画按相对方向切
        // Walk_Fwd/L/R/Bwd。相机甩动仍由控制帧/检查冻结保护。
        config.EnableVelocitySteering = false;
        config.EnableFootGrounding = InApp.Settings.FootGrounding;
        // --move-turn-rate / --fast-turn-rate：只覆盖速率，分档区间保持默认。
        if (InApp.Settings.MoveTurnRate > 0.0F)
        {
            config.MovingTurnRateRadPerSec = InApp.Settings.MoveTurnRate;
        }
        if (InApp.Settings.FastTurnRate > 0.0F)
        {
            config.FastMovingTurnRateRadPerSec = InApp.Settings.FastTurnRate;
        }
        if (config.FastMovingTurnRateRadPerSec < config.MovingTurnRateRadPerSec)
        {
            config.FastMovingTurnRateRadPerSec = config.MovingTurnRateRadPerSec;
        }
        // 冻结阈值跟着角色能力走：相机比角色还快时才切检查模式。
        config.ControlFreezeRateRadPerSec = std::max(3.0F, config.FastMovingTurnRateRadPerSec * 1.2F);
        return config;
    }

    [[nodiscard]] Anim::RuntimeConfig MakeMotionConfig(const LabApp& InApp, bool InAllowDiagonal) noexcept
    {
        Anim::RuntimeConfig config{};
        config.EnableDiagonalClips = InAllowDiagonal;
        config.EnableRootMotionExtraction = InApp.RootMotionDriven;
        // 10 Hz 搜索 + 350 ms 过渡。200 ms 时方向切换的偏移必须在 0.2 s 内把脚从
        // 旧相位拉到新相位，实测过渡期踝速度是稳态的 1.86×（crossfade 2.01×）。
        // 350 ms + inertialization + 直接 cardinal 切换（不再让速度按 2.5 rad/s 扫圆）
        // 把 W/A/D 方向切换的踝速度压到 1.12×；300 ms 时为 1.25×。
        config.SearchRateHz = 10.0F;
        config.Inertialization.HalfLifeSeconds = 0.18F;
        config.Inertialization.MaxDurationSeconds = 0.35F;
        config.Inertialization.IgnoreDeficit = true;
        config.Inertialization.UseFixedDuration = true;
        config.Inertialization.BlendDurationSeconds = 0.35F;
        // Turn 片段本身是 one-shot，root yaw 与片段时长绑定；过渡拉到 0.3 s 会让
        // 慢速 120° 转身在测试窗口内只完成 ~83°。转身保持 0.2 s。
        config.Inertialization.TurnBlendDurationSeconds = 0.20F;
        // 起步 Idle→Walk 用更短的过渡：300 ms 时身体已经加速而脚还在 Idle 相位，
        // 会看到明显的前移。0.18 s 让脚在新相位上的时间提前。
        config.Inertialization.StartBlendDurationSeconds = 0.18F;
        // 目标片段全速播放，切换瞬间的姿态差作为衰减偏移叠加；不再把两个片段同时
        // 推进后按权重混合（后者会让目标速度在过渡里从 0 拉到 1，看起来忽快忽慢）。
        config.UseInertialization = InApp.Settings.Inertialization;
        config.FootLock.MaxReachScale = 1.05F;
        config.FootLock.BreakDistance = 0.08F;
        config.FootLock.MaxRootDelta = 0.10F;
        config.Rebase.MaxIterations = 3U;
        config.Rebase.FloatTolerance = 0.04F;
        config.Rebase.MaxEmbed = 0.80F;
        config.EnableLongHorizon = false;
        config.EnableGroundRebase = false;
        // Lab 默认关闭脚锁：当前脚锁 IK 在快速换向时会把膝盖横向拉出，
        // 先保证腿型；脚锁的单元测试与引擎路径仍保留。
        config.EnableFootLock = false;
        config.EnableRootLedger = false;
        config.Search.ExcludedTags = Anim::ToMask(Anim::ClipTag::Jump) | Anim::ToMask(Anim::ClipTag::Land) |
                                     Anim::ToMask(Anim::ClipTag::Roll) | Anim::ToMask(Anim::ClipTag::Swim) |
                                     Anim::ToMask(Anim::ClipTag::Crouch);
        config.Search.ImprovementThreshold = 0.82F;
        config.Search.IgnoreSurroundingFrames = 12U;
        // 冷却必须覆盖一次姿态过渡，否则 10 Hz 搜索会在 0.35 s 过渡内反复重开，
        // 每次重开都把速度打出一个折角，表现为 10 Hz 的一抖一抖。
        config.Search.CooldownTicks = 21U;
        config.Search.DirectionWeight = 10.0F;
        config.Search.FrameContinuityWeight = 0.05F;
        return config;
    }

    void ResetPivot(LabApp& InOutApp) noexcept
    {
        InOutApp.PivotActive = false;
        InOutApp.PivotFoot = -1;
        InOutApp.PivotAnchorWorld = Anim::Vec3{};
        InOutApp.PivotWeight = 0.0F;
        InOutApp.PivotPlantedSeconds = 0.0F;
        InOutApp.PivotPreviousActive = false;
        InOutApp.PivotPreviousFoot = -1;
        InOutApp.PivotPreviousAnchorWorld = Anim::Vec3{};
        InOutApp.PivotPreviousWeight = 0.0F;
    }

    [[nodiscard]] bool ConfigureContinuousLocomotion(LabApp& InOutApp, bool InEnabled, bool InVerbose)
    {
        if (!InOutApp.MotionMatchingReady)
        {
            return false;
        }
        if (!InEnabled)
        {
            InOutApp.MotionRuntime.SetLocomotionBlend(Anim::LocomotionBlendConfig{});
            InOutApp.MotionRuntime.SetRunLocomotionBlend(Anim::LocomotionBlendConfig{});
            return true;
        }
        constexpr std::array<const char*, 8> WalkNames{"Walk_Fwd_Loop",
                                                       "Walk_Fwd_L_Loop",
                                                       "Walk_L_Loop",
                                                       "Walk_Bwd_L_Loop",
                                                       "Walk_Bwd_Loop",
                                                       "Walk_Bwd_R_Loop",
                                                       "Walk_R_Loop",
                                                       "Walk_Fwd_R_Loop"};
        // UAL 的 Run 资产名是 Jog；这 8 条就是奔跑的 8 向循环。手动列出，
        // 不做前缀扫描；同名资产由构建期手动选择（见 UALAssetMap）。
        constexpr std::array<const char*, 8> RunNames{"Jog_Fwd_Loop",
                                                      "Jog_Fwd_L_Loop",
                                                      "Jog_Left_Loop",
                                                      "Jog_Bwd_L_Loop",
                                                      "Jog_Bwd_Loop",
                                                      "Jog_Bwd_R_Loop",
                                                      "Jog_Right_Loop",
                                                      "Jog_Fwd_R_Loop"};
        const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
        constexpr float StepRadians{3.141592653589793F / 4.0F};
        const auto configure = [&database](const std::array<const char*, 8>& InNames,
                                           Anim::LocomotionBlendConfig& OutConfig,
                                           const char* InLabel) noexcept -> bool
        {
            OutConfig = Anim::LocomotionBlendConfig{};
            OutConfig.Enabled = true;
            OutConfig.MinSpeedMps = 0.0F;
            // 键盘方向是 45° 离散量，速度方向本身已由加减速限速平滑；方向层
            // 再按 3 rad/s 慢跟会在每次换键后滞后 20–30°，脚和实际位移对不上。
            OutConfig.MaxDirectionRateRadPerSec = 4.5F;
            OutConfig.DirectionRateGain = 0.0F;
            OutConfig.MaxDirectionRateLimitRadPerSec = 10.0F;
            for (std::size_t index{0U}; index < InNames.size(); ++index)
            {
                std::uint32_t clipIndex{0U};
                bool found{false};
                for (std::size_t clip{0U}; clip < database.Clips.size(); ++clip)
                {
                    if (database.Clips[clip].Name == InNames[index])
                    {
                        clipIndex = static_cast<std::uint32_t>(clip);
                        found = true;
                        break;
                    }
                }
                if (!found)
                {
                    std::fprintf(stderr, "continuous locomotion: missing %s clip %s\n", InLabel, InNames[index]);
                    OutConfig.Enabled = false;
                    return false;
                }
                OutConfig.ClipIndices[index] = clipIndex;
                OutConfig.DirectionsRadians[index] = static_cast<float>(index) * StepRadians;
            }
            return true;
        };

        Anim::LocomotionBlendConfig walk{};
        Anim::LocomotionBlendConfig run{};
        const bool walkOk{configure(WalkNames, walk, "walk")};
        const bool runOk{configure(RunNames, run, "run")};
        InOutApp.MotionRuntime.SetLocomotionBlend(walkOk ? walk : Anim::LocomotionBlendConfig{});
        InOutApp.MotionRuntime.SetRunLocomotionBlend(runOk ? run : Anim::LocomotionBlendConfig{});
        if (InVerbose)
        {
            if (walkOk)
            {
                std::printf("continuous locomotion enabled: 8-way walk blend\n");
            }
            if (runOk)
            {
                std::printf("continuous locomotion enabled: 8-way run (Jog) blend\n");
            }
        }
        return walkOk || runOk;
    }

    /**
     * @brief 视觉循环与探针共用的唯一一步：移动 + 动画状态机。
     *
     * 这样 monkey 走的就是实际运行时的更新路径，而不是另写一套“函数测试”。
     */

    void TickLab(LabApp& InOutApp,
                 const Scene::SceneCollision& InCollision,
                 const Scene::Camera& InCamera,
                 const bool* InKeys,
                 float InDeltaSeconds,
                 const LabMoveConfig& InConfig,
                 bool InUseMotionMatching) noexcept
    {
        LabMoveConfig stepConfig{InConfig};
        if (!InUseMotionMatching)
        {
            // 状态机的方向切换是硬切；steering 只服务 MM 的连续转向。
            stepConfig.EnableVelocitySteering = false;
        }
        const bool hasMoveInput{InKeys[SDL_SCANCODE_W] || InKeys[SDL_SCANCODE_A] || InKeys[SDL_SCANCODE_D] ||
                                InKeys[SDL_SCANCODE_S]};
        const float speed{glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
        UpdateControlYaw(
            InOutApp.Movement, InCamera, InDeltaSeconds, stepConfig, (hasMoveInput != 0U) || (speed >= 0.20F));
        StepMovement(InOutApp.Movement, InCollision, InKeys, InDeltaSeconds, stepConfig);
        if (InUseMotionMatching && InOutApp.MotionMatchingReady)
        {
            TickMotionMatching(InOutApp, InCollision, InCamera, InDeltaSeconds, InConfig);
        }
        else
        {
            StepAnimationState(InOutApp, InCamera, InDeltaSeconds, stepConfig);
        }
    }

}  // namespace Cbl::Demo::AnimationLab

namespace Cbl::Demo
{
    using namespace Cbl::Demo::AnimationLab;

    int RunAnimationLab(int argc, char** argv)
    {
        Options options{};
        for (int index{1}; index < argc; ++index)
        {
            if (std::strcmp(argv[index], "--help") == 0)
            {
                PrintUsage();
                return 0;
            }
        }
        if (!ParseOptions(argc, argv, options))
        {
            PrintUsage();
            return 2;
        }
        if ((options.TerrainProbe || options.PredictionProbe) && !options.SceneSpecified)
        {
            // 两个探针都按测试地形的墙/台阶读数；未显式指定场景时自动切过去。
            options.Scene = LabScene::Course;
        }
        if (options.TerrainProbe && (options.Scene != LabScene::Course))
        {
            std::fprintf(stderr, "--terrain-probe requires --scene course\n");
            return 2;
        }
        if (options.PredictionProbe && (options.Scene != LabScene::Course))
        {
            std::fprintf(stderr, "--prediction-probe requires --scene course\n");
            return 2;
        }
        if (options.PredictionProbe && !options.MotionMatching)
        {
            std::fprintf(stderr, "--prediction-probe requires motion matching\n");
            return 2;
        }
        if (options.PredictionProbe && options.RootMotionAssets)
        {
            std::fprintf(stderr, "--prediction-probe requires input-driven movement (do not pass --rm)\n");
            return 2;
        }
        if (options.TerrainProbe && options.RootMotionAssets)
        {
            // 地形门禁按“输入积分”的固定位移标定；RM 路径的位置由片段 RootDelta 驱动，
            // 同样的 tick 数走不到同样的距离，读数只会误导。
            std::fprintf(stderr, "--terrain-probe requires input-driven movement (do not pass --rm)\n");
            return 2;
        }
        if (options.Headless && (options.ScreenshotPath != nullptr))
        {
            std::fprintf(stderr, "--screenshot requires visual mode (do not pass --headless)\n");
            return 2;
        }
        if (options.CameraFollowProbe)
        {
            return RunCameraFollowProbe() ? 0 : 3;
        }
        LabRecordingHeader replayHeader{};
        std::vector<LabReplaySample> replaySamples{};
        if (options.ReplayPath != nullptr)
        {
            if (!ReadLabRecording(options.ReplayPath, replayHeader, replaySamples))
            {
                std::fprintf(stderr, "replay: cannot read recording %s\n", options.ReplayPath);
                return 2;
            }
            // 回放沿用录制时的资产与运行配置，避免“同一输入、不同资产”造成的假差异。
            options.ModelPath = replayHeader.ModelPath;
            options.SupplementPath = replayHeader.SupplementPath;
            options.NoSupplement = replayHeader.NoSupplement;
            options.MotionMatching = replayHeader.MotionMatching;
            options.RootMotionAssets = replayHeader.RootMotion;
            options.NoRootMotionTurns = replayHeader.NoRootMotionTurns;
            options.DiagonalClips = replayHeader.Diagonal;
            options.PivotLock = replayHeader.PivotLock;
            options.Scene = replayHeader.Scene;
            options.MoveTurnRate = replayHeader.MoveTurnRate;
            options.FastTurnRate = replayHeader.FastTurnRate;
            if (replayHeader.FixedDeltaSeconds > 0.0F)
            {
                options.FixedDeltaSeconds = replayHeader.FixedDeltaSeconds;
            }
        }
        if (options.RootMotionAssets && !options.MotionMatching)
        {
            std::fprintf(stderr, "--rm requires motion matching (do not pass --no-mm)\n");
            return 2;
        }

        LabSettings settings{};
        settings.Inertialization =
            (options.ReplayPath != nullptr) ? replayHeader.Inertialization : !options.CrossfadeTransition;
        settings.FootGrounding = options.FootGrounding;
        settings.CameraFreeze = options.CameraFreeze;
        settings.MoveTurnRate = options.MoveTurnRate;
        settings.FastTurnRate = options.FastTurnRate;
        settings.FixedControlYaw = options.FixedControlYaw;
        settings.FixedControlYawSet = options.FixedControlYawSet;

        LabApp app{};
        app.Settings = settings;
        if (!LoadLab(app, options))
        {
            return 1;
        }
        if (options.RecordSelfTest)
        {
            return RunRecordSelfTest(app) ? 0 : 3;
        }
        if (options.ReplayPath != nullptr)
        {
            return RunReplay(app, replayHeader, replaySamples) ? 0 : 3;
        }
        // 探针分发表：flag、入口与失败码放在一起；新增探针只加一行。
        struct ProbeBinding
        {
            bool Options::* Flag;
            LabProbeFn Run;
            int32_t FailureCode;
        };
        constexpr std::array<ProbeBinding, 20> ProbeBindings{{
            {&Options::TerrainProbe, RunTerrainProbe, 3},
            {&Options::PredictionProbe, RunPredictionProbe, 3},
            {&Options::Monkey, RunMonkey, 3},
            {&Options::Steady, RunSteady, 3},
            {&Options::StopProbe, RunStopProbe, 3},
            {&Options::StartProbe, RunStartProbe, 3},
            {&Options::TransitionProbe, RunTransitionProbe, 3},
            {&Options::SprintProbe, RunSprintProbe, 3},
            {&Options::CostProbe, RunCostProbe, 3},
            {&Options::Spin, RunSpin, 3},
            {&Options::TurnProbe, RunTurnProbe, 3},
            {&Options::MovingTurnProbe, RunMovingTurnProbe, 3},
            {&Options::ReverseProbe, RunReverseProbe, 3},
            {&Options::CameraSpinProbe, RunCameraSpinProbe, 3},
            {&Options::ForeAftProbe, RunForeAftProbe, 3},
            {&Options::ContinuousProbe, RunContinuousProbe, 3},
            {&Options::Native8Probe, RunNative8Probe, 3},
            {&Options::OppositeProbe, RunOppositeProbe, 3},
            {&Options::Keyboard8WayProbe, RunKeyboard8WayProbe, 3},
            {&Options::Headless, RunHeadless, 1},
        }};
        for (const ProbeBinding& binding : ProbeBindings)
        {
            if (options.*(binding.Flag))
            {
                return binding.Run(app, options) ? 0 : binding.FailureCode;
            }
        }

        // 交互式展示默认打开测试地形：直接启动动画 Lab 就应该看到可走的墙、台阶与坡，而不是
        // 一块平地。所有探针 / headless / 回放在上面的分发里已经返回，读数仍按各自场景
        // （默认 flat）；--scene flat 显式回到平地，--scene full 仍是集成场景。
        if (!options.SceneSpecified && (app.SceneKind == LabScene::Flat))
        {
            app.Scene.BuildCourse();
            app.SceneKind = LabScene::Course;
            std::printf("scene: course (interactive default; pass --scene flat for flat ground)\n");
            (void)std::fflush(stdout);
        }

        const bool continuousEnabled{ConfigureContinuousLocomotion(app, options.Continuous)};
        if (!continuousEnabled && options.Continuous)
        {
            std::fprintf(stderr, "continuous locomotion unavailable; using single-clip gait\n");
        }

        Core::WindowConfig windowConfig{};
        windowConfig.Title = "CBL Animation Lab";
        windowConfig.Width = 1280;
        windowConfig.Height = 720;
        windowConfig.Hidden = options.Hidden;
        windowConfig.VSync = true;
        Core::Window window{windowConfig};
        if (!window.IsValid())
        {
            std::fprintf(stderr, "window/OpenGL initialization failed\n");
            return 1;
        }
        if (!app.SceneRenderer.Initialize(app.Scene))
        {
            std::fprintf(stderr, "scene renderer initialization failed\n");
            return 1;
        }
        if (!app.CharacterModel.Initialize(app.Asset))
        {
            std::fprintf(stderr, "skinned model initialization failed\n");
            return 1;
        }
        if (!app.TrajectoryDraw.Initialize())
        {
            std::fprintf(stderr, "debug draw initialization failed\n");
            return 1;
        }

        // 切到相对鼠标模式时，部分窗口后端会补发一次带大 xrel 的 warp motion；
        // 若不丢弃，启动瞬间会把相机/角色直接拧出 90°，随后再走 Walk，看起来就是踉跄。
        std::uint64_t mouseIgnoreUntilMs{SDL_GetTicks() + 150U};
        if (!options.Hidden)
        {
            (void)SDL_SetWindowRelativeMouseMode(window.GetHandle(), true);
        }

        Scene::Camera camera{};
        Scene::CameraFollowState cameraFollow{};
        camera.SetDistance(options.CameraDistance);
        camera.SetOrbitAngles(options.CameraYaw, options.CameraPitch);
        app.Movement.Position = options.Spawn;
        SnapSpawnToGround(app);
        camera.SetTarget(Scene::SmoothFollowTarget(
            cameraFollow, {app.Movement.Position.x, app.Movement.Position.y + 1.0F, app.Movement.Position.z}, 0.0F));
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        app.Movement.Yaw = std::atan2(initialView.x, initialView.z);

        const LabMoveConfig moveConfig{MakeMoveConfig(app)};

        // 输入录制从启动第一帧开始；F9 落盘并把路径放进剪贴板，--replay 可逐帧复现。
        LabRecorder recorder{};
        recorder.Header.ModelPath = app.ModelPath;
        recorder.Header.SupplementPath = app.SupplementPath;
        recorder.Header.NoSupplement = options.NoSupplement;
        recorder.Header.MotionMatching = options.MotionMatching;
        recorder.Header.RootMotion = options.RootMotionAssets;
        recorder.Header.NoRootMotionTurns = options.NoRootMotionTurns;
        recorder.Header.Diagonal = options.DiagonalClips;
        recorder.Header.PivotLock = options.PivotLock;
        recorder.Header.Scene = app.SceneKind;
        recorder.Header.MoveTurnRate = app.Settings.MoveTurnRate;
        recorder.Header.FastTurnRate = app.Settings.FastTurnRate;
        recorder.Header.Inertialization = app.Settings.Inertialization;
        recorder.Header.Continuous = continuousEnabled;
        recorder.Header.FixedDeltaSeconds = options.FixedDeltaSeconds;
        std::string savedRecordingPath{};
        std::string savedRecordingName{};
        std::uint64_t savedRecordingUntilMs{0U};
        bool recordingSavedManually{false};
        if (!options.Hidden)
        {
            if (OpenStreamingRecording(recorder))
            {
                std::printf("ANIM_RECORDING %s\n", recorder.Path.c_str());
                std::printf("ANIM_RECORDING_SUMMARY %s.summary.txt\n", recorder.Path.c_str());
            }
            else
            {
                std::printf("ANIM_RECORDING_OPEN_FAILED\n");
            }
        }
        const auto saveRecording = [&]() -> void
        {
            if (recorder.File != nullptr)
            {
                // 已经在逐 tick 落盘；F9 只强制 flush、刷新统计并复制路径。
                std::fflush(recorder.File);
                WriteRecordingSummary(recorder, app, false);
                recordingSavedManually = true;
                savedRecordingPath = recorder.Path;
                savedRecordingName = std::filesystem::path(savedRecordingPath).filename().string();
                savedRecordingUntilMs = SDL_GetTicks() + 8000U;
                (void)SDL_SetClipboardText(recorder.Path.c_str());
                std::printf("ANIM_RECORD_FLUSHED %s (path copied to clipboard, samples=%zu)\n",
                            recorder.Path.c_str(),
                            recorder.Samples.size());
                (void)std::fflush(stdout);
                return;
            }
            std::string path{};
            if (!SaveLabRecording(recorder, app, std::string{}, path))
            {
                std::printf("ANIM_RECORD_SAVE_FAILED samples=%zu\n", recorder.Samples.size());
                (void)std::fflush(stdout);
                return;
            }
            recordingSavedManually = true;
            savedRecordingPath = path;
            savedRecordingName = std::filesystem::path(savedRecordingPath).filename().string();
            savedRecordingUntilMs = SDL_GetTicks() + 8000U;
            (void)SDL_SetClipboardText(path.c_str());
            std::printf("ANIM_RECORD_SAVED %s (path copied to clipboard, samples=%zu)\n",
                        path.c_str(),
                        recorder.Samples.size());
            (void)std::fflush(stdout);
        };
        std::printf("ANIM_RECORD_HINT recording+summary start automatically under Build/out/recordings; "
                    "F9 only flushes and copies the CSV path\n");
        (void)std::fflush(stdout);

        // 手柄左摇杆直接映射为连续方向/速度，驱动 8 段 Walk 混合；无手柄时退回键盘。
        SDL_Gamepad* gamepad{nullptr};
        const auto openFirstGamepad = [&gamepad]() noexcept
        {
            int count{0};
            SDL_JoystickID* ids{SDL_GetGamepads(&count)};
            if (ids != nullptr)
            {
                if (count > 0)
                {
                    gamepad = SDL_OpenGamepad(ids[0]);
                }
                SDL_free(ids);
            }
        };
        openFirstGamepad();

        bool running{true};
        float accumulator{0.0F};
        int32_t renderedFrames{0};
        std::uint64_t previousCounter{SDL_GetPerformanceCounter()};
        std::array<bool, SDL_SCANCODE_COUNT> autoWalkKeys{};
        autoWalkKeys[SDL_SCANCODE_W] = true;
        std::array<bool, SDL_SCANCODE_COUNT> autoSprintKeys{};
        autoSprintKeys[SDL_SCANCODE_W] = true;
        autoSprintKeys[SDL_SCANCODE_LSHIFT] = true;
        std::array<bool, SDL_SCANCODE_COUNT> autoSpinKeys{};
        std::array<bool, SDL_SCANCODE_COUNT> autoTurnKeys{};
        std::array<bool, SDL_SCANCODE_COUNT> autoMoveTurnKeys{};
        autoMoveTurnKeys[SDL_SCANCODE_W] = true;
        float autoMoveTurnYaw{options.CameraYaw};
        std::uint32_t autoSpinTick{0U};
        float autoSpinYaw{0.0F};
        constexpr std::array<int, 9> AutoSpinActions{0, 1, 2, 3, 4, 5, 6, 7, 8};

        while (running)
        {
            SDL_Event event{};
            while (SDL_PollEvent(&event))
            {
                if (event.type == SDL_EVENT_QUIT)
                {
                    running = false;
                }
                else if ((event.type == SDL_EVENT_KEY_DOWN) && (event.key.repeat == 0) &&
                         (event.key.key == SDLK_ESCAPE))
                {
                    running = false;
                }
                else if ((event.type == SDL_EVENT_KEY_DOWN) && (event.key.repeat == 0) && (event.key.key == SDLK_F9))
                {
                    saveRecording();
                }
                else if (event.type == SDL_EVENT_MOUSE_MOTION)
                {
                    if (SDL_GetTicks() >= mouseIgnoreUntilMs)
                    {
                        camera.Orbit(static_cast<float>(event.motion.xrel) * 0.006F,
                                     static_cast<float>(event.motion.yrel) * 0.006F);
                    }
                }
                else if (event.type == SDL_EVENT_WINDOW_FOCUS_GAINED)
                {
                    if (!options.Hidden)
                    {
                        (void)SDL_SetWindowRelativeMouseMode(window.GetHandle(), true);
                        mouseIgnoreUntilMs = SDL_GetTicks() + 150U;
                    }
                }
                else if (event.type == SDL_EVENT_MOUSE_WHEEL)
                {
                    camera.Zoom(1.0F + (event.wheel.y * 0.10F));
                }
                else if (event.type == SDL_EVENT_GAMEPAD_ADDED)
                {
                    if (gamepad == nullptr)
                    {
                        gamepad = SDL_OpenGamepad(event.gdevice.which);
                    }
                }
                else if (event.type == SDL_EVENT_GAMEPAD_REMOVED)
                {
                    if ((gamepad != nullptr) && (SDL_GetGamepadID(gamepad) == event.gdevice.which))
                    {
                        SDL_CloseGamepad(gamepad);
                        gamepad = nullptr;
                    }
                }
            }

            const std::uint64_t now{SDL_GetPerformanceCounter()};
            const float wallDelta{static_cast<float>(now - previousCounter) /
                                  static_cast<float>(SDL_GetPerformanceFrequency())};
            previousCounter = now;

            if (options.AutoSpin)
            {
                if ((autoSpinTick % 8U) == 0U)
                {
                    const int action{AutoSpinActions[(autoSpinTick / 8U) % AutoSpinActions.size()]};
                    autoSpinKeys.fill(false);
                    autoSpinKeys[SDL_SCANCODE_W] = (action == 0) || (action == 1) || (action == 7);
                    autoSpinKeys[SDL_SCANCODE_S] = (action == 3) || (action == 4) || (action == 5);
                    autoSpinKeys[SDL_SCANCODE_A] = (action == 5) || (action == 6) || (action == 7);
                    autoSpinKeys[SDL_SCANCODE_D] = (action == 1) || (action == 2) || (action == 3);
                }
                autoSpinYaw += 0.02F;
                if ((autoSpinTick > 0U) && ((autoSpinTick % 90U) == 0U))
                {
                    autoSpinYaw += (((autoSpinTick / 90U) % 2U) == 0U) ? 1.45F : -1.45F;
                }
                camera.SetOrbitAngles(autoSpinYaw, 0.0F);
                ++autoSpinTick;
            }
            if (options.AutoTurn)
            {
                constexpr float Pi{3.141592653589793F};
                const float bodyYaw{std::atan2(initialView.x, initialView.z)};
                const float targetView{bodyYaw + (Pi * 0.5F)};
                camera.SetOrbitAngles(-(targetView + (Pi * 0.5F)), 0.0F);
            }
            if (options.AutoMoveTurn)
            {
                // 4 rad/s 的持续转向：刚好在角色快速转向上限以内，用来人工看移动转向。
                constexpr float PanRateRadPerSec{4.0F};
                autoMoveTurnYaw += PanRateRadPerSec * wallDelta;
                camera.SetOrbitAngles(autoMoveTurnYaw, 0.20F);
            }
            bool analogValid{false};
            glm::vec2 analogInput{0.0F, 0.0F};
            if (gamepad != nullptr)
            {
                constexpr float AxisMax{32767.0F};
                const float forward{-static_cast<float>(SDL_GetGamepadAxis(gamepad, SDL_GAMEPAD_AXIS_LEFTY)) / AxisMax};
                const float right{static_cast<float>(SDL_GetGamepadAxis(gamepad, SDL_GAMEPAD_AXIS_LEFTX)) / AxisMax};
                if (((forward * forward) + (right * right)) > 0.04F)
                {
                    analogValid = true;
                    analogInput = {forward, right};
                }
            }
            app.Movement.AnalogValid = analogValid;
            if (analogValid)
            {
                app.Movement.AnalogInput = analogInput;
            }
            const bool* keys{
                options.AutoMoveTurn
                    ? autoMoveTurnKeys.data()
                    : (options.AutoTurn
                           ? autoTurnKeys.data()
                           : (options.AutoSpin
                                  ? autoSpinKeys.data()
                                  : (options.AutoSprint
                                         ? autoSprintKeys.data()
                                         : (options.AutoWalk ? autoWalkKeys.data() : SDL_GetKeyboardState(nullptr)))))};
            accumulator += std::clamp(wallDelta, 0.0F, 0.1F);
            std::uint32_t steps{0U};
            while ((accumulator >= options.FixedDeltaSeconds) && (steps < 6U))
            {
                accumulator -= options.FixedDeltaSeconds;
                TickLab(app,
                        app.Scene.GetCollision(),
                        camera,
                        keys,
                        options.FixedDeltaSeconds,
                        moveConfig,
                        options.MotionMatching);
                // 只平滑注视点高度：楼梯/台阶的根高度阶跃不再直接带起画面，
                // 水平方向仍即时跟随，避免角色走出画面。
                camera.SetTarget(Scene::SmoothFollowTarget(
                    cameraFollow,
                    {app.Movement.Position.x, app.Movement.Position.y + 1.0F, app.Movement.Position.z},
                    options.FixedDeltaSeconds));
                RecordLabSample(recorder, app, camera, keys);
                ++steps;
            }
            if (!(options.MotionMatching && app.MotionMatchingReady))
            {
                app.Player.Evaluate(app.JointMatrices);
            }

            const Math::Mat4 model{MakeModelTransform(app.Movement)};
            char windowTitle[256]{};
            if (!savedRecordingPath.empty() && (SDL_GetTicks() < savedRecordingUntilMs))
            {
                std::snprintf(
                    windowTitle, sizeof(windowTitle), "CBL Animation Lab | REC SAVED | %s", savedRecordingName.c_str());
            }
            else
            {
                // 标题里带 WASD + Shift 掩码：截图/录像本身就能看出当时按了什么。
                char keyLabel[8]{};
                std::snprintf(keyLabel,
                              sizeof(keyLabel),
                              "%c%c%c%c%c",
                              keys[SDL_SCANCODE_W] ? 'W' : '-',
                              keys[SDL_SCANCODE_A] ? 'A' : '-',
                              keys[SDL_SCANCODE_D] ? 'D' : '-',
                              keys[SDL_SCANCODE_S] ? 'S' : '-',
                              (keys[SDL_SCANCODE_LSHIFT] || keys[SDL_SCANCODE_RSHIFT]) ? '^' : '-');
                // bv = 身体相对原始视角；cv = 控制帧相对原始视角（相机甩得比角色快时 cv 变大）；
                // vb = 速度相对身体。动画只看控制帧，相机可以自由绕到正面做检查。
                const Math::Vec3 viewDir{camera.GetForwardDirection()};
                const float viewYaw{std::atan2(viewDir.x, viewDir.z)};
                const float bodyView{std::remainder(app.Movement.Yaw - viewYaw, 6.2831853F) * 57.2957795F};
                const float controlView{std::remainder(app.Movement.ControlYaw - viewYaw, 6.2831853F) * 57.2957795F};
                const float velocityYaw{std::atan2(app.Movement.Velocity.x, app.Movement.Velocity.z)};
                const float velocityBody{std::remainder(velocityYaw - app.Movement.Yaw, 6.2831853F) * 57.2957795F};
                char predictionLabel[32]{};
                if (app.LastPrediction.HeadOnBlocked)
                {
                    std::snprintf(predictionLabel,
                                  sizeof(predictionLabel),
                                  "blocked %.2fs",
                                  static_cast<double>(app.LastPrediction.FirstContactTimeSeconds));
                }
                else if (app.LastPrediction.FirstContactTimeSeconds >= 0.0F)
                {
                    std::snprintf(predictionLabel,
                                  sizeof(predictionLabel),
                                  "slide %.2fs",
                                  static_cast<double>(app.LastPrediction.FirstContactTimeSeconds));
                }
                else
                {
                    std::snprintf(predictionLabel, sizeof(predictionLabel), "free");
                }
                std::snprintf(windowTitle,
                              sizeof(windowTitle),
                              "CBL Animation Lab | %s | keys %s | bv %+.0f cv %+.0f vb %+.0f | cost %.3f | blend %.2f "
                              "| pred %s%s | REC",
                              CurrentClipName(app),
                              keyLabel,
                              static_cast<double>(bodyView),
                              static_cast<double>(controlView),
                              static_cast<double>(velocityBody),
                              static_cast<double>(app.MotionReport.Cost),
                              static_cast<double>(app.MotionReport.TransitionWeight),
                              predictionLabel,
                              app.Movement.Sprint.Active() ? " | RUN" : "");
            }
            SDL_SetWindowTitle(window.GetHandle(), windowTitle);

            int width{0};
            int height{0};
            SDL_GetWindowSizeInPixels(window.GetHandle(), &width, &height);
            glViewport(0, 0, std::max(width, 1), std::max(height, 1));
            glClearColor(0.055F, 0.065F, 0.085F, 1.0F);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            glEnable(GL_DEPTH_TEST);

            app.SceneRenderer.Render(camera, width, height);
            const Math::Mat4 viewProjection{camera.GetProjectionMatrix(static_cast<float>(std::max(width, 1)) /
                                                                       static_cast<float>(std::max(height, 1))) *
                                            camera.GetViewMatrix()};
            if (app.CharacterModel.IsReady())
            {
                app.CharacterModel.SetJointMatrices(app.JointMatrices);
                app.CharacterModel.Render(model, viewProjection);
            }

            app.TrajectoryDraw.BeginFrame();
            app.TrajectoryDraw.SetDepthTestEnabled(false);
            if (options.DrawFootGrounding && app.MotionMatchingReady)
            {
                DrawFootGrounding(app.TrajectoryDraw, app.GroundingDebug);
            }
            if (options.DrawTrajectory && app.MotionMatchingReady)
            {
                DrawMotionTrajectory(app.TrajectoryDraw,
                                     app.MotionQuery,
                                     app.MotionReport,
                                     app.MotionRuntime.GetDatabase(),
                                     app.LastPrediction);
            }
            app.TrajectoryDraw.Submit(viewProjection);

            ++renderedFrames;
            const bool finish{(options.FrameLimit > 0) && (renderedFrames >= options.FrameLimit)};
            if ((options.ScreenshotPath != nullptr) && finish)
            {
                if (!Core::CaptureScreenshot(options.ScreenshotPath, width, height))
                {
                    std::fprintf(stderr, "screenshot failed: %s\n", options.ScreenshotPath);
                    running = false;
                    break;
                }
            }
            window.SwapBuffers();
            if (finish)
            {
                running = false;
            }
        }

        if (gamepad != nullptr)
        {
            SDL_CloseGamepad(gamepad);
            gamepad = nullptr;
        }

        // 正常退出时写 final summary 并关流；CSV 已经逐 tick 落盘，杀进程也不会丢整段。
        if (recorder.File != nullptr)
        {
            CloseStreamingRecording(recorder, app);
            (void)SDL_SetClipboardText(recorder.Path.c_str());
            std::printf("ANIM_RECORDING_FINAL %s (samples=%zu, path copied to clipboard)\n",
                        recorder.Path.c_str(),
                        recorder.Samples.size());
        }
        else if (!recordingSavedManually && !options.Hidden && !recorder.Samples.empty())
        {
            std::string path{};
            if (SaveLabRecording(recorder, app, std::string{}, path))
            {
                (void)SDL_SetClipboardText(path.c_str());
                std::printf("ANIM_RECORD_AUTOSAVED %s (samples=%zu, path copied to clipboard)\n",
                            path.c_str(),
                            recorder.Samples.size());
            }
        }

        std::printf("ANIM_IDLE clip=%s frames=%d time=%.3f pos=(%.2f,%.2f,%.2f)\n",
                    CurrentClipName(app),
                    renderedFrames,
                    static_cast<double>(app.Player.GetTime()),
                    static_cast<double>(app.Movement.Position.x),
                    static_cast<double>(app.Movement.Position.y),
                    static_cast<double>(app.Movement.Position.z));
        return 0;
    }
}  // namespace Cbl::Demo
