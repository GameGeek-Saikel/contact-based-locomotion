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
            // 预测采样带地形高度：斜坡上把线段画在坡面之上，而不是埋进地面。
            const auto toWorld = [&yawMatrix, &origin](float InX, float InZ, float InHeight)
            {
                const Math::Vec3 offset{yawMatrix * Math::Vec3{InX, 0.0F, InZ}};
                return Math::Vec3{origin.x + offset.x, InHeight + 0.04F, origin.z + offset.z};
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
                    const Math::Vec3 point{toWorld(
                        frame->Features[(sample * 2U) + 0U], frame->Features[(sample * 2U) + 1U], InQuery.Position.Y)};
                    InOutDraw.AddArrow(previous, point, CandidateColor, 0.04F);
                    InOutDraw.AddCross(point, 0.035F, CandidateColor);
                    previous = point;
                }
            }
            // 先画候选、再画查询：候选轨迹（橙）与蓝色预测线重合时，蓝色必须在上层。
            previous = origin;
            // 首个特征采样在 0.2 s；0.025–0.175 s 的积分点只用来把这段弧线画弯，
            // 不画箭头/十字。它们每 25 ms 一个，全部标记会在角色脚边堆成一团预测点；
            // 查询采样点本身是等间隔的 0.2 s，标记只应落在这些采样上。
            for (std::uint32_t lead{0U}; lead < Anim::TrajectoryLeadInSampleCount; ++lead)
            {
                const Math::Vec3 point{toWorld(InPrediction.LeadInPositions[lead].X,
                                               InPrediction.LeadInPositions[lead].Y,
                                               InPrediction.LeadInHeights[lead])};
                const bool contact{Anim::HasFlag(InPrediction.LeadInFlags[lead], Anim::TrajectorySampleFlag::Contact)};
                const Math::Vec3 color{contact ? ContactColor : QueryColor};
                InOutDraw.AddLine(previous, point, color);
                previous = point;
            }
            bool firstContactDrawn{false};
            for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
            {
                const Math::Vec3 point{toWorld(InQuery.Trajectory[sample].Position.X,
                                               InQuery.Trajectory[sample].Position.Y,
                                               InPrediction.SampleHeights[sample])};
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
            std::printf(
                "CBLAnimationLab: motion matching animation lab\n"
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
                "  --camera-spin-probe\n"
                "  --fore-aft-probe\n"
                "  --jog-backward-probe\n"
                "  --speed-slip-probe\n"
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
                "  --replay-visual (replay with the visual loop)\n"
                "  --record-selftest\n"
                "  --pivot-lock\n"
                "  --no-pivot-lock\n"
                "  --auto-walk\n"
                "  --auto-sprint (hold W+Shift to inspect Run/Jog loop; legacy name)\n"
                "  --auto-move-turn (hold W and pan the camera to inspect moving turns)\n"
                "  --auto-spin\n"
                "  --auto-turn\n"
                "  --rm (use root-motion assets)\n"
                "  --no-rm-turn\n"
                "  --scene flat|full|course (interactive default: course)\n"
                "  --terrain-probe (walk every course zone; forces course when --scene is unset)\n"
                "  --fused-terrain-probe (fused displacement gate: slope height follow, stairs, steep block)\n"
                "  --prediction-probe (wall stop/slide + 0.45 m block)\n"
                "  --diagonal (native 8-way Walk search; default)\n"
                "  --no-diagonal (4-cardinal Walk search A/B)\n"
                "  --seed N\n"
                "  --spawn X,Z (start position; default 0,0)\n"
                "  --move-turn-rate RAD (moving turn rate for small corrections; default 2.5)\n"
                "  --fast-turn-rate RAD (moving turn rate for large turns; default 6.0)\n"
                "  --cam-yaw RAD (orbit eye azimuth; default 3.0)\n"
                "  --cam-pitch RAD (orbit eye elevation; default 0.28)\n"
                "  --cam-distance M (orbit distance; default 5.5)\n"
                "  --no-trajectory\n"
                "  --no-foot-grounding\n"
                "  --no-foot-body-follow (A/B: root absorbs capsule step jumps only; no foot-driven body descent)\n"
                "  --contact / --no-contact (contact-driven kernel displacement; fused default on)\n"
                "  --no-contact-gating / --no-material-friction (contact A/B)\n"
                "  --slip-governor / --no-slip-governor (contact slip governor A/B; default off)\n"
                "  --no-reverse-brake (A/B: no reverse braking; the body turns while still moving)\n"
                "  --per-foot-surface (write -FootModelVelocity per probe; default on)\n"
                "  --no-ground-follow (A/B: capsule-sphere body height; no slope/step ground snap)\n"
                "  --foot-lock / --no-foot-lock (runtime foot lock A/B; default off)\n"
                "  --secondary-foot-lock (display-layer double-support foot anchor; default off)\n"
                "  --no-turn-pivot (A/B: disable the support-foot pivot lock during camera turns)\n"
                "  --no-stride-lock (A/B: disable the zero-slip stride velocity lock)\n"
                "  --stride-lock (A/B: force the non-physical zero-slip stride velocity lock)\n"
                "  --contact-impulse (ankle-anchored foot-lock constraint impulse; no speed cap)\n"
                "  --trace-contact (per-tick contact / traction / slip trace)\n"
                "  --trace-coupling (per-tick coupling reconcile: residual / offset / height)\n"
                "  --trace-timing (per-120-tick phase timings: move / query / runtime / pose / ground / contacts)\n"
                "  --trace-mm (per-tick motion matching: clip / frame / cost / evaluated / search us / foot lock / "
                "quality)\n"
                "  --contact-probe (grounding gate + terrain friction + foot-slip gate)\n"
                "  --direction-probe (per-direction W/A/S/D foot slip + pose jitter)\n"
                "  --quick-stop-probe (A -> D reverse brake: stop before turning)\n"
                "  --direction-prediction-probe (WASD straight vs view-turn arc prediction)\n"
                "  --prediction-track-probe (predicted 0.2-1.2 s path vs actual displacement)\n"
                "  --input-buffer-probe (WA->S key noise, release grace, A->D snap)\n"
                "  --jitter-probe (fast A/D alternation must not translate)\n"
                "  --enter-probe (Idle -> Shift+direction: Enter windup must not move, no handoff stall)\n"
                "  --key-brake-probe (movement keys only: leg brake coefficient + reverse push)\n"
                "  --camera-turn-probe (hold direction + spin camera: velocity follows, no skating)\n"
                "  --brake-foot-probe (brake/stop/turn: no glued foot or leg flash)\n"
                "  --side-drive-probe (side run: acceleration must land on the drive leg's stance)\n"
                "  --run-steer-probe (run direction change: WA->WD / W->WA must steer, not stop at Idle)\n"
                "  --hardcut-probe (clip switch must keep an active transition)\n"
                "  --foot-debug\n"
                "      画脚底→目标、目标→支撑面与支撑法线；--trace-ground 逐 tick 打印同样的数值\n"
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
                if (std::strcmp(argument, "--jog-backward-probe") == 0)
                {
                    OutOptions.JogBackwardProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--speed-slip-probe") == 0)
                {
                    OutOptions.SpeedSlipProbe = true;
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
                if (std::strcmp(argument, "--auto-strafe") == 0)
                {
                    OutOptions.AutoStrafe = true;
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
                if (std::strcmp(argument, "--fused-terrain-probe") == 0)
                {
                    OutOptions.FusedTerrainProbe = true;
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
                if (std::strcmp(argument, "--no-foot-grounding") == 0)
                {
                    OutOptions.FootGrounding = false;
                    continue;
                }
                if (std::strcmp(argument, "--no-foot-body-follow") == 0)
                {
                    // A/B：关掉"身体按脚部需求预判下探"，退回只吸收胶囊跳变的旧时序。
                    OutOptions.FootBodyFollow = false;
                    continue;
                }
                if (std::strcmp(argument, "--foot-debug") == 0)
                {
                    OutOptions.DrawFootGrounding = true;
                    continue;
                }
                if (std::strcmp(argument, "--trace-ground") == 0)
                {
                    OutOptions.TraceGround = true;
                    continue;
                }
                if (std::strcmp(argument, "--no-contact") == 0)
                {
                    OutOptions.ContactLocomotion = false;
                    OutOptions.ContactExplicit = true;
                    continue;
                }
                if (std::strcmp(argument, "--contact") == 0)
                {
                    OutOptions.ContactLocomotion = true;
                    OutOptions.ContactExplicit = true;
                    continue;
                }
                if (std::strcmp(argument, "--no-contact-gating") == 0)
                {
                    OutOptions.ContactGating = false;
                    continue;
                }
                if (std::strcmp(argument, "--no-material-friction") == 0)
                {
                    OutOptions.MaterialFriction = false;
                    continue;
                }
                if (std::strcmp(argument, "--no-ground-follow") == 0)
                {
                    // A/B：退回"胶囊底部球面接触决定身体高度"的旧行为（坡上悬空 + 台阶被挤住）。
                    OutOptions.GroundFollow = false;
                    continue;
                }
                if (std::strcmp(argument, "--vertical-snap") == 0)
                {
                    // A/B：接地只清竖直速度（旧口径），不做沿支撑面法线的支撑冲量。
                    OutOptions.SupportImpulse = false;
                    continue;
                }
                if (std::strcmp(argument, "--no-slip-governor") == 0)
                {
                    OutOptions.SlipGovernor = false;
                    continue;
                }
                if (std::strcmp(argument, "--slip-governor") == 0)
                {
                    OutOptions.SlipGovernor = true;
                    continue;
                }
                if (std::strcmp(argument, "--no-foot-lock") == 0)
                {
                    OutOptions.FootLock = false;
                    continue;
                }
                if (std::strcmp(argument, "--foot-lock") == 0)
                {
                    OutOptions.FootLock = true;
                    continue;
                }
                if (std::strcmp(argument, "--secondary-foot-lock") == 0)
                {
                    OutOptions.SecondaryFootLock = true;
                    continue;
                }
                if (std::strcmp(argument, "--no-turn-pivot") == 0)
                {
                    OutOptions.TurnPivot = false;
                    continue;
                }
                if (std::strcmp(argument, "--no-stride-lock") == 0)
                {
                    OutOptions.StrideLockedVelocity = false;
                    continue;
                }
                if (std::strcmp(argument, "--stride-lock") == 0)
                {
                    OutOptions.StrideLockedVelocity = true;
                    continue;
                }
                if (std::strcmp(argument, "--trace-contact") == 0)
                {
                    OutOptions.TraceContact = true;
                    continue;
                }
                if (std::strcmp(argument, "--trace-coupling") == 0)
                {
                    OutOptions.TraceCoupling = true;
                    continue;
                }
                if (std::strcmp(argument, "--trace-timing") == 0)
                {
                    OutOptions.TraceTiming = true;
                    continue;
                }
                if (std::strcmp(argument, "--trace-mm") == 0)
                {
                    OutOptions.TraceMm = true;
                    continue;
                }
                if (std::strcmp(argument, "--contact-probe") == 0)
                {
                    OutOptions.ContactProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--direction-probe") == 0)
                {
                    OutOptions.DirectionProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--contact-impulse") == 0)
                {
                    OutOptions.ContactImpulse = true;
                    continue;
                }
                if (std::strcmp(argument, "--quick-stop-probe") == 0)
                {
                    OutOptions.QuickStopProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--direction-prediction-probe") == 0)
                {
                    OutOptions.DirectionPredictionProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--prediction-track-probe") == 0)
                {
                    OutOptions.PredictionTrackProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--input-buffer-probe") == 0)
                {
                    OutOptions.InputBufferProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--jitter-probe") == 0)
                {
                    OutOptions.JitterProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--enter-probe") == 0)
                {
                    OutOptions.EnterProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--key-brake-probe") == 0)
                {
                    OutOptions.KeyBrakeProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--camera-turn-probe") == 0)
                {
                    OutOptions.CameraTurnProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--brake-foot-probe") == 0)
                {
                    OutOptions.BrakeFootProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--side-drive-probe") == 0)
                {
                    OutOptions.SideDriveProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--run-steer-probe") == 0)
                {
                    OutOptions.RunSteerProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--hardcut-probe") == 0)
                {
                    OutOptions.HardCutProbe = true;
                    continue;
                }
                if (std::strcmp(argument, "--per-foot-surface") == 0)
                {
                    OutOptions.PerFootSurfaceVelocity = true;
                    continue;
                }
                if (std::strcmp(argument, "--no-reverse-brake") == 0)
                {
                    OutOptions.ReverseBrake = false;
                    continue;
                }
                if (std::strcmp(argument, "--replay-visual") == 0)
                {
                    OutOptions.ReplayVisual = true;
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
                        // 也接受 "x z" 两个 token：cmd 会把逗号当参数分隔符，启动器虽然会把
                        // 它们拼回去，但直接调 exe 的人会踩同一个坑。
                        if (((index + 1) < argc) && (std::sscanf(value, "%f", &spawnX) == 1) &&
                            (std::sscanf(argv[++index], "%f", &spawnZ) == 1))
                        {
                            OutOptions.Spawn = Math::Vec3{spawnX, 0.0F, spawnZ};
                            continue;
                        }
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

        /** @return 两个路径指向同一文件；任一不存在时返回 false。 */
        [[nodiscard]] bool SameFile(const std::string& InLeft, const std::string& InRight) noexcept
        {
            if (InLeft.empty() || InRight.empty())
            {
                return false;
            }
            std::error_code error;
            return std::filesystem::equivalent(InLeft, InRight, error) && !error;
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

        /** @return 由命令行折出的内核位移层设置（装配与场景切换共用一份）。 */
        [[nodiscard]] LabKernelSettings MakeKernelSettings(const Options& InOptions) noexcept
        {
            LabKernelSettings settings{};
            settings.Enabled = InOptions.ContactLocomotion;
            settings.ContactGating = InOptions.ContactGating;
            settings.MaterialFriction = InOptions.MaterialFriction;
            settings.SlipGovernor = InOptions.SlipGovernor;
            settings.FootLock = InOptions.FootLock;
            settings.ContactImpulseDrive = InOptions.ContactImpulse;
            settings.TraceContact = InOptions.TraceContact;
            settings.PerFootSurfaceVelocity = InOptions.PerFootSurfaceVelocity;
            settings.GroundFollow = InOptions.GroundFollow;
            settings.SupportImpulse = InOptions.SupportImpulse;
            const LabMoveConfig defaults{};
            settings.HeightMeters = static_cast<double>(defaults.HeightMeters);
            settings.StepHeightMeters = static_cast<double>(defaults.StepHeightMeters);
            settings.CapsuleRadiusMeters = static_cast<double>(defaults.RadiusMeters);
            return settings;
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

            // 生成的 Jog_Enter 补充包放在独立目录 Demo/Assets/JogEntrySupplement/。
            // 路径必须走资产根（CBL_DEMO_ASSET_DIR）而不是相对当前目录：ctest 从
            // 构建目录启动宿主时，相对路径会在“文件不存在”分支里被静默跳过，
            // 起跑片段整体消失。
            if (!InOptions.NoSupplement)
            {
                // 与 UAL 一致：--rm 用 _RM 变体（root 带位移），否则用原地版。
                const std::string inPlace{ResolveRootMotionTurnPath("JogEntrySupplement", "UAL_JogEntry.glb")};
                const std::string rootMotion{ResolveRootMotionTurnPath("JogEntrySupplement", "UAL_JogEntry_RM.glb")};
                const std::string preferred{InOptions.RootMotionAssets ? rootMotion : inPlace};
                const std::string fallback{InOptions.RootMotionAssets ? inPlace : rootMotion};
                const std::string& entrySupplement{FileExists(preferred.c_str()) ? preferred : fallback};
                if (FileExists(entrySupplement.c_str()))
                {
                    (void)Asset::LoadAnimationSupplement(entrySupplement.c_str(), InOutApp.Asset);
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
                        // --rm 时主资产就是 UAL1_RM：直接复用，避免把 8.5k 顶点的完整资产
                        // 再解析一遍。其余情况只需要节点与动画通道，走动画专用加载。
                        Asset::GltfAsset rootMotionAsset{};
                        const bool reusePrimary{InOptions.RootMotionAssets && SameFile(rootMotionPath, modelPath)};
                        const Asset::GltfAsset& source{reusePrimary ? InOutApp.Asset : rootMotionAsset};
                        if (!reusePrimary && !Asset::LoadGltfAnimations(rootMotionPath.c_str(), rootMotionAsset))
                        {
                            continue;
                        }
                        std::string appendError{};
                        if (HostAnim::AppendRootMotionTurnClips(
                                InOutApp.MotionAssets, InOutApp.Asset, source, appendError))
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
                    NormalizeLocomotionPhase(database);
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
            if (!InOutApp.MotionMatchingReady)
            {
                // Motion Matching 是唯一的姿态来源；初始化失败时不能静默回退，
                // 否则 T-pose/冻结姿态会被误读成动画 bug。
                std::fprintf(stderr, "motion matching unavailable; the animation lab requires it\n");
                return false;
            }
            // 奔跑/冲刺片段与速度在数据库可用后解析一次；缺失片段在这里统一降级。
            ResolveSprintProfile(InOutApp);

            // CBL 内核位移层：参考世界、足部探针与接地读数。装配失败时退回输入积分，
            // 并把原因打出来——融合档静默退化成纯动画是最难查的一类故障。
            if (InOptions.ContactLocomotion)
            {
                if (InitializeLabKernel(InOutApp, MakeKernelSettings(InOptions)))
                {
                    std::printf("contact locomotion: kernel authority enabled\n");
                }
                else
                {
                    std::fprintf(stderr, "contact locomotion unavailable; falling back to input-driven movement\n");
                }
            }
            return true;
        }

    }  // namespace

}  // namespace Cbl::Demo::AnimationLab

namespace Cbl::Demo
{
    using namespace Cbl::Demo::AnimationLab;

    int RunAnimationLab(int argc, char** argv, bool InAnimationSubset)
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
        // --mode animation 是 Demo 的纯动画子集：不启动内核角色。显式 --contact 仍可覆盖，
        // 用于在同一入口下对比融合档。
        if (InAnimationSubset && !options.ContactExplicit)
        {
            options.ContactLocomotion = false;
        }
        if ((options.TerrainProbe || options.PredictionProbe || options.FusedTerrainProbe) && !options.SceneSpecified)
        {
            // 三个探针都按测试地形的墙/台阶/坡读数；未显式指定场景时自动切过去。
            options.Scene = LabScene::Course;
        }
        if (options.TerrainProbe && (options.Scene != LabScene::Course))
        {
            std::fprintf(stderr, "--terrain-probe requires --scene course\n");
            return 2;
        }
        if (options.FusedTerrainProbe && (options.Scene != LabScene::Course))
        {
            std::fprintf(stderr, "--fused-terrain-probe requires --scene course\n");
            return 2;
        }
        if (options.PredictionProbe && (options.Scene != LabScene::Course))
        {
            std::fprintf(stderr, "--prediction-probe requires --scene course\n");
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
        // 探针分发表：flag、入口与失败码放在一起；新增探针只加一行。
        struct ProbeBinding
        {
            bool Options::* Flag;
            LabProbeFn Run;
            int32_t FailureCode;
        };
        constexpr std::array<ProbeBinding, 37> ProbeBindings{{
            {&Options::ContactProbe, RunContactProbe, 3},
            {&Options::DirectionProbe, RunDirectionProbe, 3},
            {&Options::QuickStopProbe, RunQuickStopProbe, 3},
            {&Options::DirectionPredictionProbe, RunDirectionPredictionProbe, 3},
            {&Options::InputBufferProbe, RunInputBufferProbe, 3},
            {&Options::JitterProbe, RunJitterProbe, 3},
            {&Options::EnterProbe, RunEnterProbe, 3},
            {&Options::KeyBrakeProbe, RunKeyBrakeProbe, 3},
            {&Options::CameraTurnProbe, RunCameraTurnProbe, 3},
            {&Options::BrakeFootProbe, RunBrakeFootProbe, 3},
            {&Options::SideDriveProbe, RunSideDriveProbe, 3},
            {&Options::RunSteerProbe, RunRunSteerProbe, 3},
            {&Options::HardCutProbe, RunHardCutProbe, 3},
            {&Options::TerrainProbe, RunTerrainProbe, 3},
            {&Options::FusedTerrainProbe, RunFusedTerrainProbe, 3},
            {&Options::PredictionProbe, RunPredictionProbe, 3},
            {&Options::PredictionTrackProbe, RunPredictionTrackProbe, 3},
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
            {&Options::JogBackwardProbe, RunJogBackwardProbe, 3},
            {&Options::SpeedSlipProbe, RunSpeedSlipProbe, 3},
            {&Options::ContinuousProbe, RunContinuousProbe, 3},
            {&Options::Native8Probe, RunNative8Probe, 3},
            {&Options::OppositeProbe, RunOppositeProbe, 3},
            {&Options::Keyboard8WayProbe, RunKeyboard8WayProbe, 3},
            {&Options::Headless, RunHeadless, 1},
        }};
        const auto isProbeRequested = [&options](const ProbeBinding& InBinding) noexcept
        { return options.*(InBinding.Flag); };
        // 探针 / headless / 录制自检 / 回放各自带场景：保持它们的既有默认。
        const bool probeRequested{options.RecordSelfTest || (options.ReplayPath != nullptr) ||
                                  std::any_of(ProbeBindings.begin(), ProbeBindings.end(), isProbeRequested)};
        if (!options.SceneSpecified && !probeRequested)
        {
            // 交互式展示默认打开课程地形：直接启动就能看到墙、台阶与坡。场景在 LoadLab
            // 之前选定，内核参考世界因此只装配一次，不再先建平地再重装课程地形。
            options.Scene = LabScene::Course;
            std::printf("scene: course (interactive default; pass --scene flat for flat ground)\n");
            (void)std::fflush(stdout);
        }

        LabSettings settings{};
        settings.Inertialization =
            (options.ReplayPath != nullptr) ? replayHeader.Inertialization : !options.CrossfadeTransition;
        settings.FootGrounding = options.FootGrounding;
        settings.FootBodyFollow = options.FootBodyFollow;
        settings.ContactLocomotion = options.ContactLocomotion;
        settings.ContactGating = options.ContactGating;
        settings.MaterialFriction = options.MaterialFriction;
        settings.SlipGovernor = options.SlipGovernor;
        settings.FootLock = options.FootLock;
        settings.SecondaryFootLock = options.SecondaryFootLock;
        settings.TurnPivot = options.TurnPivot;
        settings.StrideLockedVelocity = options.StrideLockedVelocity;
        settings.ReverseBrake = options.ReverseBrake;
        settings.CameraFreeze = options.CameraFreeze;
        settings.TraceCoupling = options.TraceCoupling;
        settings.TraceTiming = options.TraceTiming;
        settings.TraceMm = options.TraceMm;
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
        if ((options.ReplayPath != nullptr) && !options.ReplayVisual)
        {
            return RunReplay(app, replayHeader, replaySamples, options.TraceGround) ? 0 : 3;
        }
        for (const ProbeBinding& binding : ProbeBindings)
        {
            if (options.*(binding.Flag))
            {
                return binding.Run(app, options) ? 0 : binding.FailureCode;
            }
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

        // 视觉回放：把录制里的按键与相机逐 tick 喂给同一条渲染路径，截图/录像能直接
        // 复现报告里的那一帧。
        if (options.ReplayVisual)
        {
            app.Movement = LabMoveState{};
            ResetPivot(app);
            (void)app.MotionRuntime.Restart(MakeMotionConfig(app, replayHeader.Diagonal));
            (void)ConfigureContinuousLocomotion(app, replayHeader.Continuous, false);
            app.Player.SetClip(app.Animations.Idle);
            app.Player.SetTime(0.0F);
            std::printf("replay-visual: %zu ticks from %s\n", replaySamples.size(), options.ReplayPath);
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

        // 视觉回放的游标与按键缓冲。
        std::size_t replayTick{0U};
        std::array<bool, SDL_SCANCODE_COUNT> replayKeys{};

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
        if (options.AutoStrafe)
        {
            // **纯横移**：只按 A/D，不按 W。身体朝向控制帧（侧对斜坡），位移沿坡向——
            // 这是"侧着走上斜坡"的验收姿势（正对斜坡按 W 是另一条路径）。
            autoWalkKeys[SDL_SCANCODE_W] = false;
            autoWalkKeys[SDL_SCANCODE_A] = true;
        }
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
                           : (options.AutoSpin ? autoSpinKeys.data()
                                               : (options.AutoSprint ? autoSprintKeys.data()
                                                                     : ((options.AutoWalk || options.AutoStrafe)
                                                                            ? autoWalkKeys.data()
                                                                            : SDL_GetKeyboardState(nullptr)))))};
            if (options.AutoStrafe)
            {
                // "来回横着走"：每 240 tick（≈4 s）在 A 与 D 之间换向——换向太快（0.67 s）时
                // 加减速吃掉了整段位移，角色原地踏步（实测 4.5 s 只走 0.25 m）。
                const bool leftward{((app.Tick / 240U) % 2U) == 0U};
                autoWalkKeys[SDL_SCANCODE_A] = leftward;
                autoWalkKeys[SDL_SCANCODE_D] = !leftward;
            }
            if (options.ReplayVisual || options.Hidden)
            {
                // 回放与隐藏窗口按**帧**推进而不是按墙钟：每个渲染帧正好一个固定 tick，
                // --frames N 就是第 N 个 tick。隐藏窗口原本会一秒跑上千帧，--frames 与
                // 模拟时间完全脱钩，截图和 --trace-ground 的读数对不上。
                accumulator = options.FixedDeltaSeconds;
            }
            else
            {
                accumulator += std::clamp(wallDelta, 0.0F, 0.1F);
            }
            std::uint32_t steps{0U};
            while ((accumulator >= options.FixedDeltaSeconds) && (steps < 6U))
            {
                accumulator -= options.FixedDeltaSeconds;
                const bool* stepKeys{keys};
                if (options.ReplayVisual)
                {
                    if (replayTick >= replaySamples.size())
                    {
                        running = false;
                        break;
                    }
                    const LabReplaySample& sample{replaySamples[replayTick]};
                    ++replayTick;
                    replayKeys.fill(false);
                    replayKeys[SDL_SCANCODE_W] = (sample.Keys & 1U) != 0U;
                    replayKeys[SDL_SCANCODE_A] = (sample.Keys & 2U) != 0U;
                    replayKeys[SDL_SCANCODE_D] = (sample.Keys & 4U) != 0U;
                    replayKeys[SDL_SCANCODE_S] = (sample.Keys & 8U) != 0U;
                    replayKeys[SDL_SCANCODE_LSHIFT] = (sample.Keys & 16U) != 0U;
                    replayKeys[SDL_SCANCODE_RSHIFT] = (sample.Keys & 16U) != 0U;
                    camera.SetOrbitAngles(sample.OrbitYaw, sample.OrbitPitch);
                    camera.SetDistance(sample.Distance);
                    camera.SetTarget({sample.Target[0], sample.Target[1], sample.Target[2]});
                    stepKeys = replayKeys.data();
                }
                TickLab(app, app.Scene.GetCollision(), camera, stepKeys, options.FixedDeltaSeconds, moveConfig);
                if (!options.ReplayVisual)
                {
                    // 只平滑注视点高度：楼梯/台阶的根高度阶跃不再直接带起画面，
                    // 水平方向仍即时跟随，避免角色走出画面。
                    camera.SetTarget(Scene::SmoothFollowTarget(
                        cameraFollow,
                        {app.Movement.Position.x, app.Movement.Position.y + 1.0F, app.Movement.Position.z},
                        options.FixedDeltaSeconds));
                }
                if (options.TraceGround)
                {
                    const FootGroundingDebug& ground{app.GroundingDebug};
                    // 身体（胶囊模型原点）与可见高度（身体 + 显示根偏移）逐 tick 打印：坡面 / 台阶的
                    // "一跳一跳"是这两列的组合，缺一列就分不清是位移层还是显示层。
                    std::printf("GROUND x=%.3f y=%.4f vis=%.4f root=%+.4f tgt=%+.4f foot=%+.3f",
                                static_cast<double>(app.Movement.Position.x),
                                static_cast<double>(app.Movement.Position.y),
                                static_cast<double>(app.Movement.Position.y + ground.RootOffset),
                                static_cast<double>(ground.RootOffset),
                                static_cast<double>(ground.RootTarget),
                                static_cast<double>(app.Kernel.Ground.FootBottomZRaw) / 16777216.0);
                    for (std::uint32_t foot{0U}; foot < ground.FootCount; ++foot)
                    {
                        std::printf(" | f%u ph%u clr%+.3f lift%+.3f rest%+.3f p%.2f soleY=%.3f tgtY=%.3f surfY=%.3f "
                                    "flags=%u",
                                    foot,
                                    static_cast<unsigned>(ground.Phase[foot]),
                                    static_cast<double>(ground.Clearance[foot]),
                                    static_cast<double>(ground.Lift[foot]),
                                    static_cast<double>(ground.RestShift[foot]),
                                    static_cast<double>(ground.PitchWeight[foot]),
                                    static_cast<double>(ground.SoleWorld[foot].Y),
                                    static_cast<double>(ground.TargetWorld[foot].Y),
                                    static_cast<double>(ground.SurfaceHeight[foot]),
                                    ground.Flags[foot]);
                    }
                    std::printf("\n");
                }
                RecordLabSample(recorder, app, camera, stepKeys);
                ++steps;
                if (options.ReplayVisual || options.Hidden)
                {
                    accumulator = 0.0F;
                }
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
                // 标题里带构建时间：截图/录像能直接确认跑的是哪一版可执行文件。
                std::snprintf(windowTitle,
                              sizeof(windowTitle),
                              "CBL Animation Lab [%s %s] | %s | keys %s | bv %+.0f cv %+.0f vb %+.0f | cost %.3f | "
                              "blend %.2f | pred %s%s | REC",
                              __DATE__,
                              __TIME__,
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
