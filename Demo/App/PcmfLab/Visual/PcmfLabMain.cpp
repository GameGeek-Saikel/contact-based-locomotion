// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PcmfLabMain.cpp
 * @brief PCMF pure-animation preview: the minimal PCML loop plus a debug scene.
 *
 * The preview runs the host reference body and the PCMF pose solve at a fixed tick. It
 * draws only host-side debug geometry: the FK skeleton, soles, anchors, contact points,
 * support normals, force and aim arrows. The renderer converts kernel coordinates
 * (X/Y horizontal, Z up) to the demo frame (X/Z horizontal, Y up) at the drawing
 * boundary; no simulation value uses the demo frame.
 */

#include <Demo/App/PcmfLab/Pcml.h>
#include <Demo/App/PcmfLab/UalPreview.h>

#include <Modes.h>

#include <Demo/Kit/Config/MotionForceConfig.h>
#include <Demo/Kit/Core/Screenshot.h>
#include <Demo/Kit/Core/Window.h>
#include <Demo/Kit/Debug/DebugDraw.h>
#include <Demo/Kit/Log/DemoLog.h>
#include <Demo/Kit/Math/Types.h>
#include <Demo/Kit/Render/SceneRenderer.h>
#include <Demo/Kit/Scene/Camera.h>
#include <Demo/Kit/Scene/TestScene.h>

#include <SDL3/SDL.h>
#include <glad/glad.h>

#include <imgui.h>
#include <backends/imgui_impl_opengl3.h>
#include <backends/imgui_impl_sdl3.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace
{
    namespace Coupling = Cbl::Kernel::Coupling;
    namespace Debug = Cbl::Demo::Debug;
    namespace ForceConfig = Cbl::Demo::Config;
    namespace Log = Cbl::Demo::Log;
    namespace Math = Cbl::Demo::Math;
    namespace Pcml = Cbl::Demo::PcmfLab;

    namespace PcmfLab = Cbl::Demo::PcmfLab;
    namespace Pcmf = Cbl::Pcmf;
    namespace Scene = Cbl::Demo::Scene;

    constexpr int32_t PanelWidth{520};

    const char* gShowcaseLayer{"Demo body"};

    Cbl::Demo::ShowcaseLayer gActiveLayer{Cbl::Demo::ShowcaseLayer::Fused};

    std::uint8_t gTerrainRequest{0xFFU};

    Log::Session* gLog{nullptr};

    const char* gForceConfigPath{nullptr};

    std::size_t gForceConfigEntries{0U};

    char gActiveForceClip[40]{};

    Pcml::PcmlForceTuning gActiveForceTuning{};

    constexpr const char* DefaultForceConfigPath{CBL_DEMO_ASSET_DIR "/Config/MotionForceConfig.toml"};

    bool gForceConfigLoaded{false};

    bool gAutoDriveEnabled{false};

    Pcml::PcmlInput gLastInput{};

    char gTransition[96]{};

    std::uint32_t gPreviousTopPrimitive{0xFFFFFFFFU};

    char gPreviousTopName[40]{};

    std::uint32_t gActiveForceMatches{0U};

    bool gSlipBudgetWarned{false};

    constexpr int32_t DefaultHeadlessFrames{240};
    constexpr float GridHalfExtent{20.0F};

    /**
     * @brief Kernel Z-up to demo Y-up.
     *
     * This is the inverse of the kernel's `M = R_x(90)` view change, so kernel +Y
     * (body forward) becomes demo **-Z**. The UAL avatar renders with `yaw + pi`, which
     * faces the same -Z; both sides of the debug overlay therefore agree in all three
     * axes. Using `(X, Z, Y)` instead mirrors the forward axis and leaves the avatar
     * walking opposite to the debug skeleton.
     */
    [[nodiscard]] Math::Vec3 ToDemo(const Pcmf::Vector3& InKernel) noexcept
    {
        return Math::Vec3{InKernel.X, InKernel.Z, -InKernel.Y};
    }

    [[nodiscard]] Math::Vec3 ToDemo(const Coupling::MotionVector& InRaw) noexcept
    {
        return Math::Vec3{static_cast<float>(InRaw.X) / 4096.0F,
                          static_cast<float>(InRaw.Z) / 4096.0F,
                          -static_cast<float>(InRaw.Y) / 4096.0F};
    }

    [[nodiscard]] Math::Vec3 ToDemoDirection(const Coupling::MotionDirection& InRaw) noexcept
    {
        return Math::Vec3{static_cast<float>(InRaw.X) / 32767.0F,
                          static_cast<float>(InRaw.Z) / 32767.0F,
                          -static_cast<float>(InRaw.Y) / 32767.0F};
    }

    [[nodiscard]] const char* DefaultUalModelPath() noexcept
    {
        return CBL_DEMO_ASSET_DIR "/UniversalAnimationLibrary/UAL1.glb";
    }

    /** UAL2 supplies the Walk_Fwd/Bwd/L/R family that UAL1 does not author. */
    [[nodiscard]] const char* DefaultUalSupplementPath() noexcept
    {
        return CBL_DEMO_ASSET_DIR "/UniversalAnimationLibrary2/UAL2.glb";
    }

    [[nodiscard]] const char* TerrainNameFromIndex(std::uint8_t InTerrain) noexcept
    {
        switch (InTerrain)
        {
            case 1U:
                return "course";
            case 2U:
                return "slope";
            case 3U:
                return "stairs";
            case 0U:
            default:
                return "flat";
        }
    }

    void BuildRenderScene(std::uint8_t InTerrain, Scene::TestScene& OutScene, float InCenterY = 0.0F) noexcept
    {
        switch (InTerrain)
        {
            case 1U:
                OutScene.BuildCourse();
                break;
            case 2U:
                OutScene.BuildInfinite(Scene::InfiniteProfile::Slope, InCenterY);
                break;
            case 3U:
                OutScene.BuildInfinite(Scene::InfiniteProfile::Stairs, InCenterY);
                break;
            case 0U:
                OutScene.BuildInfinite(Scene::InfiniteProfile::Flat, InCenterY);
                break;
            default:
                OutScene.BuildFlat();
                break;
        }
    }

    [[nodiscard]] const char* TickKindName(Coupling::PlanTickKind InKind) noexcept
    {
        return (InKind == Coupling::PlanTickKind::Lease) ? "Lease" : "Replan";
    }

    [[nodiscard]] const char* PlanStateName(Coupling::PlanState InState) noexcept
    {
        switch (InState)
        {
            case Coupling::PlanState::NoPlan:
                return "none";
            case Coupling::PlanState::Draft:
                return "draft";
            case Coupling::PlanState::Committed:
                return "committed";
            case Coupling::PlanState::Rejected:
                return "rejected";
            default:
                return "?";
        }
    }

    [[nodiscard]] const char* ContactName(Coupling::ContactState InState) noexcept
    {
        switch (InState)
        {
            case Coupling::ContactState::Swing:
                return "swing";
            case Coupling::ContactState::Confirmed:
                return "confirmed";
            case Coupling::ContactState::PlanConfirmedSpeculative:
                return "speculative";
            case Coupling::ContactState::UnpredictedTransition:
                return "unpredicted";
            default:
                return "?";
        }
    }

    [[nodiscard]] const char* ValidityName(Coupling::PredictionValidity InValidity) noexcept
    {
        switch (InValidity)
        {
            case Coupling::PredictionValidity::Fallback:
                return "fallback";
            case Coupling::PredictionValidity::Uncertain:
                return "uncertain";
            case Coupling::PredictionValidity::Stable:
                return "stable";
            default:
                return "?";
        }
    }

    struct FlagName
    {
        std::uint32_t Bit{0U};

        const char* Name{""};
    };

    void AppendFlagName(char* InOutBuffer,
                        std::size_t InCapacity,
                        const FlagName* InFlags,
                        std::size_t InCount,
                        std::uint32_t InBits) noexcept
    {
        bool first{true};
        for (std::size_t index{0U}; index < InCount; ++index)
        {
            if ((InBits & InFlags[index].Bit) == 0U)
            {
                continue;
            }
            const std::size_t used{std::strlen(InOutBuffer)};
            if (used >= (InCapacity - 2U))
            {
                return;
            }
            std::snprintf(InOutBuffer + used, InCapacity - used, "%s%s", first ? "" : "|", InFlags[index].Name);
            first = false;
        }
        if (first)
        {
            const std::size_t used{std::strlen(InOutBuffer)};
            std::snprintf(InOutBuffer + used, InCapacity - used, "-");
        }
    }

    constexpr FlagName QualityFlags[]{
        {static_cast<std::uint32_t>(Coupling::MotionQualityFlag::SolveFailed), "SolveFailed"},
        {static_cast<std::uint32_t>(Coupling::MotionQualityFlag::ReachClamped), "ReachClamped"},
        {static_cast<std::uint32_t>(Coupling::MotionQualityFlag::NoSupport), "NoSupport"},
        {static_cast<std::uint32_t>(Coupling::MotionQualityFlag::FrameInvalid), "FrameInvalid"},
        {static_cast<std::uint32_t>(Coupling::MotionQualityFlag::OutOfCoverage), "OutOfCoverage"},
        {static_cast<std::uint32_t>(Coupling::MotionQualityFlag::DisplayClamped), "DisplayClamped"},
        {static_cast<std::uint32_t>(Coupling::MotionQualityFlag::ForceClamped), "ForceClamped"},
        {static_cast<std::uint32_t>(Coupling::MotionQualityFlag::PoseOverflow), "PoseOverflow"},
        {static_cast<std::uint32_t>(Coupling::MotionQualityFlag::PlanRejected), "PlanRejected"},
        {static_cast<std::uint32_t>(Coupling::MotionQualityFlag::NullBackend), "NullBackend"},
    };

    constexpr FlagName PredictionFlags[]{
        {static_cast<std::uint32_t>(Coupling::PredictionFlag::Predicted), "Predicted"},
        {static_cast<std::uint32_t>(Coupling::PredictionFlag::Fallback), "Fallback"},
        {static_cast<std::uint32_t>(Coupling::PredictionFlag::PhaseUncertain), "PhaseUncertain"},
        {static_cast<std::uint32_t>(Coupling::PredictionFlag::AnchorUncertain), "AnchorUncertain"},
        {static_cast<std::uint32_t>(Coupling::PredictionFlag::CorrectionClipped), "CorrectionClipped"},
        {static_cast<std::uint32_t>(Coupling::PredictionFlag::Speculative), "Speculative"},
        {static_cast<std::uint32_t>(Coupling::PredictionFlag::ContactHole), "ContactHole"},
        {static_cast<std::uint32_t>(Coupling::PredictionFlag::DebtSaturated), "DebtSaturated"},
        {static_cast<std::uint32_t>(Coupling::PredictionFlag::DebtUnrepaid), "DebtUnrepaid"},
    };

    constexpr FlagName LedgerFlags[]{
        {static_cast<std::uint32_t>(Coupling::MotionEvent::PlanApplied), "PlanApplied"},
        {static_cast<std::uint32_t>(Coupling::MotionEvent::PlanCommitted), "PlanCommitted"},
        {static_cast<std::uint32_t>(Coupling::MotionEvent::PlanRefresh), "PlanRefresh"},
        {static_cast<std::uint32_t>(Coupling::MotionEvent::PlanChanged), "PlanChanged"},
        {static_cast<std::uint32_t>(Coupling::MotionEvent::LeaseExtended), "LeaseExtended"},
        {static_cast<std::uint32_t>(Coupling::MotionEvent::LeaseExpired), "LeaseExpired"},
        {static_cast<std::uint32_t>(Coupling::MotionEvent::AnchorsReleased), "AnchorsReleased"},
        {static_cast<std::uint32_t>(Coupling::MotionEvent::PredictionFallback), "PredictionFallback"},
    };

    void DrawGrid(Debug::DebugDraw& InOutDraw) noexcept
    {
        constexpr Math::Vec3 gridColor{0.18F, 0.21F, 0.25F};
        constexpr Math::Vec3 axisColor{0.30F, 0.45F, 0.38F};
        for (int32_t index{static_cast<int32_t>(-GridHalfExtent)}; index <= static_cast<int32_t>(GridHalfExtent);
             ++index)
        {
            const float offset{static_cast<float>(index)};
            InOutDraw.AddLine({-GridHalfExtent, 0.002F, offset},
                              {GridHalfExtent, 0.002F, offset},
                              (index == 0) ? axisColor : gridColor);
            InOutDraw.AddLine({offset, 0.002F, -GridHalfExtent},
                              {offset, 0.002F, GridHalfExtent},
                              (index == 0) ? axisColor : gridColor);
        }
    }

    void DrawSkeleton(Debug::DebugDraw& InOutDraw,
                      const Pcmf::Skeleton& InSkeleton,
                      const Pcmf::WorldPose& InWorld) noexcept
    {
        constexpr Math::Vec3 boneColor{0.35F, 0.78F, 1.0F};
        constexpr Math::Vec3 jointColor{0.85F, 0.92F, 1.0F};
        const std::uint32_t count{std::min({InSkeleton.JointCount, InWorld.JointCount, Pcmf::MaxSkeletonJoints})};
        for (std::uint32_t index{0U}; index < count; ++index)
        {
            const Pcmf::Joint& joint{InSkeleton.Joints[index]};
            if ((joint.Parent != 0xFFFFFFFFU) && (joint.Parent < count))
            {
                InOutDraw.AddLine(ToDemo(InWorld.Joints[joint.Parent].Translation),
                                  ToDemo(InWorld.Joints[index].Translation),
                                  boneColor);
            }
            InOutDraw.AddCross(ToDemo(InWorld.Joints[index].Translation), 0.030F, jointColor);
        }
    }

    void DrawSolesAndFeet(Debug::DebugDraw& InOutDraw,
                          const Pcmf::Skeleton& InSkeleton,
                          const Pcmf::WorldPose& InWorld) noexcept
    {
        constexpr Math::Vec3 soleColor{0.95F, 0.72F, 0.25F};
        const std::uint32_t limbs{std::min(InSkeleton.LimbCount, Pcmf::MaxSkeletonLimbs)};
        for (std::uint32_t limb{0U}; limb < limbs; ++limb)
        {
            const Pcmf::LimbChain& chain{InSkeleton.Limbs[limb]};
            if (chain.AnkleJoint >= InWorld.JointCount)
            {
                continue;
            }
            const Pcmf::Transform& ankle{InWorld.Joints[chain.AnkleJoint]};
            Pcmf::Vector3 previous{};
            for (std::uint32_t point{0U}; point < Pcmf::MaxSolePoints; ++point)
            {
                const Pcmf::Vector3 world{
                    Pcmf::Add(ankle.Translation, Pcmf::Rotate(ankle.Rotation, chain.SolePoints[point]))};
                InOutDraw.AddCross(ToDemo(world), 0.022F, soleColor);
                if (point > 0U)
                {
                    InOutDraw.AddLine(ToDemo(previous), ToDemo(world), soleColor);
                }
                previous = world;
            }
        }
    }

    void DrawContactEvidence(Debug::DebugDraw& InOutDraw,
                             const Pcml::PcmlLoop& InLoop,
                             const Pcmf::Skeleton& InSkeleton,
                             const Pcmf::WorldPose& InWorld) noexcept
    {
        constexpr Math::Vec3 anchorColor{0.35F, 1.0F, 0.55F};
        constexpr Math::Vec3 contactColor{1.0F, 0.90F, 0.20F};
        constexpr Math::Vec3 normalColor{0.35F, 0.65F, 1.0F};
        constexpr Math::Vec3 forceColor{1.0F, 0.45F, 0.20F};

        const Coupling::MotionReport& report{InLoop.GetReport()};
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            const Coupling::MotionAnchor& anchor{report.Anchors[limb]};
            if (anchor.Valid == 0U)
            {
                continue;
            }
            const Math::Vec3 anchorPoint{ToDemo(anchor.Point)};
            InOutDraw.AddCross(anchorPoint, 0.11F, anchorColor);
            InOutDraw.AddLine(
                {anchorPoint.x, 0.02F, anchorPoint.z}, {anchorPoint.x, 0.30F, anchorPoint.z}, anchorColor);
        }

        const Coupling::MotionQuery& query{InLoop.GetQuery()};
        for (std::uint32_t index{0U}; index < query.ContactPointCount; ++index)
        {
            const Coupling::MotionContactPoint& contact{query.ContactPoints[index]};
            const Math::Vec3 point{ToDemo(contact.Point)};
            InOutDraw.AddCross(point, 0.035F, contactColor);
            const Math::Vec3 normal{ToDemoDirection(contact.Normal)};
            InOutDraw.AddArrow(point, point + (normal * 0.28F), normalColor, 0.04F);
        }

        const std::uint32_t supportCount{std::min(query.MotionSupportCount, Coupling::MaxMotionSupports)};
        for (std::uint32_t limb{0U}; limb < supportCount; ++limb)
        {
            const Coupling::MotionSupport& support{query.MotionSupports[limb]};
            const Math::Vec3 point{ToDemo(support.Point)};
            const Math::Vec3 normal{ToDemoDirection(support.Normal)};
            InOutDraw.AddArrow(point, point + (normal * 0.18F), normalColor, 0.035F);
            if (support.NormalForce > 0)
            {
                const float load{static_cast<float>(support.LoadShare) / 32767.0F};
                const float length{0.16F + (0.34F * std::clamp(load, 0.0F, 1.0F))};
                InOutDraw.AddArrow({point.x, 0.01F, point.z}, {point.x, 0.01F + length, point.z}, forceColor, 0.05F);
            }
        }

        // A foot outline connects the ankle to the sole centre for readability.
        for (std::uint32_t limb{0U}; limb < std::min(InSkeleton.LimbCount, 2U); ++limb)
        {
            const Pcmf::LimbChain& chain{InSkeleton.Limbs[limb]};
            if (chain.AnkleJoint >= InWorld.JointCount)
            {
                continue;
            }
            const Pcmf::Transform& ankle{InWorld.Joints[chain.AnkleJoint]};
            const Pcmf::Vector3 sole{
                Pcmf::Add(ankle.Translation, Pcmf::Rotate(ankle.Rotation, Pcmf::Vector3{0.0F, 0.11F, -0.08F}))};
            InOutDraw.AddLine(ToDemo(ankle.Translation), ToDemo(sole), anchorColor);
        }
    }

    void DrawBodyAndAim(Debug::DebugDraw& InOutDraw, const Pcml::PcmlLoop& InLoop) noexcept
    {
        const Pcmf::Vector3 body{InLoop.GetBodyPosition()};
        const Math::Vec3 world{ToDemo(body)};
        const Math::Vec3 visibleRoot{ToDemo(InLoop.GetWorldPose().Joints[0].Translation)};
        constexpr Math::Vec3 axisX{0.95F, 0.35F, 0.35F};
        constexpr Math::Vec3 axisY{0.35F, 0.95F, 0.45F};
        constexpr Math::Vec3 axisZ{0.40F, 0.55F, 1.0F};
        constexpr Math::Vec3 rootColor{0.95F, 0.95F, 0.95F};
        constexpr Math::Vec3 aimColor{0.95F, 0.45F, 0.95F};

        InOutDraw.AddCross(world, 0.16F, rootColor);
        InOutDraw.AddLine(world, world + Math::Vec3{0.55F, 0.0F, 0.0F}, axisX);
        InOutDraw.AddLine(world, world + Math::Vec3{0.0F, 0.0F, 0.55F}, axisY);
        InOutDraw.AddLine(world, world + Math::Vec3{0.0F, 0.55F, 0.0F}, axisZ);

        const Pcmf::Vector3 correction{InLoop.GetRootCorrection()};
        if ((correction.X != 0.0F) || (correction.Y != 0.0F) || (correction.Z != 0.0F))
        {
            InOutDraw.AddLine(world, visibleRoot, rootColor);
        }

        const float aimYaw{InLoop.GetBodyYaw() + (static_cast<float>(InLoop.GetQuery().AimYaw) / 65536.0F)};
        const Math::Vec3 aim{-std::sin(aimYaw), 0.0F, std::cos(aimYaw)};
        InOutDraw.AddArrow(
            {world.x, 0.02F, world.z}, {world.x + (aim.x * 1.2F), 0.02F, world.z + (aim.z * 1.2F)}, aimColor, 0.07F);
    }

    void DrawPredictionAndFootholds(Debug::DebugDraw& InOutDraw, const Pcml::PcmlLoop& InLoop) noexcept
    {
        constexpr Math::Vec3 predictedColor{0.55F, 0.85F, 1.0F};
        constexpr Math::Vec3 footholdColor{0.95F, 0.85F, 0.30F};
        const Coupling::PredictedReport& prediction{InLoop.GetPrediction()};
        const std::uint32_t limbCount{std::min<std::uint32_t>(prediction.LimbCount, Coupling::MaxMotionLimbs)};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            const Coupling::PredictedLimb& predicted{prediction.Limbs[limb]};
            if ((predicted.State == Coupling::ContactState::Swing) || (predicted.AnchorAge == 0U))
            {
                continue;
            }
            InOutDraw.AddCross(ToDemo(predicted.Anchor), 0.06F, predictedColor);
        }

        const Coupling::ContactPlan& plan{InLoop.GetQuery().AppliedPlan};
        if (plan.State != Coupling::PlanState::Committed)
        {
            return;
        }
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            if ((plan.SupportScheduleCount == 0U) ||
                (((plan.SupportSchedule[0] & (1U << limb)) == 0U) && (plan.Limbs[limb].PlantTick == 0U)))
            {
                continue;
            }
            const Math::Vec3 foothold{ToDemo(plan.Limbs[limb].Foothold)};
            InOutDraw.AddCross(foothold, 0.09F, footholdColor);
            InOutDraw.AddLine({foothold.x, 0.01F, foothold.z}, {foothold.x, 0.22F, foothold.z}, footholdColor);
        }
    }

    struct VisualOptions
    {
        bool Headless{false};
        bool Trace{false};
        bool Hidden{false};
        bool Help{false};
        bool AutoDrive{false};
        bool KernelBody{false};
        bool UalField{true};
        bool TraceAlign{false};
        float AlignLimit{0.0F};
        bool LogEnabled{true};
        bool LogSelfTest{false};
        bool ForceConfigEnabled{true};
        bool ForceConfigSpecified{false};
        const char* ForceConfigPath{nullptr};
        const char* LogDirectory{nullptr};
        Log::Level MinimumLogLevel{Log::Level::Debug};
        float CameraYaw{1.65F};
        std::uint8_t AutoDrivePreset{1U};

        bool AutoDrivePresetSpecified{false};
        int32_t ForcedPrimitive{-1};
        bool PrimitiveSpecified{false};
        std::uint8_t Terrain{0U};
        bool TerrainSpecified{false};
        int32_t FrameLimit{0};
        float FixedDeltaSeconds{1.0F / 60.0F};
        const char* ScreenshotPath{nullptr};
    };

    void PrintUsage() noexcept
    {
        std::printf("usage: CBLDemo --mode fused|physics|animation [--headless] [--frames N]\n"
                    "                       [--fixed-dt SECONDS] [--trace]\n"
                    "                       [--auto-drive] [--kernel] [--primitive N]\n"
                    "                       [--terrain flat|course|slope|stairs] [--trace-align]\n"
                    "                       [--screenshot PATH] [--hidden] [--help]\n"
                    "  --headless        run without a window and print a summary\n"
                    "  --frames N        stop after N frames/ticks (headless default: %d)\n"
                    "  --fixed-dt S      fixed tick duration in seconds (default: 1/60)\n"
                    "  --trace           print one line per tick\n"
                    "  --auto-drive      deterministic drive (physics/animation layers force it)\n"
                    "  --kernel          use the kernel host backend for body/contact displacement\n"
                    "  --ual             use the UAL-sampled PCMF field (headless/visual)\n"
                    "  --primitive N      force one PCMF animation primitive (-1 blends; default -1)\n"
                    "  --terrain NAME     flat | course | slope | stairs (physics default slope)\n"
                    "  --trace-align     print the UAL/PCMF joint alignment error (UAL layers)\n"
                    "  --align-limit M   fail the run when the worst alignment error exceeds M metres\n"
                    "  --preset N        blended-field movement preset (0-3) for the animation layer\n"
                    "  --camera-yaw RAD  initial orbit yaw (default: 1.65, behind the character)\n"
                    "  --log-dir PATH    log root (default: <exe>/../../logs)\n"
                    "  --no-log          disable the automatic session log\n"
                    "  --log-level L     debug | info | warn | error (default: debug)\n"
                    "  --log-selftest    validate demo.log/input.log/ticks.csv before exit\n"
                    "  --force-config P  per-clip force tuning (default: Demo/Assets/Config/MotionForceConfig.toml)\n"
                    "  --no-force-config disable the per-clip force tuning\n"
                    "  --screenshot P    write a PNG before exit; requires a visual run\n"
                    "  --hidden          create a hidden window for capture\n"
                    "  --help            print this help\n"
                    "input: W/S forward, A/D strafe, Left/Right turn, Shift run, F1 HUD, R reset,\n"
                    "       Ctrl+Q quit; drag to orbit, wheel to zoom\n",
                    DefaultHeadlessFrames);
    }

    [[nodiscard]] bool ParseOptions(int argc, char** argv, VisualOptions& OutOptions) noexcept
    {
        for (int index{1}; index < argc; ++index)
        {
            const char* argument{argv[index]};
            if (std::strcmp(argument, "--headless") == 0)
            {
                OutOptions.Headless = true;
                continue;
            }
            if (std::strcmp(argument, "--trace") == 0)
            {
                OutOptions.Trace = true;
                continue;
            }
            if (std::strcmp(argument, "--hidden") == 0)
            {
                OutOptions.Hidden = true;
                continue;
            }
            if (std::strcmp(argument, "--auto-drive") == 0)
            {
                OutOptions.AutoDrive = true;
                continue;
            }
            if (std::strcmp(argument, "--kernel") == 0)
            {
                OutOptions.KernelBody = true;
                continue;
            }
            if (std::strcmp(argument, "--ual") == 0)
            {
                OutOptions.UalField = true;
                continue;
            }
            if (std::strcmp(argument, "--no-ual") == 0)
            {
                OutOptions.UalField = false;
                continue;
            }
            if (std::strcmp(argument, "--trace-align") == 0)
            {
                OutOptions.TraceAlign = true;
                continue;
            }
            if ((std::strcmp(argument, "--align-limit") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const double parsed{std::strtod(argv[++index], &end)};
                if ((end == argv[index]) || (*end != '\0') || (!std::isfinite(parsed)) || (parsed < 0.0))
                {
                    std::fprintf(stderr, "--align-limit must be a non-negative number of metres\n");
                    return false;
                }
                OutOptions.AlignLimit = static_cast<float>(parsed);
                continue;
            }
            if ((std::strcmp(argument, "--camera-yaw") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const double parsed{std::strtod(argv[++index], &end)};
                if ((end == argv[index]) || (*end != '\0') || (!std::isfinite(parsed)))
                {
                    std::fprintf(stderr, "--camera-yaw must be a finite number of radians\n");
                    return false;
                }
                OutOptions.CameraYaw = static_cast<float>(parsed);
                continue;
            }
            if (std::strcmp(argument, "--no-log") == 0)
            {
                OutOptions.LogEnabled = false;
                continue;
            }
            if (std::strcmp(argument, "--log-selftest") == 0)
            {
                OutOptions.LogSelfTest = true;
                continue;
            }
            if ((std::strcmp(argument, "--log-dir") == 0) && ((index + 1) < argc))
            {
                OutOptions.LogDirectory = argv[++index];
                continue;
            }
            if (std::strcmp(argument, "--no-force-config") == 0)
            {
                OutOptions.ForceConfigEnabled = false;
                continue;
            }
            if ((std::strcmp(argument, "--force-config") == 0) && ((index + 1) < argc))
            {
                OutOptions.ForceConfigPath = argv[++index];
                OutOptions.ForceConfigSpecified = true;
                OutOptions.ForceConfigEnabled = true;
                continue;
            }
            if ((std::strcmp(argument, "--log-level") == 0) && ((index + 1) < argc))
            {
                const char* value{argv[++index]};
                if (std::strcmp(value, "debug") == 0)
                {
                    OutOptions.MinimumLogLevel = Log::Level::Debug;
                }
                else if (std::strcmp(value, "info") == 0)
                {
                    OutOptions.MinimumLogLevel = Log::Level::Info;
                }
                else if ((std::strcmp(value, "warn") == 0) || (std::strcmp(value, "warning") == 0))
                {
                    OutOptions.MinimumLogLevel = Log::Level::Warning;
                }
                else if (std::strcmp(value, "error") == 0)
                {
                    OutOptions.MinimumLogLevel = Log::Level::Error;
                }
                else
                {
                    std::fprintf(stderr, "--log-level must be debug, info, warn, or error\n");
                    return false;
                }
                continue;
            }
            if ((std::strcmp(argument, "--preset") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const long parsed{std::strtol(argv[++index], &end, 10)};
                if ((end == argv[index]) || (*end != '\0') || (parsed < 0L) || (parsed > 3L))
                {
                    std::fprintf(stderr, "--preset must be in [0, 3]\n");
                    return false;
                }
                OutOptions.AutoDrivePreset = static_cast<std::uint8_t>(parsed);
                OutOptions.AutoDrivePresetSpecified = true;
                continue;
            }
            if ((std::strcmp(argument, "--primitive") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const long parsed{std::strtol(argv[++index], &end, 10)};
                if ((end == argv[index]) || (*end != '\0') || (parsed < -1L) || (parsed > 64L))
                {
                    std::fprintf(stderr, "--primitive must be in [-1, 64]\n");
                    return false;
                }
                OutOptions.ForcedPrimitive = static_cast<int32_t>(parsed);
                OutOptions.PrimitiveSpecified = true;
                continue;
            }
            if ((std::strcmp(argument, "--terrain") == 0) && ((index + 1) < argc))
            {
                const char* value{argv[++index]};
                if (std::strcmp(value, "flat") == 0)
                {
                    OutOptions.Terrain = 0U;
                    OutOptions.TerrainSpecified = true;
                }
                else if (std::strcmp(value, "course") == 0)
                {
                    OutOptions.Terrain = 1U;
                    OutOptions.TerrainSpecified = true;
                }
                else if ((std::strcmp(value, "slope") == 0) || (std::strcmp(value, "endless-slope") == 0))
                {
                    OutOptions.Terrain = 2U;
                    OutOptions.TerrainSpecified = true;
                }
                else if (std::strcmp(value, "stairs") == 0)
                {
                    OutOptions.Terrain = 3U;
                    OutOptions.TerrainSpecified = true;
                }
                else
                {
                    std::fprintf(stderr, "--terrain must be flat, course, slope, or stairs\n");
                    return false;
                }
                continue;
            }
            if ((std::strcmp(argument, "--help") == 0) || (std::strcmp(argument, "-h") == 0))
            {
                OutOptions.Help = true;
                continue;
            }
            if ((std::strcmp(argument, "--frames") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const long parsed{std::strtol(argv[++index], &end, 10)};
                if ((end == argv[index]) || (*end != '\0') || (parsed < 0L) || (parsed > 1000000L))
                {
                    std::fprintf(stderr, "--frames must be a non-negative integer\n");
                    return false;
                }
                OutOptions.FrameLimit = static_cast<int32_t>(parsed);
                continue;
            }
            if ((std::strcmp(argument, "--fixed-dt") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const double parsed{std::strtod(argv[++index], &end)};
                if ((end == argv[index]) || (*end != '\0') || (!std::isfinite(parsed)) || (parsed <= 0.0) ||
                    (parsed > 0.5))
                {
                    std::fprintf(stderr, "--fixed-dt must be in (0, 0.5]\n");
                    return false;
                }
                OutOptions.FixedDeltaSeconds = static_cast<float>(parsed);
                continue;
            }
            if ((std::strcmp(argument, "--screenshot") == 0) && ((index + 1) < argc))
            {
                OutOptions.ScreenshotPath = argv[++index];
                continue;
            }
            std::fprintf(stderr, "unknown or incomplete argument: %s\n", argument);
            return false;
        }
        if (OutOptions.Headless && (OutOptions.ScreenshotPath != nullptr))
        {
            std::fprintf(stderr, "--screenshot requires a visual run (remove --headless)\n");
            return false;
        }
        if ((OutOptions.ScreenshotPath != nullptr) && (OutOptions.FrameLimit <= 0))
        {
            std::fprintf(stderr, "--screenshot requires --frames N so the capture point is deterministic\n");
            return false;
        }
        return true;
    }

    [[nodiscard]] Pcml::PcmlConfig MakeConfig(const VisualOptions& InOptions,
                                              float InPelvisHeight,
                                              float InFootHeight) noexcept
    {
        Pcml::PcmlConfig config{};
        config.FixedDeltaSeconds = InOptions.FixedDeltaSeconds;
        config.UseKernelBody = InOptions.KernelBody ? 1U : 0U;
        config.AutoDrive = InOptions.AutoDrive ? 1U : 0U;
        config.ForcedPrimitiveId = InOptions.ForcedPrimitive;
        config.Terrain = InOptions.Terrain;
        if (InPelvisHeight > 0.3F)
        {
            config.BodyHeight = InPelvisHeight;
        }
        if (InFootHeight > 0.0F)
        {
            config.FootHeight = InFootHeight;
        }
        return config;
    }

    [[nodiscard]] Pcml::PcmlInput ReadInput(const bool* InKeys) noexcept
    {
        Pcml::PcmlInput input{};
        input.MoveForward = (InKeys[SDL_SCANCODE_W] ? 1.0F : 0.0F) - (InKeys[SDL_SCANCODE_S] ? 1.0F : 0.0F);
        input.MoveRight = (InKeys[SDL_SCANCODE_D] ? 1.0F : 0.0F) - (InKeys[SDL_SCANCODE_A] ? 1.0F : 0.0F);
        input.Turn = (InKeys[SDL_SCANCODE_LEFT] ? 1.0F : 0.0F) - (InKeys[SDL_SCANCODE_RIGHT] ? 1.0F : 0.0F);
        input.Run = (InKeys[SDL_SCANCODE_LSHIFT] || InKeys[SDL_SCANCODE_RSHIFT]) ? static_cast<std::uint8_t>(1U) : 0U;
        return input;
    }

    [[nodiscard]] Pcml::PcmlInput HeadlessInput(std::uint32_t InFrame, std::uint32_t InFrames) noexcept
    {
        Pcml::PcmlInput input{};
        input.MoveForward = 1.0F;
        input.Run = (InFrame >= (InFrames / 2U)) ? static_cast<std::uint8_t>(1U) : 0U;
        return input;
    }

    /** @return A scripted forward/strafe/back/strafe sequence for the motion-field layer. */
    [[nodiscard]] Pcml::PcmlInput AnimationHeadlessInput(std::uint32_t InFrame, std::uint32_t InFrames) noexcept
    {
        Pcml::PcmlInput input{};
        const float phase{(InFrames > 0U) ? (static_cast<float>(InFrame) / static_cast<float>(InFrames)) : 0.0F};
        if (phase < 0.25F)
        {
            input.MoveForward = 1.0F;
            input.TargetSpeed = 1.0F;
        }
        else if (phase < 0.5F)
        {
            input.MoveRight = 1.0F;
            input.TargetSpeed = 0.8F;
        }
        else if (phase < 0.75F)
        {
            input.MoveForward = -1.0F;
            input.TargetSpeed = 0.8F;
        }
        else
        {
            input.MoveRight = -1.0F;
            input.TargetSpeed = 0.8F;
        }
        input.Run = (phase >= 0.5F) ? 1U : 0U;
        return input;
    }

    [[nodiscard]] const char* RegimeName(std::uint32_t InRegime) noexcept
    {
        switch (static_cast<Coupling::ContactRegime>(InRegime))
        {
            case Coupling::ContactRegime::Walk:
                return "walk";
            case Coupling::ContactRegime::Jog:
                return "jog";
            case Coupling::ContactRegime::Run:
                return "run";
            case Coupling::ContactRegime::Stop:
                return "stop";
            case Coupling::ContactRegime::Turn:
                return "turn";
            case Coupling::ContactRegime::Flight:
                return "flight";
            case Coupling::ContactRegime::Land:
                return "land";
            default:
                return "unknown";
        }
    }

    [[nodiscard]] const char* DirectionName(std::uint32_t InDirection) noexcept
    {
        switch (static_cast<Coupling::GaitDirection>(InDirection))
        {
            case Coupling::GaitDirection::Forward:
                return "forward";
            case Coupling::GaitDirection::Back:
                return "back";
            case Coupling::GaitDirection::StrafeLeft:
                return "strafe-left";
            case Coupling::GaitDirection::StrafeRight:
                return "strafe-right";
            case Coupling::GaitDirection::AimLeft:
                return "aim-left";
            case Coupling::GaitDirection::AimRight:
                return "aim-right";
            default:
                return "unknown";
        }
    }

    /** @brief Update the dominant-pose transition label and the HUD/panel globals. */
    void UpdateMotionFieldState(const Pcml::PcmlLoop& InLoop) noexcept
    {
        const Pcmf::PcmfObservability& observation{InLoop.GetObservability()};
        if (observation.WeightCount == 0U)
        {
            return;
        }
        const std::uint32_t top{observation.Weights[0].PrimitiveId};
        char name[40]{};
        const Pcmf::FieldPrimitiveInfo info{InLoop.GetBackend().GetPrimitiveInfo(top)};
        std::snprintf(name, sizeof(name), "%s", (info.Name[0] != '\0') ? info.Name : "primitive");
        if ((top != gPreviousTopPrimitive) && (gPreviousTopPrimitive != 0xFFFFFFFFU))
        {
            std::snprintf(gTransition,
                          sizeof(gTransition),
                          "%s -> %s (top weight %.2f)",
                          gPreviousTopName,
                          name,
                          static_cast<double>(observation.Weights[0].Weight) / 32767.0);
        }
        gPreviousTopPrimitive = top;
        std::snprintf(gPreviousTopName, sizeof(gPreviousTopName), "%s", name);
    }

    void ResetMotionFieldState() noexcept
    {
        gPreviousTopPrimitive = 0xFFFFFFFFU;
        gPreviousTopName[0] = '\0';
        gTransition[0] = '\0';
    }

    [[nodiscard]] const char* ModeName(Cbl::Demo::ShowcaseLayer InLayer) noexcept
    {
        switch (InLayer)
        {
            case Cbl::Demo::ShowcaseLayer::Physics:
                return "physics";
            case Cbl::Demo::ShowcaseLayer::Animation:
                return "animation";
            case Cbl::Demo::ShowcaseLayer::Fused:
            default:
                return "fused";
        }
    }

    /** @return The command line passed to the layer, with the mode restored. */
    [[nodiscard]] std::string BuildArguments(int argc, char** argv, Cbl::Demo::ShowcaseLayer InLayer)
    {
        std::string arguments{"--mode "};
        arguments += ModeName(InLayer);
        for (int index{1}; index < argc; ++index)
        {
            arguments += ' ';
            const std::string value{(argv[index] != nullptr) ? argv[index] : ""};
            if (value.find(' ') != std::string::npos)
            {
                arguments += '"';
                arguments += value;
                arguments += '"';
            }
            else
            {
                arguments += value;
            }
        }
        return arguments;
    }

    /** Running extremes for the end-of-session summary. */
    struct LogStats
    {
        double MaxSlip{0.0};

        double MaxAlignment{0.0};

        double MinHeight{1.0e9};

        double MaxHeight{-1.0e9};

        double MaxSpeed{0.0};

        double MaxForce{0.0};

        bool Finite{true};

        void Observe(const Pcml::PcmlLoop& InLoop) noexcept
        {
            const Pcmf::Vector3& position{InLoop.GetBodyPosition()};
            const Pcmf::Vector3 velocity{InLoop.GetBodyVelocity()};
            const bool finite{std::isfinite(position.X) && std::isfinite(position.Y) && std::isfinite(position.Z) &&
                              std::isfinite(velocity.X) && std::isfinite(velocity.Y) && std::isfinite(velocity.Z) &&
                              std::isfinite(InLoop.GetBodyYaw()) && std::isfinite(InLoop.GetSpeed())};
            Finite = Finite && finite;
            MinHeight = std::min(MinHeight, static_cast<double>(position.Z));
            MaxHeight = std::max(MaxHeight, static_cast<double>(position.Z));
            MaxSpeed = std::max(MaxSpeed, static_cast<double>(InLoop.GetSpeed()));
            MaxSlip = std::max(
                MaxSlip,
                std::max(static_cast<double>(InLoop.GetFootSlip(0)), static_cast<double>(InLoop.GetFootSlip(1))));
            if (InLoop.HasKernel())
            {
                MaxForce = std::max(MaxForce, static_cast<double>(InLoop.GetKernelTotalForce()));
            }
        }
    };

    [[nodiscard]] Log::TickRecord MakeTickRecord(const Pcml::PcmlLoop& InLoop,
                                                 std::uint64_t InFrame,
                                                 std::uint32_t InTerrain,
                                                 const char* InMode) noexcept
    {
        const Coupling::MotionQuery& query{InLoop.GetQuery()};
        const Coupling::MotionReport& report{InLoop.GetReport()};
        const Pcmf::PcmfObservability& observation{InLoop.GetObservability()};
        Log::TickRecord record{};
        record.Frame = InFrame;
        record.Tick = InLoop.GetTick();
        record.Mode = InMode;
        record.Terrain = InTerrain;
        record.Primitive = InLoop.GetForcedPrimitive();
        record.Preset = InLoop.GetAutoDrivePreset();
        record.HasKernel = InLoop.HasKernel();
        const Pcmf::Vector3& position{InLoop.GetBodyPosition()};
        const Pcmf::Vector3 velocity{InLoop.GetBodyVelocity()};
        record.PositionX = position.X;
        record.PositionY = position.Y;
        record.PositionZ = position.Z;
        record.VelocityX = velocity.X;
        record.VelocityY = velocity.Y;
        record.Yaw = InLoop.GetBodyYaw();
        record.Speed = InLoop.GetSpeed();
        if (record.HasKernel)
        {
            record.TotalForce = InLoop.GetKernelTotalForce();
            record.LoadLeft = InLoop.GetKernelNormalForce(0);
            record.LoadRight = InLoop.GetKernelNormalForce(1);
        }
        record.Contacts = query.ContactPointCount;
        record.Supports = query.MotionSupportCount;
        record.SlipLeft = InLoop.GetFootSlip(0);
        record.SlipRight = InLoop.GetFootSlip(1);
        record.Phase = static_cast<float>(observation.BodyPhase) / 32767.0F;
        record.Quality = report.MotionQualityFlags;
        record.Healthy = InLoop.IsHealthy();
        return record;
    }

    /** @brief Write one tick to the debug log and CSV and raise threshold warnings. */
    void LogTick(Log::Session& InLogger,
                 const Pcml::PcmlLoop& InLoop,
                 std::uint64_t InFrame,
                 std::uint32_t InTerrain,
                 const char* InMode,
                 LogStats& InOutStats,
                 std::uint32_t& InOutLastQuality) noexcept
    {
        const Log::TickRecord record{MakeTickRecord(InLoop, InFrame, InTerrain, InMode)};
        InLogger.Debug("tick",
                       "frame=%llu tick=%llu mode=%s terrain=%u primitive=%d preset=%u kernel=%d "
                       "pos=(%.3f,%.3f,%.3f) vel=(%.3f,%.3f) yaw=%.4f speed=%.3f "
                       "force=%.1f load=%.1f/%.1f contacts=%u supports=%u slip=%.4f/%.4f "
                       "phase=%.4f quality=0x%08X healthy=%d",
                       static_cast<unsigned long long>(record.Frame),
                       static_cast<unsigned long long>(record.Tick),
                       InMode,
                       record.Terrain,
                       record.Primitive,
                       static_cast<unsigned int>(record.Preset),
                       record.HasKernel ? 1 : 0,
                       static_cast<double>(record.PositionX),
                       static_cast<double>(record.PositionY),
                       static_cast<double>(record.PositionZ),
                       static_cast<double>(record.VelocityX),
                       static_cast<double>(record.VelocityY),
                       static_cast<double>(record.Yaw),
                       static_cast<double>(record.Speed),
                       static_cast<double>(record.TotalForce),
                       static_cast<double>(record.LoadLeft),
                       static_cast<double>(record.LoadRight),
                       record.Contacts,
                       record.Supports,
                       static_cast<double>(record.SlipLeft),
                       static_cast<double>(record.SlipRight),
                       static_cast<double>(record.Phase),
                       record.Quality,
                       record.Healthy ? 1 : 0);
        InLogger.TickCsv(record);
        InOutStats.Observe(InLoop);

        if (record.Quality != InOutLastQuality)
        {
            if (record.Quality != 0U)
            {
                char names[192]{};
                AppendFlagName(
                    names, sizeof(names), QualityFlags, sizeof(QualityFlags) / sizeof(QualityFlags[0]), record.Quality);
                InLogger.Warn("quality",
                              "tick=%llu flags changed 0x%08X -> 0x%08X [%s]",
                              static_cast<unsigned long long>(record.Tick),
                              InOutLastQuality,
                              record.Quality,
                              names);
            }
            InOutLastQuality = record.Quality;
        }

        const Pcml::PcmlForceTuning& tuning{InLoop.GetForceTuning()};
        float authoredSlipLimit{-1.0F};
        if (tuning.Active != 0U)
        {
            float sum{0.0F};
            std::uint32_t count{0U};
            for (const float limit : tuning.SlipLimitMeters)
            {
                if (limit >= 0.0F)
                {
                    sum += limit;
                    ++count;
                }
            }
            if (count != 0U)
            {
                authoredSlipLimit = sum / static_cast<float>(count);
            }
        }
        const double slip{std::max(static_cast<double>(record.SlipLeft), static_cast<double>(record.SlipRight))};
        if ((authoredSlipLimit > 0.0F) && !gSlipBudgetWarned && (slip > static_cast<double>(authoredSlipLimit)))
        {
            gSlipBudgetWarned = true;
            InLogger.Warn("slip_budget",
                          "tick=%llu clip=%s max_foot_slip=%.4f m exceeds the authored %.4f m budget",
                          static_cast<unsigned long long>(record.Tick),
                          gActiveForceClip,
                          slip,
                          static_cast<double>(authoredSlipLimit));
        }
        if ((record.Tick > 0U) && ((record.Tick % 60U) == 0U))
        {
            if (slip > 0.30)
            {
                InLogger.Warn("slip",
                              "tick=%llu max_foot_slip=%.4f m exceeds 0.30 m",
                              static_cast<unsigned long long>(record.Tick),
                              slip);
            }
            if ((record.PositionZ < 0.20F) || (record.PositionZ > 2.50F))
            {
                InLogger.Warn("body",
                              "tick=%llu height=%.3f m outside the 0.20..2.50 m window",
                              static_cast<unsigned long long>(record.Tick),
                              static_cast<double>(record.PositionZ));
            }
        }
    }

    /** @brief Write the top-k animation weights and phase once every interval. */
    void LogAnimationWeights(Log::Session& InLogger,
                             const Pcml::PcmlLoop& InLoop,
                             std::uint64_t InFrame,
                             const char* InMode) noexcept
    {
        const Pcmf::PcmfObservability& observation{InLoop.GetObservability()};
        const std::uint32_t count{std::min(observation.WeightCount, Pcmf::MaxDisplayedWeights)};
        char weights[512]{};
        std::size_t used{0U};
        for (std::uint32_t index{0U}; index < count; ++index)
        {
            const Pcmf::FieldWeightView& weight{observation.Weights[index]};
            const Pcmf::FieldPrimitiveInfo info{InLoop.GetBackend().GetPrimitiveInfo(weight.PrimitiveId)};
            char name[40]{};
            if (info.Name[0] != '\0')
            {
                std::snprintf(name, sizeof(name), "%s", info.Name);
            }
            else
            {
                std::snprintf(name, sizeof(name), "primitive%u", weight.PrimitiveId);
            }
            const int written{std::snprintf(weights + used,
                                            sizeof(weights) - used,
                                            "%s%s:%.3f",
                                            (index == 0U) ? "" : ",",
                                            name,
                                            static_cast<double>(weight.Weight) / 32767.0)};
            if (written <= 0)
            {
                break;
            }
            used += static_cast<std::size_t>(written);
            if (used >= (sizeof(weights) - 1U))
            {
                break;
            }
        }
        InLogger.Info("anim",
                      "frame=%llu tick=%llu mode=%s primitive=%d preset=%u phase=%.4f weights=[%s]",
                      static_cast<unsigned long long>(InFrame),
                      static_cast<unsigned long long>(InLoop.GetTick()),
                      InMode,
                      InLoop.GetForcedPrimitive(),
                      static_cast<unsigned int>(InLoop.GetAutoDrivePreset()),
                      static_cast<double>(observation.BodyPhase) / 32767.0,
                      weights);
    }

    /** @brief Record one per-tick input snapshot. */
    void LogInputSnapshot(Log::Session& InLogger, std::uint64_t InFrame, const Pcml::PcmlInput& InInput) noexcept
    {
        InLogger.Input(InFrame,
                       "input forward=%.2f right=%.2f turn=%.2f run=%u sprint=%u target_speed=%.2f",
                       static_cast<double>(InInput.MoveForward),
                       static_cast<double>(InInput.MoveRight),
                       static_cast<double>(InInput.Turn),
                       static_cast<unsigned int>(InInput.Run),
                       static_cast<unsigned int>(InInput.Sprint),
                       static_cast<double>(InInput.TargetSpeed));
    }

    [[nodiscard]] Log::Summary FailureSummary(const char* InNote) noexcept
    {
        Log::Summary summary{};
        summary.Result = "FAIL";
        summary.Note = (InNote != nullptr) ? InNote : "failure";
        return summary;
    }

    [[nodiscard]] Log::Summary SuccessSummary(const LogStats& InStats,
                                              const Log::Session& InLogger,
                                              bool InHealthy,
                                              std::uint64_t InFrames,
                                              std::uint64_t InTicks) noexcept
    {
        Log::Summary summary{};
        summary.Frames = InFrames;
        summary.Ticks = InTicks;
        summary.MaxSlipMeters = InStats.MaxSlip;
        summary.MaxAlignmentMeters = InStats.MaxAlignment;
        summary.MinBodyHeight = (InStats.MaxHeight >= InStats.MinHeight) ? InStats.MinHeight : 0.0;
        summary.MaxBodyHeight = (InStats.MaxHeight >= InStats.MinHeight) ? InStats.MaxHeight : 0.0;
        summary.MaxSpeedMetersPerSecond = InStats.MaxSpeed;
        summary.MaxForceNewtons = InStats.MaxForce;
        summary.Healthy = InHealthy;
        summary.Finite = InStats.Finite;
        const bool failed{!InHealthy || !InStats.Finite || (InLogger.GetErrorCount() > 0U)};
        const bool warned{(InLogger.GetWarningCount() > 0U) || (InStats.MaxSlip > 0.30) ||
                          (InStats.MaxAlignment > 0.05)};
        summary.Result = failed ? "FAIL" : (warned ? "WARN" : "PASS");
        return summary;
    }

    /**
     * @brief Finalize the session, print its location, and optionally run the file self-test.
     *
     * @return true when the run is acceptable: logging disabled without a self-test, a
     *         written session, or a passing self-test.
     */
    [[nodiscard]] bool FinishLogging(Log::Session& InLogger, const Log::Summary& InSummary, bool InSelfTest) noexcept
    {
        InLogger.Finalize(InSummary);
        if (InLogger.GetDemoLogPath().empty())
        {
            std::printf("DEMO_LOG disabled\n");
            std::fflush(stdout);
            return !InSelfTest;
        }
        std::printf("DEMO_LOG directory=%s result=%s frames=%llu ticks=%llu warnings=%u errors=%u files=3\n",
                    InLogger.GetDirectory().c_str(),
                    InSummary.Result,
                    static_cast<unsigned long long>(InSummary.Frames),
                    static_cast<unsigned long long>(InSummary.Ticks),
                    InLogger.GetWarningCount(),
                    InLogger.GetErrorCount());
        std::fflush(stdout);
        if (!InSelfTest)
        {
            return true;
        }
        std::string reason{};
        const bool valid{InLogger.ValidateFiles(reason)};
        std::printf("DEMO_LOG_SELFTEST %s%s%s\n",
                    valid ? "PASS" : "FAIL",
                    valid ? "" : " reason=",
                    valid ? "" : reason.c_str());
        std::fflush(stdout);
        return valid;
    }

    /** @return The primitive currently driving the pose (forced primitive or top weight). */
    [[nodiscard]] Pcmf::FieldPrimitiveInfo ActivePrimitiveInfo(const Pcml::PcmlLoop& InLoop) noexcept
    {
        const std::int32_t forced{InLoop.GetForcedPrimitive()};
        std::uint32_t primitive{0U};
        if (forced >= 0)
        {
            primitive = static_cast<std::uint32_t>(forced);
        }
        else
        {
            const Pcmf::PcmfObservability& observation{InLoop.GetObservability()};
            if (observation.WeightCount == 0U)
            {
                return Pcmf::FieldPrimitiveInfo{};
            }
            primitive = observation.Weights[0].PrimitiveId;
        }
        if (primitive >= InLoop.GetBackend().GetPrimitiveCount())
        {
            return Pcmf::FieldPrimitiveInfo{};
        }
        return InLoop.GetBackend().GetPrimitiveInfo(primitive);
    }

    /**
     * @brief Refresh the per-clip force tuning from the active primitive's source clip.
     *
     * A forced primitive selects its own clip. In the blended layers the tuning is
     * the weight-averaged value of every top-k clip that has a MotionForceConfig
     * entry, which keeps symmetric Walk_L/Walk_R blends from flipping the drive
     * direction and from logging on every tick.
     *
     * @return true when the displayed active source changed.
     */
    bool UpdateForceTuning(Pcml::PcmlLoop& InOutLoop,
                           Log::Session& InLogger,
                           const std::vector<ForceConfig::MotionForceEntry>& InEntries) noexcept
    {
        struct Match
        {
            const ForceConfig::MotionForceEntry* Entry{nullptr};
            float Weight{0.0F};
        };
        std::array<Match, Pcmf::MaxDisplayedWeights> matches{};
        std::uint32_t matchCount{0U};
        const std::int32_t forced{InOutLoop.GetForcedPrimitive()};
        Pcmf::FieldPrimitiveInfo topInfo{};
        if (forced >= 0)
        {
            topInfo = ActivePrimitiveInfo(InOutLoop);
            const char* clip{(topInfo.SourceClip[0] != '\0') ? topInfo.SourceClip : topInfo.Name};
            const ForceConfig::MotionForceEntry* entry{ForceConfig::FindMotionForceEntry(InEntries, clip)};
            if (entry != nullptr)
            {
                matches[0] = Match{entry, 1.0F};
                matchCount = 1U;
            }
        }
        else
        {
            const Pcmf::PcmfObservability& observation{InOutLoop.GetObservability()};
            const std::uint32_t weightCount{std::min(observation.WeightCount, Pcmf::MaxDisplayedWeights)};
            for (std::uint32_t index{0U}; index < weightCount; ++index)
            {
                const float weight{static_cast<float>(observation.Weights[index].Weight) / 32767.0F};
                if (weight <= 0.01F)
                {
                    continue;
                }
                const Pcmf::FieldPrimitiveInfo info{
                    InOutLoop.GetBackend().GetPrimitiveInfo(observation.Weights[index].PrimitiveId)};
                const char* clip{(info.SourceClip[0] != '\0') ? info.SourceClip : info.Name};
                const ForceConfig::MotionForceEntry* entry{ForceConfig::FindMotionForceEntry(InEntries, clip)};
                if (entry == nullptr)
                {
                    continue;
                }
                matches[matchCount] = Match{entry, weight};
                ++matchCount;
            }
            if (matchCount == 0U)
            {
                topInfo = ActivePrimitiveInfo(InOutLoop);
            }
        }

        if (matchCount == 0U)
        {
            const char* clip{(topInfo.SourceClip[0] != '\0') ? topInfo.SourceClip : topInfo.Name};
            const bool changed{(std::strcmp(clip, gActiveForceClip) != 0) || (gActiveForceMatches != 0U)};
            std::snprintf(gActiveForceClip, sizeof(gActiveForceClip), "%s", clip);
            gActiveForceMatches = 0U;
            gActiveForceTuning = Pcml::PcmlForceTuning{};
            InOutLoop.SetForceTuning(gActiveForceTuning);
            if (changed)
            {
                gSlipBudgetWarned = false;
                InLogger.Info("force", "clip=%s entry=none (implementation defaults)", clip);
            }
            return changed;
        }

        float totalWeight{0.0F};
        for (std::uint32_t index{0U}; index < matchCount; ++index)
        {
            totalWeight += matches[index].Weight;
        }
        const auto weightedLegs = [&matches, matchCount](auto InMember, std::uint32_t InLeg, float InFallback) noexcept
        {
            float sum{0.0F};
            float weight{0.0F};
            for (std::uint32_t index{0U}; index < matchCount; ++index)
            {
                const float value{matches[index].Entry->Legs[InLeg].*InMember};
                if (value >= 0.0F)
                {
                    sum += value * matches[index].Weight;
                    weight += matches[index].Weight;
                }
            }
            return (weight > 1.0e-6F) ? (sum / weight) : InFallback;
        };

        Pcml::PcmlForceTuning tuning{};
        tuning.Active = 1U;
        for (std::uint32_t leg{0U}; leg < 2U; ++leg)
        {
            tuning.ForceNewtons[leg] = weightedLegs(&ForceConfig::MotionForceLeg::ForceNewtons, leg, -1.0F);
            tuning.WindupSeconds[leg] = weightedLegs(&ForceConfig::MotionForceLeg::WindupSeconds, leg, -1.0F);
            tuning.FollowThroughSeconds[leg] =
                weightedLegs(&ForceConfig::MotionForceLeg::FollowThroughSeconds, leg, 0.0F);
            tuning.BrakeCoefficient[leg] = weightedLegs(&ForceConfig::MotionForceLeg::BrakeCoefficient, leg, -1.0F);
            tuning.SlipLimitMeters[leg] = weightedLegs(&ForceConfig::MotionForceLeg::SlipLimitMeters, leg, -1.0F);
            float direction{0.0F};
            for (std::uint32_t index{0U}; index < matchCount; ++index)
            {
                direction += matches[index].Entry->Legs[leg].DirectionDegrees * matches[index].Weight;
            }
            tuning.DirectionDegrees[leg] = (totalWeight > 1.0e-6F) ? (direction / totalWeight) : 0.0F;
        }

        const char* topClip{matches[0].Entry->ClipName.c_str()};
        char label[40]{};
        if (matchCount == 1U)
        {
            std::snprintf(label, sizeof(label), "%s", topClip);
        }
        else
        {
            std::snprintf(label, sizeof(label), "blend(%u)", matchCount);
        }
        const bool changed{(std::strcmp(label, gActiveForceClip) != 0) || (gActiveForceMatches != matchCount)};
        std::snprintf(gActiveForceClip, sizeof(gActiveForceClip), "%s", label);
        gActiveForceMatches = matchCount;
        gActiveForceTuning = tuning;
        InOutLoop.SetForceTuning(tuning);
        if (changed)
        {
            gSlipBudgetWarned = false;
            InLogger.Info("force",
                          "clip=%s top=%s matches=%u force=%.0f/%.0f N windup=%.3f/%.3f s "
                          "follow=%.3f/%.3f s direction=%.1f/%.1f deg brake=%.2f/%.2f slip=%.3f/%.3f m",
                          label,
                          matches[0].Entry->ClipName.c_str(),
                          matchCount,
                          static_cast<double>(tuning.ForceNewtons[0]),
                          static_cast<double>(tuning.ForceNewtons[1]),
                          static_cast<double>(tuning.WindupSeconds[0]),
                          static_cast<double>(tuning.WindupSeconds[1]),
                          static_cast<double>(tuning.FollowThroughSeconds[0]),
                          static_cast<double>(tuning.FollowThroughSeconds[1]),
                          static_cast<double>(tuning.DirectionDegrees[0]),
                          static_cast<double>(tuning.DirectionDegrees[1]),
                          static_cast<double>(tuning.BrakeCoefficient[0]),
                          static_cast<double>(tuning.BrakeCoefficient[1]),
                          static_cast<double>(tuning.SlipLimitMeters[0]),
                          static_cast<double>(tuning.SlipLimitMeters[1]));
        }
        return changed;
    }

    void PrintTraceLine(const Pcml::PcmlLoop& InLoop) noexcept
    {
        const Coupling::MotionQuery& query{InLoop.GetQuery()};
        const Coupling::MotionReport& report{InLoop.GetReport()};
        const Coupling::MotionLedgerState& ledger{InLoop.GetLedger()};
        const Pcmf::PcmfObservability& observation{InLoop.GetObservability()};
        const std::uint32_t contacts{
            static_cast<std::uint32_t>(report.ContactStates[0] != Coupling::ContactState::Swing) +
            static_cast<std::uint32_t>(report.ContactStates[1] != Coupling::ContactState::Swing)};
        std::printf("tick=%llu kind=%s plan=%u/%u pattern=%u/%u/%u/%u phase=%.3f limbs=%.3f,%.3f "
                    "contacts=%u debt=%d,%d quality=0x%08X\n",
                    static_cast<unsigned long long>(query.Tick),
                    TickKindName(InLoop.GetTickKind()),
                    query.AppliedPlanId,
                    ledger.ProposedPlanId,
                    observation.PatternId,
                    observation.ContactRegimeId,
                    observation.DirectionId,
                    observation.TerrainId,
                    static_cast<double>(observation.BodyPhase) / 32767.0,
                    static_cast<double>(observation.LimbPhase[0]) / 32767.0,
                    static_cast<double>(observation.LimbPhase[1]) / 32767.0,
                    contacts,
                    ledger.PredictionDebt[0],
                    ledger.PredictionDebt[1],
                    report.MotionQualityFlags);
        if (InLoop.HasKernel())
        {
            std::printf("  kernel pos=(%.3f, %.3f, %.3f) yaw=%.3f disp=%.3f force=%.0f load=%.0f,%.0f\n",
                        static_cast<double>(InLoop.GetBodyPosition().X),
                        static_cast<double>(InLoop.GetBodyPosition().Y),
                        static_cast<double>(InLoop.GetBodyPosition().Z),
                        static_cast<double>(InLoop.GetBodyYaw()),
                        static_cast<double>(InLoop.GetKernelDisplacement()),
                        static_cast<double>(InLoop.GetKernelTotalForce()),
                        static_cast<double>(InLoop.GetKernelNormalForce(0)),
                        static_cast<double>(InLoop.GetKernelNormalForce(1)));
        }
    }

    /** @return The worst UAL/PCMF joint distance after mapping the decoded pose to the skin. */
    [[nodiscard]] float MeasureSkinAlignment(PcmfLab::UalPreview& InOutPreview,
                                             const Pcml::PcmlLoop& InLoop,
                                             std::uint32_t& OutWorstJoint) noexcept
    {
        Pcmf::Pose visiblePose{};
        Pcmf::DecodePose(InLoop.GetPose(), visiblePose);
        InOutPreview.Update(visiblePose);
        const Pcmf::Vector3 root{
            InLoop.GetWorldPose()
                .Joints[std::min(InLoop.GetSkeleton().RootJoint, InLoop.GetSkeleton().JointCount - 1U)]
                .Translation};
        return InOutPreview.MeasureAlignment(InLoop.GetWorldPose(), root, InLoop.GetBodyYaw(), OutWorstJoint);
    }

    [[nodiscard]] int RunHeadless(const VisualOptions& InOptions,
                                  Log::Session& InLogger,
                                  const std::vector<ForceConfig::MotionForceEntry>& InForceEntries,
                                  bool InForceConfigLoaded) noexcept
    {
        const char* mode{ModeName(gActiveLayer)};
        LogStats stats{};
        std::uint32_t lastQuality{0U};
        InLogger.Info("headless",
                      "frames=%d terrain=%s ual=%d primitive=%d preset=%u fixed_dt=%.4f",
                      InOptions.FrameLimit,
                      TerrainNameFromIndex(InOptions.Terrain),
                      InOptions.UalField ? 1 : 0,
                      InOptions.ForcedPrimitive,
                      static_cast<unsigned int>(InOptions.AutoDrivePreset),
                      static_cast<double>(InOptions.FixedDeltaSeconds));

        Scene::TestScene scene{};
        BuildRenderScene(InOptions.Terrain, scene);
        // UalPreview embeds a PCMF field (about 0.6 MB); keep it on the heap so this frame and the
        // inlined visual path cannot exceed the default 1 MB Windows stack reserve.
        auto ualPreview{std::make_unique<PcmfLab::UalPreview>()};
        Pcml::PcmlLoop loop{};
        bool initialized{false};
        if (InOptions.UalField)
        {
            initialized = ualPreview->InitializeField(DefaultUalModelPath(), DefaultUalSupplementPath());
            if (initialized)
            {
                initialized =
                    loop.Initialize(MakeConfig(InOptions, ualPreview->GetPelvisHeight(), ualPreview->GetFootHeight()),
                                    ualPreview->GetSkeleton(),
                                    ualPreview->TakeField());
            }
        }
        else
        {
            initialized = loop.Initialize(MakeConfig(InOptions, 0.0F, 0.0F));
        }
        if (!initialized)
        {
            InLogger.Error("init", "PCMF loop initialization failed: %s", loop.GetLastError());
            std::fprintf(stderr, "pcml: initialization failed: %s\n", loop.GetLastError());
            (void)FinishLogging(InLogger, FailureSummary("initialization failed"), InOptions.LogSelfTest);
            return 1;
        }
        if (InOptions.UalField)
        {
            const Pcmf::Skeleton& skeleton{ualPreview->GetSkeleton()};
            std::printf("ual-field: joints=%u root=%u limbs=%u pelvis=%.3f foot=%.3f primitives=%u\n",
                        skeleton.JointCount,
                        skeleton.RootJoint,
                        skeleton.LimbCount,
                        static_cast<double>(ualPreview->GetPelvisHeight()),
                        static_cast<double>(ualPreview->GetFootHeight()),
                        loop.GetBackend().GetPrimitiveCount());
            InLogger.Info("assets",
                          "model=%s supplement=%s joints=%u limbs=%u pelvis=%.3f foot=%.3f primitives=%u",
                          DefaultUalModelPath(),
                          DefaultUalSupplementPath(),
                          skeleton.JointCount,
                          skeleton.LimbCount,
                          static_cast<double>(ualPreview->GetPelvisHeight()),
                          static_cast<double>(ualPreview->GetFootHeight()),
                          loop.GetBackend().GetPrimitiveCount());
        }
        else
        {
            InLogger.Info("assets",
                          "reference skeleton root=%u joints=%u primitives=%u",
                          loop.GetSkeleton().RootJoint,
                          loop.GetSkeleton().JointCount,
                          loop.GetBackend().GetPrimitiveCount());
        }

        loop.SetAutoDrivePreset(InOptions.AutoDrivePreset);
        (void)UpdateForceTuning(loop, InLogger, InForceEntries);
        InLogger.Info(
            "config", "force_config_loaded=%d entries=%zu", InForceConfigLoaded ? 1 : 0, InForceEntries.size());
        float worstAlignment{0.0F};
        std::uint32_t worstJoint{0U};
        const std::uint32_t frames{(InOptions.FrameLimit > 0) ? static_cast<std::uint32_t>(InOptions.FrameLimit)
                                                              : static_cast<std::uint32_t>(DefaultHeadlessFrames)};
        for (std::uint32_t frame{0U}; frame < frames; ++frame)
        {
            const Pcml::PcmlInput input{(gActiveLayer == Cbl::Demo::ShowcaseLayer::Animation)
                                            ? AnimationHeadlessInput(frame, frames)
                                            : HeadlessInput(frame, frames)};
            gLastInput = input;
            loop.SetInput(input);
            loop.Tick();
            loop.SetInfiniteWindow(loop.GetBodyPosition().Y);
            UpdateMotionFieldState(loop);
            if (!loop.IsHealthy())
            {
                InLogger.Error("tick", "tick %u failed: %s", frame, loop.GetLastError());
                std::fprintf(stderr, "pcml: tick %u failed: %s\n", frame, loop.GetLastError());
                (void)FinishLogging(InLogger, FailureSummary("tick failed"), InOptions.LogSelfTest);
                return 1;
            }
            LogInputSnapshot(InLogger, frame, input);
            (void)UpdateForceTuning(loop, InLogger, InForceEntries);
            LogTick(InLogger, loop, frame, InOptions.Terrain, mode, stats, lastQuality);
            if ((frame % 30U) == 0U)
            {
                LogAnimationWeights(InLogger, loop, frame, mode);
            }
            if (InOptions.Trace)
            {
                PrintTraceLine(loop);
            }
            if (InOptions.UalField &&
                ((InOptions.TraceAlign && ((frame + 1U) == frames)) || (((frame + 1U) % 30U) == 0U)))
            {
                std::uint32_t joint{0U};
                const float error{MeasureSkinAlignment(*ualPreview, loop, joint)};
                if (error > worstAlignment)
                {
                    worstAlignment = error;
                    worstJoint = joint;
                }
                stats.MaxAlignment = std::max(stats.MaxAlignment, static_cast<double>(error));
                InLogger.Debug("align", "frame=%u worst=%.4f m joint=%u", frame, static_cast<double>(error), joint);
                if (error > 0.10F)
                {
                    InLogger.Warn("align",
                                  "frame=%u UAL/PCMF worst joint error %.4f m exceeds 0.10 m (joint=%u)",
                                  frame,
                                  static_cast<double>(error),
                                  joint);
                }
                if (InOptions.TraceAlign)
                {
                    std::printf(
                        "ual-align: frame=%u worst=%.4f m joint=%u\n", frame, static_cast<double>(error), joint);
                    if ((frame + 1U) == frames)
                    {
                        const Pcmf::Vector3 root{
                            loop.GetWorldPose()
                                .Joints[std::min(loop.GetSkeleton().RootJoint, loop.GetSkeleton().JointCount - 1U)]
                                .Translation};
                        for (std::uint32_t debugJoint{0U}; debugJoint < loop.GetSkeleton().JointCount; ++debugJoint)
                        {
                            const Pcmf::Vector3& expected{loop.GetWorldPose().Joints[debugJoint].Translation};
                            Math::Vec3 actual{};
                            if (!ualPreview->GetJointDemoPosition(debugJoint, root, loop.GetBodyYaw(), actual))
                            {
                                continue;
                            }
                            const Math::Vec3 target{ToDemo(expected)};
                            const float distance{glm::length(actual - target)};
                            if ((debugJoint < 4U) || (distance > 0.10F))
                            {
                                std::printf("  joint=%u ual=(%.3f,%.3f,%.3f) pcmf=(%.3f,%.3f,%.3f) d=%.3f\n",
                                            debugJoint,
                                            static_cast<double>(actual.x),
                                            static_cast<double>(actual.y),
                                            static_cast<double>(actual.z),
                                            static_cast<double>(target.x),
                                            static_cast<double>(target.y),
                                            static_cast<double>(target.z),
                                            static_cast<double>(distance));
                            }
                        }
                    }
                }
            }
        }
        if (InOptions.UalField && ((worstAlignment > 0.0F) || (InOptions.AlignLimit > 0.0F)))
        {
            std::printf("ual-align-final: worst=%.4f m joint=%u\n", static_cast<double>(worstAlignment), worstJoint);
            InLogger.Info("align", "final worst=%.4f m joint=%u", static_cast<double>(worstAlignment), worstJoint);
            if ((InOptions.AlignLimit > 0.0F) && (worstAlignment > InOptions.AlignLimit))
            {
                InLogger.Error("align",
                               "UAL/PCMF alignment %.4f m exceeds the %.4f m limit",
                               static_cast<double>(worstAlignment),
                               static_cast<double>(InOptions.AlignLimit));
                std::fprintf(stderr,
                             "pcml: UAL/PCMF alignment %.4f m exceeds the %.4f m limit\n",
                             static_cast<double>(worstAlignment),
                             static_cast<double>(InOptions.AlignLimit));
                (void)FinishLogging(InLogger, FailureSummary("alignment limit exceeded"), InOptions.LogSelfTest);
                return 1;
            }
        }

        const Coupling::MotionQuery& query{loop.GetQuery()};
        const Coupling::MotionReport& report{loop.GetReport()};
        const Pcmf::PcmfObservability& observation{loop.GetObservability()};
        const std::uint32_t contacts{
            static_cast<std::uint32_t>(report.ContactStates[0] != Coupling::ContactState::Swing) +
            static_cast<std::uint32_t>(report.ContactStates[1] != Coupling::ContactState::Swing)};
        std::printf("pcml-headless frames=%u body=(%.3f, %.3f, %.3f) yaw=%.4f speed=%.3f pattern=%u/%u/%u/%u "
                    "plan=%u phase=%.4f contacts=%u quality=0x%08X\n",
                    frames,
                    static_cast<double>(loop.GetBodyPosition().X),
                    static_cast<double>(loop.GetBodyPosition().Y),
                    static_cast<double>(loop.GetBodyPosition().Z),
                    static_cast<double>(loop.GetBodyYaw()),
                    static_cast<double>(loop.GetSpeed()),
                    observation.PatternId,
                    observation.ContactRegimeId,
                    observation.DirectionId,
                    observation.TerrainId,
                    query.AppliedPlanId,
                    static_cast<double>(observation.BodyPhase) / 32767.0,
                    contacts,
                    report.MotionQualityFlags);
        const Log::Summary summary{SuccessSummary(stats, InLogger, loop.IsHealthy(), frames, loop.GetTick())};
        const bool logOk{FinishLogging(InLogger, summary, InOptions.LogSelfTest)};
        return logOk ? 0 : 1;
    }

    /** @return The primitive label with its authored name when present. */
    const char* PrimitiveLabel(const Pcmf::FieldPrimitiveInfo& InInfo, char* InBuffer, std::size_t InSize) noexcept
    {
        if (InInfo.Name[0] != '\0')
        {
            std::snprintf(InBuffer, InSize, "%s", InInfo.Name);
        }
        else
        {
            std::snprintf(InBuffer, InSize, "primitive %u", InInfo.PrimitiveId);
        }
        return InBuffer;
    }

    /**
     * @brief The dedicated layer panel: animation/terrain selection and live layer data.
     *
     * Pure physics shows the kernel force, displacement, and slip for the selected
     * animation. Pure animation shows the blended field weights and movement presets.
     */
    void DrawShowcasePanel(Pcml::PcmlLoop& InLoop, std::uint8_t& InOutTerrain) noexcept
    {
        if (gActiveLayer == Cbl::Demo::ShowcaseLayer::Fused)
        {
            return;
        }
        ImGui::SetNextWindowPos(ImVec2(550.0F, 12.0F), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(360.0F, 0.0F), ImGuiCond_FirstUseEver);
        const bool physics{gActiveLayer == Cbl::Demo::ShowcaseLayer::Physics};
        ImGui::Begin(physics ? "Pure physics showcase" : "Pure animation showcase");

        if (gActiveLayer == Cbl::Demo::ShowcaseLayer::Fused)
        {
            int terrain{static_cast<int>(InOutTerrain)};
            if (ImGui::Combo("terrain", &terrain, "flat\0course\0slope\0stairs\0"))
            {
                gTerrainRequest = static_cast<std::uint8_t>(terrain);
            }
        }
        else
        {
            // Layer 2/3 only expose the three infinite windows; the finite course is a
            // fused-demo test scene.
            int terrain{(InOutTerrain == 0U) ? 0 : ((InOutTerrain == 2U) ? 1 : ((InOutTerrain == 3U) ? 2 : -1))};
            if (ImGui::Combo("terrain", &terrain, "flat\0slope\0stairs\0"))
            {
                gTerrainRequest = static_cast<std::uint8_t>((terrain == 0) ? 0U : ((terrain == 1) ? 2U : 3U));
            }
        }

        const std::uint32_t primitiveCount{InLoop.GetBackend().GetPrimitiveCount()};
        const std::int32_t forced{InLoop.GetForcedPrimitive()};
        char current[64]{};
        if ((forced >= 0) && (static_cast<std::uint32_t>(forced) < primitiveCount))
        {
            const Pcmf::FieldPrimitiveInfo info{
                InLoop.GetBackend().GetPrimitiveInfo(static_cast<std::uint32_t>(forced))};
            std::snprintf(current, sizeof(current), "%s", PrimitiveLabel(info, current, sizeof(current)));
        }
        else
        {
            std::snprintf(current, sizeof(current), "blended field");
        }
        if ((physics || gAutoDriveEnabled) && ImGui::BeginCombo("animation", current))
        {
            if (ImGui::Selectable("blended field", forced < 0))
            {
                InLoop.SetForcedPrimitive(-1);
            }
            for (std::uint32_t primitive{0U}; primitive < primitiveCount; ++primitive)
            {
                const Pcmf::FieldPrimitiveInfo info{InLoop.GetBackend().GetPrimitiveInfo(primitive)};
                char label[64]{};
                PrimitiveLabel(info, label, sizeof(label));
                char entry[96]{};
                std::snprintf(entry, sizeof(entry), "%02u  %s", primitive, label);
                if (ImGui::Selectable(entry, forced == static_cast<std::int32_t>(primitive)))
                {
                    InLoop.SetForcedPrimitive(static_cast<std::int32_t>(primitive));
                }
            }
            ImGui::EndCombo();
        }

        if (!physics)
        {
            if (gAutoDriveEnabled)
            {
                int preset{static_cast<int>(InLoop.GetAutoDrivePreset())};
                if (ImGui::Combo(
                        "movement preset",
                        &preset,
                        "forced animation / forward run\0walk -> jog speed blend\0direction sweep\0turn in place\0"))
                {
                    InLoop.SetAutoDrivePreset(static_cast<std::uint8_t>(preset));
                }
                ImGui::TextDisabled("presets drive the blended PCMF field");
            }
            else
            {
                ImGui::TextDisabled("manual: W/S forward, A/D strafe, Left/Right turn");
            }
        }

        ImGui::Separator();
        if (InLoop.HasKernel())
        {
            ImGui::Text("force %.0f N   foot load L %.0f N / R %.0f N",
                        static_cast<double>(InLoop.GetKernelTotalForce()),
                        static_cast<double>(InLoop.GetKernelNormalForce(0)),
                        static_cast<double>(InLoop.GetKernelNormalForce(1)));
            ImGui::Text("displacement %.2f m   speed %.2f m/s",
                        static_cast<double>(InLoop.GetKernelDisplacement()),
                        static_cast<double>(InLoop.GetSpeed()));
            ImGui::Text("foot slip L %.3f m   R %.3f m",
                        static_cast<double>(InLoop.GetFootSlip(0)),
                        static_cast<double>(InLoop.GetFootSlip(1)));
            float drive{0.0F};
            for (std::uint32_t foot{0U}; foot < 2U; ++foot)
            {
                drive += InLoop.GetKernelNormalForce(foot);
            }
            ImGui::Text("contact points %u   load sum %.0f N   phase %.3f",
                        InLoop.GetQuery().ContactPointCount,
                        static_cast<double>(drive),
                        static_cast<double>(InLoop.GetObservability().BodyPhase) / 32767.0);
        }
        else
        {
            ImGui::Text("reference body   speed %.2f m/s   phase %.3f",
                        static_cast<double>(InLoop.GetSpeed()),
                        static_cast<double>(InLoop.GetObservability().BodyPhase) / 32767.0);
        }
        ImGui::Text("primitive %d / %u   terrain %s", forced, primitiveCount, TerrainNameFromIndex(InOutTerrain));

        if ((gForceConfigPath != nullptr) && (gActiveLayer != Cbl::Demo::ShowcaseLayer::Animation))
        {
            ImGui::Separator();
            const std::string path{gForceConfigPath};
            const std::size_t separator{path.find_last_of("/\\")};
            const std::string name{(separator == std::string::npos) ? path : path.substr(separator + 1U)};
            ImGui::Text("force config: %s (%zu entries)%s",
                        name.c_str(),
                        gForceConfigEntries,
                        gForceConfigLoaded ? "" : " [load failed]");
            if (ImGui::IsItemHovered())
            {
                ImGui::SetTooltip("%s%s", gForceConfigPath, gForceConfigLoaded ? "" : " [load failed]");
            }
            if (gActiveForceClip[0] != '\0')
            {
                ImGui::Text("active clip %s", gActiveForceClip);
                ImGui::Text("  force %.0f / %.0f N   windup %.2f / %.2f s",
                            static_cast<double>(gActiveForceTuning.ForceNewtons[0]),
                            static_cast<double>(gActiveForceTuning.ForceNewtons[1]),
                            static_cast<double>(gActiveForceTuning.WindupSeconds[0]),
                            static_cast<double>(gActiveForceTuning.WindupSeconds[1]));
                ImGui::Text("  brake %.2f / %.2f   slip %.3f / %.3f m",
                            static_cast<double>(gActiveForceTuning.BrakeCoefficient[0]),
                            static_cast<double>(gActiveForceTuning.BrakeCoefficient[1]),
                            static_cast<double>(gActiveForceTuning.SlipLimitMeters[0]),
                            static_cast<double>(gActiveForceTuning.SlipLimitMeters[1]));
            }
        }

        const Pcmf::PcmfObservability& observation{InLoop.GetObservability()};
        const std::uint32_t weightCount{std::min(observation.WeightCount, Pcmf::MaxDisplayedWeights)};
        if (!physics)
        {
            ImGui::Separator();
            ImGui::Text("motion field: %s / %s  (%s)",
                        RegimeName(observation.ContactRegimeId),
                        DirectionName(observation.DirectionId),
                        gAutoDriveEnabled ? "auto-drive" : "manual");
            ImGui::Text("%s forward %.2f  right %.2f  turn %.2f  speed %.2f",
                        gAutoDriveEnabled ? "auto input" : "input",
                        static_cast<double>(gLastInput.MoveForward),
                        static_cast<double>(gLastInput.MoveRight),
                        static_cast<double>(gLastInput.Turn),
                        static_cast<double>(gLastInput.TargetSpeed));
            ImGui::Text("strafe %s",
                        (gLastInput.MoveRight > 0.05F)    ? "right"
                        : (gLastInput.MoveRight < -0.05F) ? "left"
                                                          : "centered");
            ImGui::Text("transition: %s", (gTransition[0] != '\0') ? gTransition : "steady");
        }
        if (weightCount > 0U)
        {
            ImGui::Separator();
            ImGui::TextUnformatted("pose matching / active field blend");
            for (std::uint32_t index{0U}; index < weightCount; ++index)
            {
                const Pcmf::FieldWeightView& weight{observation.Weights[index]};
                const Pcmf::FieldPrimitiveInfo info{InLoop.GetBackend().GetPrimitiveInfo(weight.PrimitiveId)};
                char label[64]{};
                PrimitiveLabel(info, label, sizeof(label));
                ImGui::Text("  %-12s %.3f  dist %.3f",
                            label,
                            static_cast<double>(weight.Weight) / 32767.0,
                            static_cast<double>(weight.Distance));
            }
        }
        ImGui::End();
    }

    /**
     * @brief Dedicated fixed-size pure-animation panel.
     *
     * This is not the PCMF debug/HUD panel: it shows the paper's motion-field
     * behavior for the whole layer (manual/auto movement, pose matching, strafe,
     * transitions) with the same fixed width and default styling as pure physics.
     */
    void DrawPureAnimationPanel(Pcml::PcmlLoop& InLoop, std::uint8_t& InOutTerrain) noexcept
    {
        ImGui::SetNextWindowPos(ImVec2(550.0F, 12.0F), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(360.0F, 0.0F), ImGuiCond_FirstUseEver);
        ImGui::Begin("Pure animation showcase");

        int terrain{(InOutTerrain == 0U) ? 0 : ((InOutTerrain == 2U) ? 1 : ((InOutTerrain == 3U) ? 2 : -1))};
        if (ImGui::Combo("terrain", &terrain, "flat\0slope\0stairs\0"))
        {
            gTerrainRequest = static_cast<std::uint8_t>((terrain == 0) ? 0U : ((terrain == 1) ? 2U : 3U));
        }

        ImGui::TextUnformatted("field  PCMF motion field (top-k pose match)");
        ImGui::Text("mode  %s", gAutoDriveEnabled ? "auto-drive preset" : "manual");
        ImGui::Text("input  forward %.2f  right %.2f  turn %.2f  speed %.2f",
                    static_cast<double>(gLastInput.MoveForward),
                    static_cast<double>(gLastInput.MoveRight),
                    static_cast<double>(gLastInput.Turn),
                    static_cast<double>(gLastInput.TargetSpeed));
        ImGui::Text("strafe  %s",
                    (gLastInput.MoveRight > 0.05F)    ? "right"
                    : (gLastInput.MoveRight < -0.05F) ? "left"
                                                      : "centered");

        const Pcmf::PcmfObservability& observation{InLoop.GetObservability()};
        const Pcmf::FieldPrimitiveInfo active{ActivePrimitiveInfo(InLoop)};
        char activeName[64]{};
        PrimitiveLabel(active, activeName, sizeof(activeName));
        ImGui::Separator();
        ImGui::Text("animation  %s",
                    (active.PrimitiveId == 0U && active.Name[0] == '\0') ? "blended field" : activeName);
        ImGui::Text("phase  body %.2f  L %.2f / R %.2f",
                    static_cast<double>(observation.BodyPhase) / 32767.0,
                    static_cast<double>(observation.LimbPhase[0]) / 32767.0,
                    static_cast<double>(observation.LimbPhase[1]) / 32767.0);
        ImGui::Text("speed  %.2f m/s   pattern  %s / %s",
                    static_cast<double>(InLoop.GetSpeed()),
                    RegimeName(observation.ContactRegimeId),
                    DirectionName(observation.DirectionId));

        ImGui::Separator();
        ImGui::TextUnformatted("pose matching");
        const std::uint32_t weightCount{std::min(observation.WeightCount, Pcmf::MaxDisplayedWeights)};
        if (weightCount == 0U)
        {
            ImGui::TextUnformatted("  (none)");
        }
        for (std::uint32_t index{0U}; index < weightCount; ++index)
        {
            const Pcmf::FieldWeightView& weight{observation.Weights[index]};
            const Pcmf::FieldPrimitiveInfo info{InLoop.GetBackend().GetPrimitiveInfo(weight.PrimitiveId)};
            char label[64]{};
            PrimitiveLabel(info, label, sizeof(label));
            ImGui::Text("  %-12s weight %.3f  distance %.3f",
                        label,
                        static_cast<double>(weight.Weight) / 32767.0,
                        static_cast<double>(weight.Distance));
        }

        ImGui::Separator();
        ImGui::Text("transition  %s", (gTransition[0] != '\0') ? gTransition : "steady");
        ImGui::Text(
            "pattern epoch %u   tick %llu", observation.PhaseEpoch, static_cast<unsigned long long>(InLoop.GetTick()));
        if (!InLoop.IsHealthy())
        {
            ImGui::Text("status  FAILED: %s", InLoop.GetLastError());
        }
        else
        {
            ImGui::TextUnformatted("status  running");
        }

        ImGui::End();
    }

    void DrawHud(Pcml::PcmlLoop& InLoop, bool& InOutShowHud, std::uint32_t InRenderedFrames) noexcept
    {
        if (!InOutShowHud)
        {
            return;
        }
        const Coupling::MotionQuery& query{InLoop.GetQuery()};
        const Coupling::MotionReport& report{InLoop.GetReport()};
        const Coupling::MotionLedgerState& ledger{InLoop.GetLedger()};
        const Coupling::PredictedReport& prediction{InLoop.GetPrediction()};
        const Pcmf::PcmfObservability& observation{InLoop.GetObservability()};
        const Coupling::ContactPlan& applied{query.AppliedPlan};

        ImGui::SetNextWindowPos(ImVec2(12.0F, 12.0F), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(static_cast<float>(PanelWidth), 0.0F), ImGuiCond_FirstUseEver);
        ImGui::Begin(gShowcaseLayer, &InOutShowHud);
        ImGui::Text("frame %u  tick %llu  kind %s  %s",
                    InRenderedFrames,
                    static_cast<unsigned long long>(query.Tick),
                    TickKindName(InLoop.GetTickKind()),
                    InLoop.IsHealthy() ? "running" : "FAILED");
        if (!InLoop.IsHealthy())
        {
            ImGui::TextColored(ImVec4(1.0F, 0.35F, 0.35F, 1.0F), "error: %s", InLoop.GetLastError());
        }
        ImGui::Separator();
        if ((gLog != nullptr) && gLog->IsEnabled())
        {
            const std::string& directory{gLog->GetDirectory()};
            const std::size_t separator{directory.find_last_of("/\\")};
            const std::string session{(separator == std::string::npos) ? directory : directory.substr(separator + 1U)};
            ImGui::Text("log: %s", session.c_str());
            if (ImGui::IsItemHovered())
            {
                ImGui::SetTooltip("%s", directory.c_str());
            }
        }
        if (InLoop.HasKernel())
        {
            ImGui::Text("kernel force %.0f N  displacement %.2f m  slip L/R %.3f/%.3f m",
                        static_cast<double>(InLoop.GetKernelTotalForce()),
                        static_cast<double>(InLoop.GetKernelDisplacement()),
                        static_cast<double>(InLoop.GetFootSlip(0)),
                        static_cast<double>(InLoop.GetFootSlip(1)));
            ImGui::Text("kernel foot load L %.0f N  R %.0f N",
                        static_cast<double>(InLoop.GetKernelNormalForce(0)),
                        static_cast<double>(InLoop.GetKernelNormalForce(1)));
        }
        if ((gForceConfigPath != nullptr) && (gActiveLayer != Cbl::Demo::ShowcaseLayer::Animation))
        {
            ImGui::Text("force cfg %zu entries%s | active %s",
                        gForceConfigEntries,
                        gForceConfigLoaded ? "" : " [failed]",
                        (gActiveForceClip[0] != '\0') ? gActiveForceClip : "-");
            if (gActiveForceClip[0] != '\0')
            {
                ImGui::Text("  F %.0f/%.0f N  W %.2f/%.2f s  B %.2f  Slip %.3f/%.3f m",
                            static_cast<double>(gActiveForceTuning.ForceNewtons[0]),
                            static_cast<double>(gActiveForceTuning.ForceNewtons[1]),
                            static_cast<double>(gActiveForceTuning.WindupSeconds[0]),
                            static_cast<double>(gActiveForceTuning.WindupSeconds[1]),
                            static_cast<double>(gActiveForceTuning.BrakeCoefficient[0]),
                            static_cast<double>(gActiveForceTuning.SlipLimitMeters[0]),
                            static_cast<double>(gActiveForceTuning.SlipLimitMeters[1]));
            }
        }
        const std::uint32_t primitiveCount{InLoop.GetBackend().GetPrimitiveCount()};
        if (primitiveCount > 0U)
        {
            char current[64]{};
            const std::int32_t forced{InLoop.GetForcedPrimitive()};
            if ((forced >= 0) && (static_cast<std::uint32_t>(forced) < primitiveCount))
            {
                const Pcmf::FieldPrimitiveInfo info{
                    InLoop.GetBackend().GetPrimitiveInfo(static_cast<std::uint32_t>(forced))};
                std::snprintf(current, sizeof(current), "%s", PrimitiveLabel(info, current, sizeof(current)));
            }
            else
            {
                std::snprintf(current, sizeof(current), "blended field");
            }
            if (((gActiveLayer != Cbl::Demo::ShowcaseLayer::Animation) || gAutoDriveEnabled) &&
                ImGui::BeginCombo("primitive", current))
            {
                if (ImGui::Selectable("blended field", forced < 0))
                {
                    InLoop.SetForcedPrimitive(-1);
                }
                for (std::uint32_t primitive{0U}; primitive < primitiveCount; ++primitive)
                {
                    const Pcmf::FieldPrimitiveInfo info{InLoop.GetBackend().GetPrimitiveInfo(primitive)};
                    char label[64]{};
                    PrimitiveLabel(info, label, sizeof(label));
                    if (ImGui::Selectable(label, forced == static_cast<std::int32_t>(primitive)))
                    {
                        InLoop.SetForcedPrimitive(static_cast<std::int32_t>(primitive));
                    }
                }
                ImGui::EndCombo();
            }
        }
        ImGui::Text("body  pos (%.2f, %.2f, %.2f)  yaw %.3f rad  speed %.2f m/s",
                    static_cast<double>(InLoop.GetBodyPosition().X),
                    static_cast<double>(InLoop.GetBodyPosition().Y),
                    static_cast<double>(InLoop.GetBodyPosition().Z),
                    static_cast<double>(InLoop.GetBodyYaw()),
                    static_cast<double>(InLoop.GetSpeed()));
        float lowestSupport{0.0F};
        if (query.MotionSupportCount > 0U)
        {
            lowestSupport = static_cast<float>(query.MotionSupports[0].Point.Z) / 4096.0F;
            for (std::uint32_t index{1U}; index < query.MotionSupportCount; ++index)
            {
                lowestSupport =
                    std::min(lowestSupport, static_cast<float>(query.MotionSupports[index].Point.Z) / 4096.0F);
            }
        }
        ImGui::Text("body height %.2f m  pcmf root %.2f m  lowest support %.2f m  contacts %u",
                    static_cast<double>(InLoop.GetBodyHeight()),
                    static_cast<double>(observation.RootHeight),
                    static_cast<double>(lowestSupport),
                    query.ContactPointCount);
        ImGui::Text("showcase: %s  |  T terrain  |  R reset  |  F1 HUD", gShowcaseLayer);
        if (gActiveLayer == Cbl::Demo::ShowcaseLayer::Animation)
        {
            ImGui::Text("motion field: %s / %s | input f %.2f r %.2f | %s",
                        RegimeName(observation.ContactRegimeId),
                        DirectionName(observation.DirectionId),
                        static_cast<double>(gLastInput.MoveForward),
                        static_cast<double>(gLastInput.MoveRight),
                        (gTransition[0] != '\0') ? gTransition : "steady");
        }

        ImGui::Separator();
        ImGui::Text("plan  applied %u (%s)  proposed %u  committed %u",
                    query.AppliedPlanId,
                    PlanStateName(applied.State),
                    ledger.ProposedPlanId,
                    InLoop.GetCommittedPlan().PlanId);
        ImGui::Text("valid [%u, %u)  lease %u/64  remaining %u  tick kind %s",
                    applied.PlanValidFrom,
                    applied.PlanValidTo,
                    applied.PlanLeaseTicks,
                    query.PlanLeaseRemaining,
                    TickKindName(InLoop.GetTickKind()));
        ImGui::Text("pattern tuple %u/%u/%u/%u  phase epoch %u",
                    observation.PatternId,
                    observation.ContactRegimeId,
                    observation.DirectionId,
                    observation.TerrainId,
                    observation.PhaseEpoch);
        ImGui::Text("normal force  L %.0f N  R %.0f N",
                    static_cast<double>(report.AppliedNormalForce[0]) / 1024.0,
                    static_cast<double>(report.AppliedNormalForce[1]) / 1024.0);

        ImGui::Separator();
        const float bodyPhase{static_cast<float>(observation.BodyPhase) / 32767.0F};
        char phaseLabel[32]{};
        std::snprintf(phaseLabel, sizeof(phaseLabel), "body %.3f", static_cast<double>(bodyPhase));
        ImGui::ProgressBar(bodyPhase, ImVec2(-1.0F, 0.0F), phaseLabel);
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            const float phase{static_cast<float>(observation.LimbPhase[limb]) / 32767.0F};
            const float confidence{static_cast<float>(observation.PhaseConfidence[limb]) / 32767.0F};
            char label[96]{};
            std::snprintf(label,
                          sizeof(label),
                          "L%u phase %.2f  conf %.2f  %s",
                          limb,
                          static_cast<double>(phase),
                          static_cast<double>(confidence),
                          ContactName(report.ContactStates[limb]));
            ImGui::ProgressBar(phase, ImVec2(-1.0F, 0.0F), label);
        }

        ImGui::TextUnformatted("pose matching / top-k field weights");
        const std::uint32_t weightCount{std::min(observation.WeightCount, Pcmf::MaxDisplayedWeights)};
        if (weightCount == 0U)
        {
            ImGui::TextUnformatted("  (none)");
        }
        for (std::uint32_t index{0U}; index < weightCount; ++index)
        {
            const Pcmf::FieldWeightView& weight{observation.Weights[index]};
            const Pcmf::FieldPrimitiveInfo info{InLoop.GetBackend().GetPrimitiveInfo(weight.PrimitiveId)};
            char label[64]{};
            PrimitiveLabel(info, label, sizeof(label));
            ImGui::Text("  %s  weight %.3f  distance %.3f",
                        label,
                        static_cast<double>(weight.Weight) / 32767.0,
                        static_cast<double>(weight.Distance));
        }
        ImGui::Text("primitive count %u  top-k %u  force response %.3f",
                    observation.PrimitiveCount,
                    observation.TopK,
                    static_cast<double>(observation.ForceResponseScale));

        ImGui::Separator();
        char predictionFlags[160]{};
        AppendFlagName(predictionFlags,
                       sizeof(predictionFlags),
                       PredictionFlags,
                       sizeof(PredictionFlags) / sizeof(PredictionFlags[0]),
                       prediction.Flags);
        ImGui::Text("prediction  valid %u  flags 0x%08X [%s]", prediction.Valid, prediction.Flags, predictionFlags);
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            ImGui::Text("  limb %u  predicted %-12s  validity %s",
                        limb,
                        ContactName(prediction.Limbs[limb].State),
                        ValidityName(prediction.Limbs[limb].Validity));
        }

        ImGui::Separator();
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            ImGui::Text("limb %u  anchor error %.1f mm  debt %+d  repay %+d",
                        limb,
                        static_cast<double>(ledger.AnchorError[limb]) * 1000.0 / 4096.0,
                        ledger.PredictionDebt[limb],
                        ledger.PredictionRepay[limb]);
        }
        const float correctionMillimetres[3]{static_cast<float>(ledger.PoseCorrection[0]) * 1000.0F / 4096.0F,
                                             static_cast<float>(ledger.PoseCorrection[1]) * 1000.0F / 4096.0F,
                                             static_cast<float>(ledger.PoseCorrection[2]) * 1000.0F / 4096.0F};
        const Pcmf::Vector3 appliedCorrection{InLoop.GetRootCorrection()};
        ImGui::Text("pose correction (%.1f, %.1f, %.1f) mm  yaw %.3f rad",
                    static_cast<double>(correctionMillimetres[0]),
                    static_cast<double>(correctionMillimetres[1]),
                    static_cast<double>(correctionMillimetres[2]),
                    static_cast<double>(ledger.PoseCorrectionYaw) / 65536.0);
        ImGui::Text("applied root correction (%.1f, %.1f, %.1f) mm",
                    static_cast<double>(appliedCorrection.X) * 1000.0,
                    static_cast<double>(appliedCorrection.Y) * 1000.0,
                    static_cast<double>(appliedCorrection.Z) * 1000.0);
        ImGui::Text("pose root (%.1f, %.1f, %.1f) mm  display (%.1f, %.1f, %.1f) mm",
                    static_cast<double>(report.PoseRootOffset[0]) * 1000.0 / 4096.0,
                    static_cast<double>(report.PoseRootOffset[1]) * 1000.0 / 4096.0,
                    static_cast<double>(report.PoseRootOffset[2]) * 1000.0 / 4096.0,
                    static_cast<double>(report.DisplayRoot.Residual.X) * 1000.0 / 4096.0,
                    static_cast<double>(report.DisplayRoot.Residual.Y) * 1000.0 / 4096.0,
                    static_cast<double>(report.DisplayRoot.Residual.Z) * 1000.0 / 4096.0);
        ImGui::Text("contact holes %u  released anchors 0x%X", ledger.ContactHoleCount, InLoop.GetReleasedAnchorMask());

        ImGui::Separator();
        char qualityNames[192]{};
        AppendFlagName(qualityNames,
                       sizeof(qualityNames),
                       QualityFlags,
                       sizeof(QualityFlags) / sizeof(QualityFlags[0]),
                       report.MotionQualityFlags);
        ImGui::Text("quality 0x%08X [%s]", report.MotionQualityFlags, qualityNames);
        char ledgerNames[192]{};
        AppendFlagName(
            ledgerNames, sizeof(ledgerNames), LedgerFlags, sizeof(LedgerFlags) / sizeof(LedgerFlags[0]), ledger.Flags);
        ImGui::Text("ledger flags 0x%08X [%s]", ledger.Flags, ledgerNames);
        ImGui::Text("contacts %u  frames %u  supports %u",
                    query.ContactPointCount,
                    query.ContactFrameCount,
                    query.MotionSupportCount);

        ImGui::Separator();
        ImGui::TextWrapped("W/S forward  A/D strafe  Left/Right turn  Shift run");
        ImGui::TextWrapped("drag orbit  wheel zoom  F1 HUD  R reset  Ctrl+Q quit");
        if (InLoop.GetTick() == 0U)
        {
            ImGui::TextUnformatted("tip: --auto-drive uses the layer's movement preset");
        }
        ImGui::End();
    }
}  // namespace

namespace Cbl::Demo
{
    int RunPcmfLab(int argc, char** argv, ShowcaseLayer InLayer)
    {
        VisualOptions options{};
        if (!ParseOptions(argc, argv, options))
        {
            PrintUsage();
            return 2;
        }
        gActiveLayer = InLayer;
        gShowcaseLayer = "CBL Fused Demo";
        gAutoDriveEnabled = false;
        switch (InLayer)
        {
            case ShowcaseLayer::Physics:
                gShowcaseLayer = "CBL Physics Showcase";
                options.KernelBody = true;
                options.AutoDrive = true;
                if (!options.TerrainSpecified)
                {
                    options.Terrain = 2U;  // infinite slope
                }
                if (!options.PrimitiveSpecified)
                {
                    options.ForcedPrimitive = 1;  // Walk_Fwd: the first per-animation entry
                }
                break;
            case ShowcaseLayer::Animation:
                gShowcaseLayer = "CBL Animation Showcase";
                options.KernelBody = false;
                // The complete motion-field layer starts in manual 8-way/strafe mode;
                // an explicit preset (or --auto-drive) enables the scripted field.
                if (options.AutoDrivePresetSpecified)
                {
                    options.AutoDrive = true;
                }
                break;
            case ShowcaseLayer::Fused:
            default:
                gShowcaseLayer = "CBL Fused Demo";
                options.KernelBody = true;
                if (!options.TerrainSpecified)
                {
                    options.Terrain = 1U;
                }
                break;
        }
        gAutoDriveEnabled = options.AutoDrive;
        if (options.Help)
        {
            PrintUsage();
            return 0;
        }

        // Every run gets a session log; --no-log disables it explicitly and
        // --log-selftest forces it so the file checks cannot silently pass on a stub.
        if (options.LogSelfTest)
        {
            options.LogEnabled = true;
        }
        auto logger{std::make_unique<Log::Session>()};
        Log::SessionOptions logOptions{};
        logOptions.Mode = ModeName(InLayer);
        logOptions.Layer = gShowcaseLayer;
        logOptions.Arguments = BuildArguments(argc, argv, InLayer);
        logOptions.ExecutablePath = (argc > 0 && argv[0] != nullptr) ? argv[0] : "";
        if (options.LogDirectory != nullptr)
        {
            logOptions.LogDirectory = options.LogDirectory;
        }
        logOptions.MinimumLevel = options.MinimumLogLevel;
        logOptions.Enabled = options.LogEnabled;
        logOptions.CaptureInput = true;
        const bool loggingReady{logger->Begin(logOptions)};
        if (!loggingReady && options.LogSelfTest)
        {
            std::fprintf(stderr, "pcml: --log-selftest requires a writable log directory\n");
            return 1;
        }
        if (!loggingReady && options.LogEnabled)
        {
            std::fprintf(stderr, "pcml: session logging disabled (could not create the log directory)\n");
        }
        gLog = logger.get();
        if (loggingReady)
        {
            std::printf("DEMO_LOG_START directory=%s\n", logger->GetDirectory().c_str());
            std::fflush(stdout);
            logger->Info("session",
                         "start mode=%s layer=%s headless=%d terrain=%s primitive=%d preset=%u ual=%d",
                         ModeName(InLayer),
                         gShowcaseLayer,
                         options.Headless ? 1 : 0,
                         TerrainNameFromIndex(options.Terrain),
                         options.ForcedPrimitive,
                         static_cast<unsigned int>(options.AutoDrivePreset),
                         options.UalField ? 1 : 0);
            logger->Info("build", "date=%s time=%s", __DATE__, __TIME__);
        }

        // MotionForceConfig.toml: load once for every layer. The per-clip row is
        // selected whenever the active animation changes.
        const char* forceConfigPath{(options.ForceConfigPath != nullptr) ? options.ForceConfigPath
                                                                         : DefaultForceConfigPath};
        std::vector<ForceConfig::MotionForceEntry> forceEntries{};
        if (!options.ForceConfigEnabled)
        {
            gForceConfigPath = nullptr;
            gForceConfigEntries = 0U;
            gForceConfigLoaded = false;
            std::printf("force-config: disabled\n");
            logger->Info("config", "force_config=disabled");
        }
        else
        {
            std::string forceError{};
            gForceConfigLoaded = ForceConfig::LoadMotionForceConfigFile(forceConfigPath, forceEntries, forceError);
            gForceConfigPath = forceConfigPath;
            gForceConfigEntries = forceEntries.size();
            if (gForceConfigLoaded)
            {
                std::printf("force-config: %s (%zu entries)\n", forceConfigPath, forceEntries.size());
                logger->Info("config", "force_config=%s entries=%zu", forceConfigPath, forceEntries.size());
            }
            else
            {
                std::fprintf(stderr, "pcml: force config failed: %s: %s\n", forceConfigPath, forceError.c_str());
                if (options.ForceConfigSpecified)
                {
                    logger->Error("config", "force_config failed: %s: %s", forceConfigPath, forceError.c_str());
                    (void)FinishLogging(*logger, FailureSummary("force config failed"), options.LogSelfTest);
                    gLog = nullptr;
                    return 1;
                }
                logger->Warn("config", "force_config failed: %s: %s", forceConfigPath, forceError.c_str());
            }
        }
        gActiveForceClip[0] = '\0';
        gActiveForceTuning = Pcml::PcmlForceTuning{};
        ResetMotionFieldState();
        if (options.Headless)
        {
            const int result{RunHeadless(options, *logger, forceEntries, gForceConfigLoaded)};
            gLog = nullptr;
            return result;
        }

        Scene::TestScene scene{};
        BuildRenderScene(options.Terrain, scene);

        const auto failVisual = [&](const char* InReason) -> int
        {
            logger->Error("init", "%s", InReason);
            (void)FinishLogging(*logger, FailureSummary(InReason), options.LogSelfTest);
            gLog = nullptr;
            return 1;
        };

        Core::WindowConfig windowConfig{};
        windowConfig.Title = gShowcaseLayer;
        windowConfig.Width = 1280;
        windowConfig.Height = 720;
        windowConfig.Hidden = options.Hidden;
        windowConfig.VSync = true;
        Core::Window window{windowConfig};
        if (!window.IsValid())
        {
            std::fprintf(stderr, "pcml: window/OpenGL initialization failed\n");
            return failVisual("window/OpenGL initialization failed");
        }
        logger->Info("window",
                     "width=%d height=%d hidden=%d vsync=1",
                     windowConfig.Width,
                     windowConfig.Height,
                     options.Hidden ? 1 : 0);

        auto ualPreview{std::make_unique<PcmfLab::UalPreview>()};
        Pcml::PcmlLoop loop{};
        bool initialized{false};
        if (options.UalField)
        {
            if (!ualPreview->Initialize(DefaultUalModelPath(), DefaultUalSupplementPath()))
            {
                std::fprintf(stderr, "pcml: UAL model load failed: %s\n", DefaultUalModelPath());
                return failVisual("UAL model load failed");
            }
            initialized =
                loop.Initialize(MakeConfig(options, ualPreview->GetPelvisHeight(), ualPreview->GetFootHeight()),
                                ualPreview->GetSkeleton(),
                                ualPreview->TakeField());
        }
        else
        {
            initialized = loop.Initialize(MakeConfig(options, 0.0F, 0.0F));
        }
        if (!initialized)
        {
            std::fprintf(stderr, "pcml: initialization failed: %s\n", loop.GetLastError());
            logger->Error("init", "PCMF loop initialization failed: %s", loop.GetLastError());
            (void)FinishLogging(*logger, FailureSummary("initialization failed"), options.LogSelfTest);
            gLog = nullptr;
            return 1;
        }
        if (options.UalField)
        {
            const Pcmf::Skeleton& skeleton{ualPreview->GetSkeleton()};
            logger->Info("assets",
                         "model=%s supplement=%s joints=%u limbs=%u pelvis=%.3f foot=%.3f primitives=%u",
                         DefaultUalModelPath(),
                         DefaultUalSupplementPath(),
                         skeleton.JointCount,
                         skeleton.LimbCount,
                         static_cast<double>(ualPreview->GetPelvisHeight()),
                         static_cast<double>(ualPreview->GetFootHeight()),
                         loop.GetBackend().GetPrimitiveCount());
        }
        else
        {
            logger->Info("assets",
                         "reference skeleton root=%u joints=%u primitives=%u",
                         loop.GetSkeleton().RootJoint,
                         loop.GetSkeleton().JointCount,
                         loop.GetBackend().GetPrimitiveCount());
        }
        logger->Info("config",
                     "terrain=%s primitive=%d preset=%u kernel=%d ual=%d fixed_dt=%.4f frames=%d",
                     TerrainNameFromIndex(options.Terrain),
                     options.ForcedPrimitive,
                     static_cast<unsigned int>(options.AutoDrivePreset),
                     options.KernelBody ? 1 : 0,
                     options.UalField ? 1 : 0,
                     static_cast<double>(options.FixedDeltaSeconds),
                     options.FrameLimit);

        loop.SetAutoDrivePreset(options.AutoDrivePreset);
        Render::SceneRenderer sceneRenderer{};
        if (!sceneRenderer.Initialize(scene))
        {
            std::fprintf(stderr, "pcml: scene renderer initialization failed\n");
            return failVisual("scene renderer initialization failed");
        }
        Debug::DebugDraw draw{};
        if (!draw.Initialize())
        {
            std::fprintf(stderr, "pcml: debug draw initialization failed\n");
            return failVisual("debug draw initialization failed");
        }

        IMGUI_CHECKVERSION();
        if (ImGui::CreateContext() == nullptr)
        {
            std::fprintf(stderr, "pcml: ImGui context creation failed\n");
            return failVisual("ImGui context creation failed");
        }
        ImGui::GetIO().IniFilename = nullptr;
        ImGui::StyleColorsDark();
        if (!ImGui_ImplSDL3_InitForOpenGL(window.GetHandle(), SDL_GL_GetCurrentContext()))
        {
            std::fprintf(stderr, "pcml: ImGui SDL3 backend initialization failed\n");
            ImGui::DestroyContext();
            return failVisual("ImGui SDL3 backend initialization failed");
        }
        if (!ImGui_ImplOpenGL3_Init())
        {
            std::fprintf(stderr, "pcml: ImGui OpenGL3 backend initialization failed\n");
            ImGui_ImplSDL3_Shutdown();
            ImGui::DestroyContext();
            return failVisual("ImGui OpenGL3 backend initialization failed");
        }

        Scene::Camera camera{};
        camera.SetDistance(4.2F);
        camera.SetOrbitAngles(options.CameraYaw, 0.18F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});

        bool showHud{true};
        bool running{true};
        bool runtimeFailed{false};
        bool failureReported{false};
        std::int32_t renderedFrames{0};
        float accumulator{0.0F};
        std::uint64_t previousCounter{SDL_GetPerformanceCounter()};
        const bool deterministicCapture{options.FrameLimit > 0};
        LogStats stats{};
        std::uint32_t lastQuality{0U};
        std::uint64_t lastMouseMotionLogMs{0U};
        float lastInfiniteCenter{-1.0e9F};
        std::int32_t loggedPrimitive{loop.GetForcedPrimitive()};
        std::uint8_t loggedPreset{loop.GetAutoDrivePreset()};
        std::uint8_t loggedTerrain{options.Terrain};
        bool loggedHud{showHud};

        while (running)
        {
            SDL_Event event{};
            while (SDL_PollEvent(&event))
            {
                (void)ImGui_ImplSDL3_ProcessEvent(&event);
                const std::uint64_t inputFrame{static_cast<std::uint64_t>(renderedFrames)};
                switch (event.type)
                {
                    case SDL_EVENT_KEY_DOWN:
                    case SDL_EVENT_KEY_UP:
                        logger->Input(inputFrame,
                                      "key %s key=%u scancode=%d mod=0x%X repeat=%d",
                                      (event.type == SDL_EVENT_KEY_DOWN) ? "down" : "up",
                                      static_cast<unsigned int>(event.key.key),
                                      static_cast<int>(event.key.scancode),
                                      static_cast<unsigned int>(event.key.mod),
                                      event.key.repeat ? 1 : 0);
                        break;
                    case SDL_EVENT_MOUSE_BUTTON_DOWN:
                    case SDL_EVENT_MOUSE_BUTTON_UP:
                        logger->Input(inputFrame,
                                      "mouse %s button=%u clicks=%u x=%.1f y=%.1f",
                                      (event.type == SDL_EVENT_MOUSE_BUTTON_DOWN) ? "down" : "up",
                                      static_cast<unsigned int>(event.button.button),
                                      static_cast<unsigned int>(event.button.clicks),
                                      static_cast<double>(event.button.x),
                                      static_cast<double>(event.button.y));
                        break;
                    case SDL_EVENT_MOUSE_MOTION:
                    {
                        const SDL_MouseButtonFlags buttons{SDL_GetMouseState(nullptr, nullptr)};
                        const std::uint64_t nowMs{SDL_GetTicks()};
                        if ((buttons != 0U) && ((nowMs - lastMouseMotionLogMs) >= 50U))
                        {
                            logger->Input(inputFrame,
                                          "mouse motion buttons=0x%X dx=%.1f dy=%.1f x=%.1f y=%.1f",
                                          static_cast<unsigned int>(buttons),
                                          static_cast<double>(event.motion.xrel),
                                          static_cast<double>(event.motion.yrel),
                                          static_cast<double>(event.motion.x),
                                          static_cast<double>(event.motion.y));
                            lastMouseMotionLogMs = nowMs;
                        }
                        break;
                    }
                    case SDL_EVENT_MOUSE_WHEEL:
                        logger->Input(inputFrame,
                                      "mouse wheel x=%.2f y=%.2f",
                                      static_cast<double>(event.wheel.x),
                                      static_cast<double>(event.wheel.y));
                        break;
                    case SDL_EVENT_WINDOW_RESIZED:
                        logger->Input(inputFrame,
                                      "window resized width=%d height=%d",
                                      static_cast<int>(event.window.data1),
                                      static_cast<int>(event.window.data2));
                        break;
                    case SDL_EVENT_WINDOW_FOCUS_GAINED:
                    case SDL_EVENT_WINDOW_FOCUS_LOST:
                        logger->Input(inputFrame,
                                      "window %s",
                                      (event.type == SDL_EVENT_WINDOW_FOCUS_GAINED) ? "focus gained" : "focus lost");
                        break;
                    case SDL_EVENT_QUIT:
                        logger->Input(inputFrame, "window quit requested");
                        break;
                    default:
                        break;
                }
                if (event.type == SDL_EVENT_QUIT)
                {
                    logger->Info("input", "action=quit source=window");
                    running = false;
                }
                else if ((event.type == SDL_EVENT_KEY_DOWN) && (event.key.repeat == 0))
                {
                    const bool control{(event.key.mod & SDL_KMOD_CTRL) != 0};
                    if ((event.key.key == SDLK_Q) && control)
                    {
                        logger->Info("input", "action=quit source=keyboard");
                        running = false;
                    }
                    else if (event.key.key == SDLK_R)
                    {
                        logger->Info("input", "action=reset");
                        ResetMotionFieldState();
                        loop.Reset();
                        runtimeFailed = false;
                        failureReported = false;
                    }
                    else if (event.key.key == SDLK_T)
                    {
                        if (gActiveLayer == Cbl::Demo::ShowcaseLayer::Fused)
                        {
                            options.Terrain = static_cast<std::uint8_t>((options.Terrain + 1U) % 4U);
                        }
                        else
                        {
                            options.Terrain = static_cast<std::uint8_t>(
                                (options.Terrain == 0U) ? 2U : ((options.Terrain == 2U) ? 3U : 0U));
                        }
                        logger->Info("input", "action=terrain terrain=%s", TerrainNameFromIndex(options.Terrain));
                        lastInfiniteCenter = -1.0e9F;
                        ResetMotionFieldState();
                        BuildRenderScene(options.Terrain, scene, loop.GetBodyPosition().Y);
                        (void)sceneRenderer.Initialize(scene);
                        loop.SetTerrain(options.Terrain);
                        runtimeFailed = false;
                        failureReported = false;
                    }
                    else if (event.key.key == SDLK_F1)
                    {
                        showHud = !showHud;
                        logger->Info("input", "action=hud visible=%d", showHud ? 1 : 0);
                    }
                }
                else if ((event.type == SDL_EVENT_MOUSE_MOTION) && (!ImGui::GetIO().WantCaptureMouse) &&
                         (options.ScreenshotPath == nullptr))
                {
                    const SDL_MouseButtonFlags buttons{SDL_GetMouseState(nullptr, nullptr)};
                    if ((buttons & (SDL_BUTTON_LMASK | SDL_BUTTON_RMASK)) != 0U)
                    {
                        camera.Orbit(static_cast<float>(event.motion.xrel) * 0.006F,
                                     static_cast<float>(event.motion.yrel) * 0.006F);
                    }
                }
                else if ((event.type == SDL_EVENT_MOUSE_WHEEL) && (!ImGui::GetIO().WantCaptureMouse) &&
                         (options.ScreenshotPath == nullptr))
                {
                    camera.Zoom(1.0F + (event.wheel.y * 0.10F));
                }
            }

            if (gTerrainRequest != 0xFFU)
            {
                options.Terrain = gTerrainRequest;
                gTerrainRequest = 0xFFU;
                lastInfiniteCenter = -1.0e9F;
                ResetMotionFieldState();
                BuildRenderScene(options.Terrain, scene, loop.GetBodyPosition().Y);
                (void)sceneRenderer.Initialize(scene);
                loop.SetTerrain(options.Terrain);
                runtimeFailed = false;
                failureReported = false;
            }
            const bool* keys{SDL_GetKeyboardState(nullptr)};
            // The showcase layers are auto-driven inside Pcml: the physics layer follows
            // the selected animation, and the animation layer follows its movement preset.
            // Manual keys remain the fused body's input and are overridden when auto-drive is on.
            const Pcml::PcmlInput input{ReadInput(keys)};
            gLastInput = input;
            LogInputSnapshot(*logger, static_cast<std::uint64_t>(renderedFrames), input);
            const std::uint32_t maxSteps{deterministicCapture ? 1U : 8U};
            if (deterministicCapture)
            {
                // One fixed tick per rendered frame keeps --frames and the capture tick exact.
                loop.SetInput(input);
                loop.Tick();
                LogTick(*logger,
                        loop,
                        static_cast<std::uint64_t>(renderedFrames),
                        options.Terrain,
                        ModeName(gActiveLayer),
                        stats,
                        lastQuality);
                if ((renderedFrames % 30) == 0)
                {
                    LogAnimationWeights(
                        *logger, loop, static_cast<std::uint64_t>(renderedFrames), ModeName(gActiveLayer));
                }
            }
            else
            {
                const std::uint64_t now{SDL_GetPerformanceCounter()};
                const float deltaSeconds{static_cast<float>(now - previousCounter) /
                                         static_cast<float>(SDL_GetPerformanceFrequency())};
                previousCounter = now;
                accumulator += std::clamp(deltaSeconds, 0.0F, 0.1F);
                std::uint32_t steps{0U};
                while ((accumulator >= loop.GetConfig().FixedDeltaSeconds) && (steps < maxSteps))
                {
                    accumulator -= loop.GetConfig().FixedDeltaSeconds;
                    loop.SetInput(input);
                    loop.Tick();
                    LogTick(*logger,
                            loop,
                            static_cast<std::uint64_t>(renderedFrames),
                            options.Terrain,
                            ModeName(gActiveLayer),
                            stats,
                            lastQuality);
                    ++steps;
                }
                if (((renderedFrames % 30) == 0) && (steps > 0U))
                {
                    LogAnimationWeights(
                        *logger, loop, static_cast<std::uint64_t>(renderedFrames), ModeName(gActiveLayer));
                }
            }
            if (!loop.IsHealthy() && !failureReported)
            {
                runtimeFailed = true;
                failureReported = true;
                logger->Error("tick",
                              "tick %llu failed: %s",
                              static_cast<unsigned long long>(loop.GetTick()),
                              loop.GetLastError());
                std::fprintf(stderr, "pcml: tick failed: %s\n", loop.GetLastError());
            }
            (void)UpdateForceTuning(loop, *logger, forceEntries);
            gLastInput = loop.GetInput();
            UpdateMotionFieldState(loop);
            if (options.Terrain != 1U)
            {
                loop.SetInfiniteWindow(loop.GetBodyPosition().Y);
                const float center{loop.GetBodyPosition().Y};
                if (std::fabs(center - lastInfiniteCenter) >= 2.0F)
                {
                    lastInfiniteCenter = center;
                    BuildRenderScene(options.Terrain, scene, center);
                    (void)sceneRenderer.Initialize(scene);
                }
            }

            const Pcmf::Vector3 visibleRoot{
                loop.GetWorldPose()
                    .Joints[std::min(loop.GetSkeleton().RootJoint, loop.GetSkeleton().JointCount - 1U)]
                    .Translation};
            const Math::Vec3 bodyDemo{ToDemo(visibleRoot)};
            camera.SetTarget({bodyDemo.x, bodyDemo.y + 0.20F, bodyDemo.z});
            Pcmf::Pose visiblePose{};
            Pcmf::DecodePose(loop.GetPose(), visiblePose);
            ualPreview->Update(visiblePose);
            if (((renderedFrames % 30) == 0) || options.TraceAlign)
            {
                std::uint32_t worstJoint{0U};
                const float error{
                    ualPreview->MeasureAlignment(loop.GetWorldPose(), visibleRoot, loop.GetBodyYaw(), worstJoint)};
                stats.MaxAlignment = std::max(stats.MaxAlignment, static_cast<double>(error));
                logger->Debug(
                    "align", "frame=%d worst=%.4f m joint=%u", renderedFrames, static_cast<double>(error), worstJoint);
                if (error > 0.10F)
                {
                    logger->Warn("align",
                                 "frame=%d UAL/PCMF worst joint error %.4f m exceeds 0.10 m (joint=%u)",
                                 renderedFrames,
                                 static_cast<double>(error),
                                 worstJoint);
                }
                if (options.TraceAlign)
                {
                    std::printf("ual-align: frame=%d worst=%.4f m joint=%u\n",
                                renderedFrames,
                                static_cast<double>(error),
                                worstJoint);
                }
            }

            int width{0};
            int height{0};
            SDL_GetWindowSizeInPixels(window.GetHandle(), &width, &height);
            glViewport(0, 0, std::max(width, 1), std::max(height, 1));
            glClearColor(0.055F, 0.065F, 0.085F, 1.0F);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            glEnable(GL_DEPTH_TEST);

            sceneRenderer.Render(camera, width, height);
            const Math::Mat4 viewProjection{camera.GetProjectionMatrix(static_cast<float>(std::max(width, 1)) /
                                                                       static_cast<float>(std::max(height, 1))) *
                                            camera.GetViewMatrix()};
            ualPreview->Render(visibleRoot, loop.GetBodyYaw(), viewProjection);
            draw.BeginFrame();
            draw.SetDepthTestEnabled(false);
            DrawGrid(draw);
            DrawSkeleton(draw, loop.GetSkeleton(), loop.GetWorldPose());
            DrawSolesAndFeet(draw, loop.GetSkeleton(), loop.GetWorldPose());
            DrawContactEvidence(draw, loop, loop.GetSkeleton(), loop.GetWorldPose());
            DrawPredictionAndFootholds(draw, loop);
            DrawBodyAndAim(draw, loop);
            draw.Submit(viewProjection);

            // A capture always shows the live HUD, regardless of F1 state.
            if (options.ScreenshotPath != nullptr)
            {
                showHud = true;
            }
            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplSDL3_NewFrame();
            ImGui::NewFrame();
            if (gActiveLayer == Cbl::Demo::ShowcaseLayer::Animation)
            {
                if (showHud)
                {
                    DrawPureAnimationPanel(loop, options.Terrain);
                }
            }
            else
            {
                DrawHud(loop, showHud, static_cast<std::uint32_t>(renderedFrames));
                DrawShowcasePanel(loop, options.Terrain);
            }
            if (loop.GetForcedPrimitive() != loggedPrimitive)
            {
                loggedPrimitive = loop.GetForcedPrimitive();
                logger->Info("input", "action=select_primitive primitive=%d", loggedPrimitive);
            }
            if (loop.GetAutoDrivePreset() != loggedPreset)
            {
                loggedPreset = loop.GetAutoDrivePreset();
                logger->Info("input", "action=select_preset preset=%u", static_cast<unsigned int>(loggedPreset));
            }
            if (options.Terrain != loggedTerrain)
            {
                loggedTerrain = options.Terrain;
                logger->Info("input", "action=terrain terrain=%s", TerrainNameFromIndex(loggedTerrain));
            }
            if (showHud != loggedHud)
            {
                loggedHud = showHud;
                logger->Info("input", "action=hud visible=%d", loggedHud ? 1 : 0);
            }
            ImGui::Render();
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

            ++renderedFrames;
            const bool finish{(options.FrameLimit > 0) && (renderedFrames >= options.FrameLimit)};
            bool screenshotOk{true};
            if ((options.ScreenshotPath != nullptr) && finish)
            {
                screenshotOk = Core::CaptureScreenshot(options.ScreenshotPath, width, height);
                if (!screenshotOk)
                {
                    logger->Error("capture", "screenshot failed: %s", options.ScreenshotPath);
                    std::fprintf(stderr, "pcml: screenshot failed: %s\n", options.ScreenshotPath);
                }
                else
                {
                    logger->Info("capture", "screenshot=%s", options.ScreenshotPath);
                }
            }
            window.SwapBuffers();
            if (finish)
            {
                running = false;
            }
            if ((options.ScreenshotPath != nullptr) && finish && (!screenshotOk || runtimeFailed))
            {
                ImGui_ImplOpenGL3_Shutdown();
                ImGui_ImplSDL3_Shutdown();
                ImGui::DestroyContext();
                const Log::Summary summary{
                    SuccessSummary(stats, *logger, false, static_cast<std::uint64_t>(renderedFrames), loop.GetTick())};
                (void)FinishLogging(*logger, summary, options.LogSelfTest);
                gLog = nullptr;
                return 1;
            }
        }

        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplSDL3_Shutdown();
        ImGui::DestroyContext();
        const bool healthy{!runtimeFailed && loop.IsHealthy()};
        const Log::Summary summary{
            SuccessSummary(stats, *logger, healthy, static_cast<std::uint64_t>(renderedFrames), loop.GetTick())};
        const bool logOk{FinishLogging(*logger, summary, options.LogSelfTest)};
        gLog = nullptr;
        return (runtimeFailed || !logOk) ? 1 : 0;
    }
}  // namespace Cbl::Demo
