// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PcmfLabMain.cpp
 * @brief PCMF pure-animation preview: the minimal PCML loop plus a debug scene.
 *
 * The preview runs the host reference body and the PCMF pose solve at a fixed tick. It
 * draws only host-side debug geometry: the FK skeleton, soles, anchors, contact points,
 * support normals, force and aim arrows. The renderer draws in the kernel L frame
 * (+X forward, +Y right, +Z up); the avatar's glTF mesh is reflected into L by its model
 * matrix, and no simulation or debug value uses a second frame.
 */

#include <Demo/App/PcmfLab/GroundModel.h>
#include <Demo/App/PcmfLab/Pcml.h>
#include <Demo/App/PcmfLab/UalPreview.h>

#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>
#include <Demo/Animation/ClipAnalysis.h>

#include <Common/AssetRoot.h>
#include <Modes.h>

#include <Cbl/Math/Quantization.h>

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
    namespace Drive = Cbl::Kernel::Drive;
    namespace Locomotion = Cbl::Kernel::Locomotion;
    namespace Debug = Cbl::Demo::Debug;
    namespace Log = Cbl::Demo::Log;
    namespace Math = Cbl::Demo::Math;
    namespace Pcml = Cbl::Demo::PcmfLab;

    namespace PcmfLab = Cbl::Demo::PcmfLab;
    namespace Pcmf = Cbl::Pcmf;
    namespace Scene = Cbl::Demo::Scene;

    constexpr int32_t PanelWidth{580};

    const char* gShowcaseLayer{"Demo body"};

    Cbl::Demo::ShowcaseLayer gActiveLayer{Cbl::Demo::ShowcaseLayer::Fused};

    std::uint8_t gTerrainRequest{0xFFU};

    /** First-order camera follow target; removes the stair bob from the camera without hiding it on the model. */
    Math::Vec3 gSmoothedCameraTarget{};
    std::uint8_t gHasSmoothedCameraTarget{0U};

    Log::Session* gLog{nullptr};

    const std::string DefaultDriveAssetsDirectory{Cbl::Demo::AssetRoot() + "/Config"};

    const char* gDriveAssetsDirectory{nullptr};

    bool gAutoDriveEnabled{false};

    /** Draw the phase-1 ground probes over the rendered character. */
    bool gShowGroundProbes{true};

    Pcml::PcmlInput gLastInput{};

    char gTransition[96]{};

    std::uint32_t gPreviousTopPrimitive{0xFFFFFFFFU};

    char gPreviousTopName[40]{};

    bool gSlipBudgetWarned{false};

    constexpr int32_t DefaultHeadlessFrames{240};

    /** @brief The render scene is L, so kernel positions map to it unchanged. */
    [[nodiscard]] Math::Vec3 ToDemo(const Pcmf::Vector3& InKernel) noexcept
    {
        return Math::Vec3{InKernel.X, InKernel.Y, InKernel.Z};
    }

    [[nodiscard]] Math::Vec3 ToDemo(const Coupling::MotionVector& InRaw) noexcept
    {
        return Math::Vec3{static_cast<float>(InRaw.X) / 4096.0F,
                          static_cast<float>(InRaw.Y) / 4096.0F,
                          static_cast<float>(InRaw.Z) / 4096.0F};
    }

    [[nodiscard]] Math::Vec3 ToDemoDirection(const Coupling::MotionDirection& InRaw) noexcept
    {
        return Math::Vec3{static_cast<float>(InRaw.X) / 32767.0F,
                          static_cast<float>(InRaw.Y) / 32767.0F,
                          static_cast<float>(InRaw.Z) / 32767.0F};
    }

    /** @brief Shortest-arc quaternion interpolation for the visual tick blend. */
    [[nodiscard]] Pcmf::Quaternion SlerpVisual(const Pcmf::Quaternion& InFrom,
                                               const Pcmf::Quaternion& InTo,
                                               float InAlpha) noexcept
    {
        Pcmf::Quaternion to{InTo};
        float cosine{(InFrom.X * to.X) + (InFrom.Y * to.Y) + (InFrom.Z * to.Z) + (InFrom.W * to.W)};
        if (cosine < 0.0F)
        {
            to = Pcmf::Quaternion{-to.X, -to.Y, -to.Z, -to.W};
            cosine = -cosine;
        }
        if (cosine > 0.9995F)
        {
            return Pcmf::Normalize(Pcmf::Quaternion{InFrom.X + ((to.X - InFrom.X) * InAlpha),
                                                    InFrom.Y + ((to.Y - InFrom.Y) * InAlpha),
                                                    InFrom.Z + ((to.Z - InFrom.Z) * InAlpha),
                                                    InFrom.W + ((to.W - InFrom.W) * InAlpha)});
        }
        const float angle{std::acos(cosine)};
        const float sine{std::sin(angle)};
        const float scaleFrom{std::sin((1.0F - InAlpha) * angle) / sine};
        const float scaleTo{std::sin(InAlpha * angle) / sine};
        return Pcmf::Normalize(Pcmf::Quaternion{(InFrom.X * scaleFrom) + (to.X * scaleTo),
                                                (InFrom.Y * scaleFrom) + (to.Y * scaleTo),
                                                (InFrom.Z * scaleFrom) + (to.Z * scaleTo),
                                                (InFrom.W * scaleFrom) + (to.W * scaleTo)});
    }

    /** @brief Interpolate two local poses for a display frame between fixed ticks. */
    [[nodiscard]] Pcmf::Pose BlendVisualPose(const Pcmf::Pose& InFrom, const Pcmf::Pose& InTo, float InAlpha) noexcept
    {
        Pcmf::Pose out{InTo};
        out.JointCount = std::min(InFrom.JointCount, InTo.JointCount);
        for (std::uint32_t joint{0U}; joint < out.JointCount; ++joint)
        {
            const Pcmf::JointPose& from{InFrom.Joints[joint]};
            const Pcmf::JointPose& to{InTo.Joints[joint]};
            out.Joints[joint].Translation =
                Pcmf::Vector3{from.Translation.X + ((to.Translation.X - from.Translation.X) * InAlpha),
                              from.Translation.Y + ((to.Translation.Y - from.Translation.Y) * InAlpha),
                              from.Translation.Z + ((to.Translation.Z - from.Translation.Z) * InAlpha)};
            out.Joints[joint].Rotation = SlerpVisual(from.Rotation, to.Rotation, InAlpha);
        }
        out.RootPosition =
            Pcmf::Vector3{InFrom.RootPosition.X + ((InTo.RootPosition.X - InFrom.RootPosition.X) * InAlpha),
                          InFrom.RootPosition.Y + ((InTo.RootPosition.Y - InFrom.RootPosition.Y) * InAlpha),
                          InFrom.RootPosition.Z + ((InTo.RootPosition.Z - InFrom.RootPosition.Z) * InAlpha)};
        out.RootYaw = InFrom.RootYaw + (std::remainder(InTo.RootYaw - InFrom.RootYaw, 6.283185307179586F) * InAlpha);
        return out;
    }

    /** @brief Cubic Hermite between two tick values with their endpoint velocities. */
    [[nodiscard]] float HermiteVisual(
        float InFrom, float InTo, float InFromVelocity, float InToVelocity, float InTickSeconds, float InAlpha) noexcept
    {
        const float alpha2{InAlpha * InAlpha};
        const float alpha3{alpha2 * InAlpha};
        const float fromWeight{(2.0F * alpha3) - (3.0F * alpha2) + 1.0F};
        const float fromTangentWeight{alpha3 - (2.0F * alpha2) + InAlpha};
        const float toWeight{(-2.0F * alpha3) + (3.0F * alpha2)};
        const float toTangentWeight{alpha3 - alpha2};
        return (fromWeight * InFrom) + (fromTangentWeight * InTickSeconds * InFromVelocity) + (toWeight * InTo) +
               (toTangentWeight * InTickSeconds * InToVelocity);
    }

    [[nodiscard]] const char* DefaultUalModelPath() noexcept
    {
        static const std::string path{Cbl::Demo::AssetRoot() + "/UniversalAnimationLibrary/UAL1.glb"};
        return path.c_str();
    }

    /** UAL2 supplies the Walk_Fwd/Bwd/L/R family that UAL1 does not author. */

    /** @return The deepest overlap of a skinned-foot box with the reference world, metres. */
    [[nodiscard]] float MeasureRenderFootBox(const Cbl::Host::Geometry::ReferenceWorld& InWorld,
                                             const Pcmf::LimbChain& InChain,
                                             const Pcmf::Transform& InAnkle) noexcept
    {
        if ((InChain.FootBoxValid == 0U) || (InChain.FootBoxHalfExtents.X <= 1.0e-4F) ||
            (InChain.FootBoxHalfExtents.Y <= 1.0e-4F) || (InChain.FootBoxHalfExtents.Z <= 1.0e-4F))
        {
            return 0.0F;
        }
        constexpr double RawScale{16777216.0};
        const auto raw = [](float InMeters) noexcept
        { return static_cast<std::int64_t>(std::llround(static_cast<double>(InMeters) * RawScale)); };
        const Pcmf::Vector3 centre{
            Pcmf::Add(InAnkle.Translation, Pcmf::Rotate(InAnkle.Rotation, InChain.FootBoxCenter))};
        Cbl::Host::Geometry::RefOrientedBox box{};
        box.Center = Cbl::Host::Geometry::KernelRaw3{raw(centre.X), raw(centre.Y), raw(centre.Z)};
        box.HalfExtents = Cbl::Host::Geometry::KernelRaw3{
            raw(InChain.FootBoxHalfExtents.X), raw(InChain.FootBoxHalfExtents.Y), raw(InChain.FootBoxHalfExtents.Z)};
        box.OrientationX = static_cast<std::int16_t>(std::lround(static_cast<double>(InAnkle.Rotation.X) * 32767.0));
        box.OrientationY = static_cast<std::int16_t>(std::lround(static_cast<double>(InAnkle.Rotation.Y) * 32767.0));
        box.OrientationZ = static_cast<std::int16_t>(std::lround(static_cast<double>(InAnkle.Rotation.Z) * 32767.0));
        box.OrientationW = static_cast<std::int16_t>(std::lround(static_cast<double>(InAnkle.Rotation.W) * 32767.0));
        Cbl::Host::Geometry::RefContactBuffer contacts{};
        Cbl::Host::Geometry::OverlapOrientedBox(InWorld, box, contacts);
        float deepest{0.0F};
        for (std::uint32_t index{0U}; index < contacts.Count; ++index)
        {
            deepest = std::max(
                deepest, static_cast<float>(static_cast<double>(contacts.Contacts[index].Penetration) / RawScale));
        }
        return deepest;
    }

    [[nodiscard]] const char* DefaultUalSupplementPath() noexcept
    {
        static const std::string path{Cbl::Demo::AssetRoot() + "/UniversalAnimationLibrary2/UAL2.glb"};
        return path.c_str();
    }

    /** Expanded supplies the Jog_Fwd_Enter transition family. */
    [[nodiscard]] const char* DefaultUalExpandedPath() noexcept
    {
        static const std::string path{Cbl::Demo::AssetRoot() + "/AiExpandedAssets/UAL_Expanded.glb"};
        return path.c_str();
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
        OutScene.TransformToLeftHandedZUp(InTerrain == 1U);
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

    void DrawSkeleton(Debug::DebugDraw& InOutDraw,
                      const Pcmf::Skeleton& InSkeleton,
                      const Pcmf::WorldPose& InWorld) noexcept
    {
        constexpr Math::Vec3 boneColor{0.35F, 0.78F, 1.0F};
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
        }
    }

    /**
     * @brief Draw every skeleton joint as a white screen-space dot.
     *
     * The line renderer has no point primitive, and a cross at every joint turns the body into
     * a web. A small filled circle is the whole marker; probe joints are drawn later on top.
     */
    void DrawSkeletonDots(const Pcmf::Skeleton& InSkeleton,
                          const Pcmf::WorldPose& InWorld,
                          const Math::Mat4& InViewProjection)
    {
        const ImVec2 display{ImGui::GetIO().DisplaySize};
        if ((display.x <= 0.0F) || (display.y <= 0.0F))
        {
            return;
        }
        ImDrawList* drawList{ImGui::GetForegroundDrawList()};
        const std::uint32_t count{std::min({InSkeleton.JointCount, InWorld.JointCount, Pcmf::MaxSkeletonJoints})};
        for (std::uint32_t index{0U}; index < count; ++index)
        {
            const Pcmf::Vector3& point{InWorld.Joints[index].Translation};
            const Math::Vec4 clip{InViewProjection * Math::Vec4{point.X, point.Y, point.Z, 1.0F}};
            if (!(clip.w > 1.0e-5F))
            {
                continue;
            }
            const float inverseW{1.0F / clip.w};
            const ImVec2 screen{((clip.x * inverseW) * 0.5F + 0.5F) * display.x,
                                (1.0F - ((clip.y * inverseW) * 0.5F + 0.5F)) * display.y};
            // Finger and toe links are a few centimetres long; a smaller dot keeps the hand
            // readable while the major joints keep the full-size marker.
            float radius{2.8F};
            const Pcmf::Joint& joint{InSkeleton.Joints[index]};
            if ((joint.Parent != 0xFFFFFFFFU) && (joint.Parent < count))
            {
                const Pcmf::Vector3 offset{Pcmf::Subtract(point, InWorld.Joints[joint.Parent].Translation)};
                if (Pcmf::Length(offset) < 0.035F)
                {
                    radius = 1.6F;
                }
            }
            drawList->AddCircleFilled(screen, radius, IM_COL32(240, 244, 250, 235), 8);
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

    /** @return The display colour of one probe. */
    [[nodiscard]] constexpr Math::Vec3 ProbeColor(std::uint32_t InProbe) noexcept
    {
        return (InProbe == 0U) ? Math::Vec3{1.0F, 0.20F, 0.20F}
                               : ((InProbe == 1U) ? Math::Vec3{1.0F, 0.25F, 1.0F} : Math::Vec3{0.20F, 1.0F, 1.0F});
    }

    /** Draw the probe dots, the joint-to-sole link, and the left-foot labels. */
    void DrawProbeOverlay(const Pcml::GroundProbePose (&InProbes)[Pcml::GroundProbeLimbCount][Pcml::GroundProbeCount],
                          const Math::Mat4& InViewProjection)
    {
        const ImVec2 display{ImGui::GetIO().DisplaySize};
        if ((display.x <= 0.0F) || (display.y <= 0.0F))
        {
            return;
        }
        ImDrawList* drawList{ImGui::GetForegroundDrawList()};
        const auto project = [&display, &InViewProjection](const Pcmf::Vector3& InPoint, ImVec2& Out) noexcept
        {
            const Math::Vec4 clip{InViewProjection * Math::Vec4{InPoint.X, InPoint.Y, InPoint.Z, 1.0F}};
            if (!(clip.w > 1.0e-5F))
            {
                return false;
            }
            const float inverseW{1.0F / clip.w};
            Out = ImVec2{((clip.x * inverseW) * 0.5F + 0.5F) * display.x,
                         (1.0F - ((clip.y * inverseW) * 0.5F + 0.5F)) * display.y};
            return true;
        };
        // Label one foot only: both feet carry the same three probes, and two label sets overlap
        // whenever the feet pass close to each other. The dots still mark both feet.
        constexpr std::uint32_t LabelLimb{0U};
        for (std::uint32_t limb{0U}; limb < Pcml::GroundProbeLimbCount; ++limb)
        {
            for (std::uint32_t probe{0U}; probe < Pcml::GroundProbeCount; ++probe)
            {
                ImVec2 joint{};
                ImVec2 origin{};
                if (!project(InProbes[limb][probe].Joint, joint) || !project(InProbes[limb][probe].Origin, origin))
                {
                    continue;
                }
                const ImU32 color{ImGui::ColorConvertFloat4ToU32(
                    ImVec4(ProbeColor(probe).x, ProbeColor(probe).y, ProbeColor(probe).z, 1.0F))};
                drawList->AddLine(joint, origin, color, 1.5F);
                drawList->AddCircleFilled(joint, 6.5F, color, 12);
                drawList->AddCircle(joint, 6.5F, IM_COL32(8, 12, 20, 220), 12, 1.5F);
                drawList->AddCircleFilled(origin, 3.2F, color, 10);
                if (limb != LabelLimb)
                {
                    continue;
                }
                const char* name{(probe == 0U) ? "ankle" : ((probe == 1U) ? "ball" : "leaf")};
                char label[16]{};
                std::snprintf(label, sizeof(label), "L %s", name);
                const ImVec2 textSize{ImGui::CalcTextSize(label)};
                const ImVec2 offset{(probe == 0U)
                                        ? ImVec2(-textSize.x * 0.5F, -textSize.y - 16.0F)
                                        : ((probe == 1U) ? ImVec2(16.0F, -textSize.y - 4.0F) : ImVec2(16.0F, 8.0F))};
                const ImVec2 position{
                    std::clamp(joint.x + offset.x, 2.0F, std::max(2.0F, display.x - textSize.x - 2.0F)),
                    std::clamp(joint.y + offset.y, 2.0F, std::max(2.0F, display.y - textSize.y - 2.0F))};
                const ImVec2 leaderStart{(offset.x < 0.0F)
                                             ? ImVec2(position.x + textSize.x, position.y + (textSize.y * 0.5F))
                                             : ImVec2(position.x, position.y + (textSize.y * 0.5F))};
                drawList->AddLine(leaderStart, joint, color, 1.0F);
                drawList->AddRectFilled(ImVec2(position.x - 3.0F, position.y - 2.0F),
                                        ImVec2(position.x + textSize.x + 3.0F, position.y + textSize.y + 2.0F),
                                        IM_COL32(10, 16, 26, 200),
                                        4.0F);
                drawList->AddText(position, color, label);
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

        if (InLoop.GetConfig().KernelOnly != 0U)
        {
            // The coupling query is empty in kernel-only mode; the drive's per-limb normal load
            // is the contact evidence, drawn as a vertical force arrow at the visible sole.
            const Pcml::ContactGroundingResult& grounding{InLoop.GetContactGrounding()};
            for (std::uint32_t limb{0U}; limb < std::min(InSkeleton.LimbCount, 2U); ++limb)
            {
                const Pcml::ContactLimbResult& contact{grounding.Limbs[limb]};
                if (contact.Anchored == 0U)
                {
                    continue;
                }
                const Math::Vec3 point{ToDemo(contact.Ankle)};
                const Math::Vec3 normal{ToDemo(contact.Normal)};
                InOutDraw.AddCross(point, 0.035F, contactColor);
                InOutDraw.AddArrow(point, point + (normal * 0.22F), normalColor, 0.035F);
                const Math::Vec3 anchor{ToDemo(contact.Anchor)};
                InOutDraw.AddCross({anchor.x, anchor.y, point.z + 0.02F}, 0.08F, anchorColor);
                const float load{InLoop.GetKernelNormalForce(static_cast<int>(limb))};
                if (!(load > 0.0F))
                {
                    continue;
                }
                const float length{0.16F + (0.34F * std::clamp(load / 800.0F, 0.0F, 1.0F))};
                InOutDraw.AddArrow(point, {point.x, point.y, point.z + length}, forceColor, 0.05F);
            }
            return;
        }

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
                {anchorPoint.x, anchorPoint.y, 0.02F}, {anchorPoint.x, anchorPoint.y, 0.30F}, anchorColor);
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
                InOutDraw.AddArrow({point.x, point.y, 0.01F}, {point.x, point.y, 0.01F + length}, forceColor, 0.05F);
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
                Pcmf::Add(ankle.Translation, Pcmf::Rotate(ankle.Rotation, Pcmf::Vector3{0.11F, 0.0F, -0.08F}))};
            InOutDraw.AddLine(ToDemo(ankle.Translation), ToDemo(sole), anchorColor);
        }
    }

    void DrawBodyAndAim(Debug::DebugDraw& InOutDraw,
                        const Pcml::PcmlLoop& InLoop,
                        const Pcmf::Vector3& InBody,
                        const Pcmf::Vector3& InVisibleRoot,
                        float InBodyYaw) noexcept
    {
        const Math::Vec3 world{ToDemo(InBody)};
        const Math::Vec3 visibleRoot{ToDemo(InVisibleRoot)};
        constexpr Math::Vec3 rootColor{0.95F, 0.95F, 0.95F};
        constexpr Math::Vec3 aimColor{0.95F, 0.45F, 0.95F};

        const Pcmf::Vector3 correction{InLoop.GetRootCorrection()};
        if ((correction.X != 0.0F) || (correction.Y != 0.0F) || (correction.Z != 0.0F))
        {
            InOutDraw.AddLine(world, visibleRoot, rootColor);
        }

        const float aimYaw{InBodyYaw + (static_cast<float>(InLoop.GetQuery().AimYaw) / 65536.0F)};
        const Math::Vec3 aim{std::cos(aimYaw), std::sin(aimYaw), 0.0F};
        const float aimZ{world.z + 0.02F};
        InOutDraw.AddArrow(
            {world.x, world.y, aimZ}, {world.x + (aim.x * 0.85F), world.y + (aim.y * 0.85F), aimZ}, aimColor, 0.06F);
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
            InOutDraw.AddLine({foothold.x, foothold.y, 0.01F}, {foothold.x, foothold.y, 0.22F}, footholdColor);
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
        bool DriveAssetsSpecified{false};
        const char* DriveAssetsDirectory{nullptr};
        const char* LogDirectory{nullptr};
        Log::Level MinimumLogLevel{Log::Level::Debug};
        float CameraYaw{3.14159265F};
        float CameraPitch{0.18F};
        float CameraDistance{4.2F};
        /** Extra camera target height above the body; lifts the subject below the panels. Capture-only. */
        float CameraTargetLift{0.0F};

        std::uint8_t AutoDrivePreset{1U};

        bool AutoDrivePresetSpecified{false};
        int32_t ForcedPrimitive{-1};
        bool PrimitiveSpecified{false};
        int32_t SwitchPrimitive{-1};
        std::uint32_t SwitchFrame{0U};
        int32_t GroundMedium{0};
        std::uint8_t Terrain{0U};
        bool TerrainSpecified{false};
        int32_t FrameLimit{0};
        /** Visual-run capture point in rendered display frames; -1 disables. */
        int32_t CaptureFrame{-1};
        /** Display frame cap in Hz; a multiple of the tick rate keeps the interpolation grid uniform. */
        int32_t FrameCapHz{120};
        float FixedDeltaSeconds{1.0F / 60.0F};
        int WindowWidth{1280};
        int WindowHeight{720};
        const char* ScreenshotPath{nullptr};
        const char* ClipAnalysisDumpPath{nullptr};
        /** Print each showcase primitive's measured speed, velocity, and reference seed. */
        bool DumpClipMotion{false};
        /** Hide the HUD and the showcase panel; the world overlays stay. Capture-only. */
        bool HideUi{false};
        /** Hide the left HUD only, keeping the showcase panel. Capture-only. */
        bool HideHud{false};
        /** Hide the skeleton, contact evidence, and foothold overlays. Capture-only. */
        bool HideDebug{false};
    };

    void PrintUsage() noexcept
    {
        std::printf("usage: CBLDemo --mode fused|physics|animation [--headless] [--frames N]\n"
                    "                       [--fixed-dt SECONDS] [--trace]\n"
                    "                       [--auto-drive] [--kernel] [--primitive N] [--ground-medium N]\n"
                    "                       [--terrain flat|course|slope|stairs] [--trace-align]\n"
                    "                       [--width N] [--height N] [--frame-cap HZ] [--screenshot PATH]\n"
                    "                       [--capture-frame N] [--hidden] [--help]\n"
                    "                       [--dump-clip-analysis PATH]\n"
                    "  --headless        run without a window and print a summary\n"
                    "  --frames N        stop after N frames/ticks (headless default: %d)\n"
                    "  --frame-cap HZ    display frame cap (0 disables; default: 120 = 2 frames/tick)\n"
                    "  --fixed-dt S      fixed tick duration in seconds (default: 1/60)\n"
                    "  --width N         window/capture width (default: 1280)\n"
                    "  --height N        window/capture height (default: 720)\n"
                    "  --trace           print one line per tick\n"
                    "  --auto-drive      deterministic drive (physics/animation layers force it)\n"
                    "  --kernel          use the kernel host backend for body/contact displacement\n"
                    "  --ual             use the UAL-sampled PCMF field (headless/visual)\n"
                    "  --primitive N      force one PCMF animation primitive (-1 blends; default -1)\n"
                    "  --ground-medium N  select a baked ground medium (0 = default; physics layer)\n"
                    "  --terrain NAME     flat | course | slope | stairs (physics default flat)\n"
                    "  --trace-align     print the UAL/PCMF joint alignment error (UAL layers)\n"
                    "  --align-limit M   fail the run when the worst alignment error exceeds M metres\n"
                    "  --preset N        blended-field movement preset (0-3) for the animation layer\n"
                    "  --camera-yaw RAD  initial orbit yaw (default: 3.14159, behind +X)\n"
                    "  --camera-pitch RAD  initial orbit elevation (default: 0.18)\n"
                    "  --camera-distance M  initial orbit distance (default: 4.2)\n"
                    "  --camera-target-lift M  raise the orbit target above the body (capture framing)\n"
                    "  --log-dir PATH    log root (default: <exe>/../../logs)\n"
                    "  --no-log          disable the automatic session log\n"
                    "  --log-level L     debug | info | warn | error (default: debug)\n"
                    "  --log-selftest    validate demo.log/input.log/ticks.csv before exit\n"
                    "  --drive-assets P  drive authoring directory (default: Demo/Assets/Config)\n"
                    "  --screenshot P    write a PNG before exit; requires a visual run\n"
                    "  --capture-frame N capture at visual display frame N instead of --frames\n"
                    "  --hide-ui         hide the HUD and showcase panel (clean capture)\n"
                    "  --hide-hud        hide the left HUD, keep the showcase panel\n"
                    "  --hide-debug      hide skeleton and contact overlays (clean capture)\n"
                    "  --dump-clip-analysis P  write the Studio contact analysis of every showcase clip\n"
                    "  --dump-clip-motion      print each primitive's speed, velocity, and reference seed\n"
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
            if ((std::strcmp(argument, "--camera-pitch") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const double parsed{std::strtod(argv[++index], &end)};
                if ((end == argv[index]) || (*end != '\0') || (!std::isfinite(parsed)))
                {
                    std::fprintf(stderr, "--camera-pitch must be a finite number of radians\n");
                    return false;
                }
                OutOptions.CameraPitch = static_cast<float>(parsed);
                continue;
            }
            if ((std::strcmp(argument, "--camera-distance") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const double parsed{std::strtod(argv[++index], &end)};
                if ((end == argv[index]) || (*end != '\0') || (!std::isfinite(parsed)) || (parsed <= 0.0))
                {
                    std::fprintf(stderr, "--camera-distance must be a positive number of metres\n");
                    return false;
                }
                OutOptions.CameraDistance = static_cast<float>(parsed);
                continue;
            }
            if ((std::strcmp(argument, "--camera-target-lift") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const double parsed{std::strtod(argv[++index], &end)};
                if ((end == argv[index]) || (*end != '\0') || (!std::isfinite(parsed)))
                {
                    std::fprintf(stderr, "--camera-target-lift must be a finite number of metres\n");
                    return false;
                }
                OutOptions.CameraTargetLift = static_cast<float>(parsed);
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
            if ((std::strcmp(argument, "--drive-assets") == 0) && ((index + 1) < argc))
            {
                OutOptions.DriveAssetsDirectory = argv[++index];
                OutOptions.DriveAssetsSpecified = true;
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
            if ((std::strcmp(argument, "--switch-primitive") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const long parsed{std::strtol(argv[++index], &end, 10)};
                if ((end == argv[index]) || (*end != '\0') || (parsed < 0L) || (parsed > 64L))
                {
                    std::fprintf(stderr, "--switch-primitive must be in [0, 64]\n");
                    return false;
                }
                OutOptions.SwitchPrimitive = static_cast<int32_t>(parsed);
                continue;
            }
            if ((std::strcmp(argument, "--switch-frame") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const long parsed{std::strtol(argv[++index], &end, 10)};
                if ((end == argv[index]) || (*end != '\0') || (parsed < 0L))
                {
                    std::fprintf(stderr, "--switch-frame must be >= 0\n");
                    return false;
                }
                OutOptions.SwitchFrame = static_cast<std::uint32_t>(parsed);
                continue;
            }
            if ((std::strcmp(argument, "--ground-medium") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const long parsed{std::strtol(argv[++index], &end, 10)};
                if ((end == argv[index]) || (*end != '\0') || (parsed < 0L) || (parsed >= 8L))
                {
                    std::fprintf(stderr, "--ground-medium must be in [0, 7]\n");
                    return false;
                }
                OutOptions.GroundMedium = static_cast<int32_t>(parsed);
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
            if ((std::strcmp(argument, "--capture-frame") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const long parsed{std::strtol(argv[++index], &end, 10)};
                if ((end == argv[index]) || (*end != '\0') || (parsed < 0L) || (parsed > 1000000L))
                {
                    std::fprintf(stderr, "--capture-frame must be in [0, 1000000]\n");
                    return false;
                }
                OutOptions.CaptureFrame = static_cast<int32_t>(parsed);
                continue;
            }
            if ((std::strcmp(argument, "--frame-cap") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const long parsed{std::strtol(argv[++index], &end, 10)};
                if ((end == argv[index]) || (*end != '\0') || (parsed < 0L) || (parsed > 1000L))
                {
                    std::fprintf(stderr, "--frame-cap must be in [0, 1000]\n");
                    return false;
                }
                OutOptions.FrameCapHz = static_cast<int32_t>(parsed);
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
            if ((std::strcmp(argument, "--width") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const long parsed{std::strtol(argv[++index], &end, 10)};
                if ((end == argv[index]) || (*end != '\0') || (parsed < 320L) || (parsed > 8192L))
                {
                    std::fprintf(stderr, "--width must be in [320, 8192]\n");
                    return false;
                }
                OutOptions.WindowWidth = static_cast<int>(parsed);
                continue;
            }
            if ((std::strcmp(argument, "--height") == 0) && ((index + 1) < argc))
            {
                char* end{nullptr};
                const long parsed{std::strtol(argv[++index], &end, 10)};
                if ((end == argv[index]) || (*end != '\0') || (parsed < 240L) || (parsed > 8192L))
                {
                    std::fprintf(stderr, "--height must be in [240, 8192]\n");
                    return false;
                }
                OutOptions.WindowHeight = static_cast<int>(parsed);
                continue;
            }
            if ((std::strcmp(argument, "--screenshot") == 0) && ((index + 1) < argc))
            {
                OutOptions.ScreenshotPath = argv[++index];
                continue;
            }
            if (std::strcmp(argument, "--hide-ui") == 0)
            {
                OutOptions.HideUi = true;
                continue;
            }
            if (std::strcmp(argument, "--hide-hud") == 0)
            {
                OutOptions.HideHud = true;
                continue;
            }
            if (std::strcmp(argument, "--hide-debug") == 0)
            {
                OutOptions.HideDebug = true;
                continue;
            }
            if ((std::strcmp(argument, "--dump-clip-analysis") == 0) && ((index + 1) < argc))
            {
                OutOptions.ClipAnalysisDumpPath = argv[++index];
                continue;
            }
            if (std::strcmp(argument, "--dump-clip-motion") == 0)
            {
                OutOptions.DumpClipMotion = true;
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
        if ((OutOptions.ScreenshotPath != nullptr) && (OutOptions.FrameLimit <= 0) && (OutOptions.CaptureFrame < 0))
        {
            std::fprintf(stderr, "--screenshot requires --frames N (deterministic) or --capture-frame N (visual)\n");
            return false;
        }
        if ((OutOptions.CaptureFrame >= 0) && (OutOptions.ScreenshotPath == nullptr))
        {
            std::fprintf(stderr, "--capture-frame requires --screenshot PATH\n");
            return false;
        }
        return true;
    }

    /** @brief Convert the project analysis settings into the detection settings the preview uses. */
    [[nodiscard]] Pcml::ContactDetectSettings MakeContactSettings(
        const Cbl::Demo::Config::AnalysisSettings& InSettings) noexcept
    {
        Pcml::ContactDetectSettings settings{};
        settings.EnterHeightM = InSettings.ContactEnterHeightM;
        settings.ExitFactor = InSettings.ContactExitFactor;
        settings.MinFrames = InSettings.ContactMinFrames;
        settings.SampleRateHz = InSettings.SampleRateHz;
        settings.ContactOffsetM[0] = InSettings.ContactOffsetM[0];
        settings.ContactOffsetM[1] = InSettings.ContactOffsetM[1];
        settings.BothFeet = InSettings.ContactBothFeet;
        return settings;
    }

    /**
     * @brief Write the Studio contact analysis of every showcase clip as a cbl.contact-analysis file.
     *
     * The file keeps the Studio bake format, so it can be compared byte for byte with
     * Demo/Assets/Config/ContactAnalysis.toml.
     *
     * @param InPreview Loaded UAL preview with the showcase clip table.
     * @param InSettings Project analysis settings.
     * @param InPath Destination TOML path.
     * @return true when every showcase clip was analysed and written.
     */
    [[nodiscard]] bool WriteClipAnalysisDump(const Pcml::UalPreview& InPreview,
                                             const Cbl::Demo::Config::AnalysisSettings& InSettings,
                                             const char* InPath) noexcept
    {
        std::FILE* file{std::fopen(InPath, "wb")};
        if (file == nullptr)
        {
            std::fprintf(stderr, "clip-analysis: cannot write %s\n", InPath);
            return false;
        }
        const Cbl::Demo::Asset::GltfAsset& asset{InPreview.GetAsset()};
        std::fprintf(file, "# Generated by CBL Parameter Studio; do not edit by hand.\n");
        std::fprintf(file, "# The C++ host loads these exact contact windows and ground velocities.\n");
        std::fprintf(file, "format = \"cbl.contact-analysis\"\n");
        std::fprintf(file, "\n[meta]\nversion = 1\nsource = \"UAL1+UAL2+UAL_Expanded\"\n");
        std::uint32_t written{0U};
        std::uint32_t failed{0U};
        for (std::uint32_t index{0U}; index < InPreview.GetShowcaseCount(); ++index)
        {
            const std::int32_t clip{InPreview.GetShowcaseClip(index)};
            const char* name{InPreview.GetShowcaseInfo(index).SourceClip};
            const bool loop{Cbl::Demo::PcmfLab::IsLoopClipName(name)};
            Cbl::Demo::Animation::ClipAnalysisSettings settings{};
            settings.EnterHeightM = InSettings.ContactEnterHeightM;
            settings.ExitFactor = InSettings.ContactExitFactor;
            settings.MinFrames = InSettings.ContactMinFrames;
            settings.SampleRateHz = InSettings.SampleRateHz;
            settings.ContactOffsetM[0] = InSettings.ContactOffsetM[0];
            settings.ContactOffsetM[1] = InSettings.ContactOffsetM[1];
            settings.BothFeet = InSettings.ContactBothFeet;
            settings.Loop = loop;
            Cbl::Demo::Animation::ClipAnalysisResult result{};
            Cbl::Demo::Animation::ClipAnalysisDiagnostics diagnostics{};
            if (!Cbl::Demo::Animation::AnalyzeClip(asset, clip, settings, result, &diagnostics))
            {
                ++failed;
                std::fprintf(stderr, "clip-analysis: %s failed\n", name);
                continue;
            }
            std::fprintf(file, "\n[clip.\"%s\"]\n", name);
            std::fprintf(file, "duration = %.6f\n", static_cast<double>(InPreview.GetClipDuration(clip)));
            std::fprintf(file, "speed = %.6f\n", static_cast<double>(result.SpeedMps));
            std::fprintf(file, "velocity_x = %.6f\n", static_cast<double>(result.GroundVelocityX));
            std::fprintf(file, "velocity_y = %.6f\n", static_cast<double>(result.GroundVelocityY));
            std::fprintf(file, "loop = %d\n", loop ? 1 : 0);
            for (std::size_t contact{0U}; contact < result.Contacts.size(); ++contact)
            {
                const Cbl::Demo::Animation::ClipContactWindow& window{result.Contacts[contact]};
                std::fprintf(file, "[clip.\"%s\".contact.\"%zu\"]\n", name, contact);
                std::fprintf(file, "foot = %u\n", static_cast<unsigned int>(window.Foot));
                std::fprintf(file, "start = %.6f\n", static_cast<double>(window.StartS));
                std::fprintf(file, "end = %.6f\n", static_cast<double>(window.EndS));
            }

            // TEMPORARY VERIFICATION: print the baked plantedness curve of the two walk loops.
            if ((std::strcmp(name, "Walk_Fwd_Loop") == 0) || (std::strcmp(name, "Walk_Bwd_Loop") == 0))
            {
                for (std::uint32_t foot{0U}; foot < 2U; ++foot)
                {
                    std::printf("plantweight %s foot=%u:", name, static_cast<unsigned int>(foot));
                    for (std::uint32_t sample{0U}; sample < Cbl::Demo::Animation::ClipPlantWeightSamples; ++sample)
                    {
                        std::printf(" %.2f", static_cast<double>(result.PlantWeight[foot][sample]));
                    }
                    std::printf("\n");
                }
            }
            ++written;
        }
        std::fclose(file);
        std::printf("clip-analysis: wrote %u clips (%u failed) to %s\n", written, failed, InPath);
        return failed == 0U;
    }

    [[nodiscard]] Pcml::PcmlConfig MakeConfig(const VisualOptions& InOptions,
                                              float InPelvisHeight,
                                              float InFootHeight,
                                              float InSoleThicknessLeft = 0.0F,
                                              float InSoleThicknessRight = 0.0F) noexcept
    {
        Pcml::PcmlConfig config{};
        config.FixedDeltaSeconds = InOptions.FixedDeltaSeconds;
        config.UseKernelBody = InOptions.KernelBody ? 1U : 0U;
        // The UAL clips are retargeted through a lateral reflection, so the authored rows'
        // lateral lobe must be mirrored into the demo body frame.
        config.MirrorLateralDrive = InOptions.UalField ? 1U : 0U;
        // The retargeted UAL rig can reach full stance-leg extension mid-stance; fade the pose
        // anchor there instead of letting the reach clamp slide the planted boot. This is a
        // property of the retargeted rig, not of the scene: a game supplies it with its character
        // rig. The reference skeleton keeps its anchor and the clamp behavior.
        config.ReleaseUnreachablePoseLock =
            ((gActiveLayer == Cbl::Demo::ShowcaseLayer::Physics) && InOptions.UalField) ? 1U : 0U;
        // The walk cap is the host default; the loop zeroes it for a fast primitive at
        // initialization and at every primitive switch, so a walk-to-jog switch does not keep the
        // walk cap and drag the jog's fast swing behind the body.
        config.MaxTargetSpeedMps = 2.4F;
        // The boot roll is deliberately not capped: a slower flatten leaves the toe on the plane
        // and the heel above it for the whole stance, which reads as tiptoe walking. The target
        // cap and the display follower smooth the foot without changing its contact.
        // The pure-physics layer is the kernel body plus the raw clip; it does not run the
        // PCMF solve, the coupling scheduler, the plan, or the pose correction.
        config.KernelOnly =
            ((gActiveLayer == Cbl::Demo::ShowcaseLayer::Physics) && (config.UseKernelBody != 0U)) ? 1U : 0U;
        config.AutoDrive = InOptions.AutoDrive ? 1U : 0U;
        config.ForcedPrimitiveId = InOptions.ForcedPrimitive;
        config.GroundMedium = InOptions.GroundMedium;
        config.ScenePreset = InOptions.Terrain;
        config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(InOptions.Terrain);
        config.DriveAssetsDirectory = InOptions.DriveAssetsDirectory;
        // The pure-physics layer uses the Walk rows re-baked for the retargeted UAL character.
        // The internal reference skeleton keeps the repository profile it was calibrated on; the
        // two rigs have different limb axes, so one row set cannot serve both.
        if ((config.DriveAssetsDirectory == nullptr) && (gActiveLayer == Cbl::Demo::ShowcaseLayer::Physics) &&
            InOptions.UalField)
        {
            static const std::string ualConfig{Cbl::Demo::AssetRoot() + "/Config/Ual"};
            config.DriveAssetsDirectory = ualConfig.c_str();
        }
        if (InPelvisHeight > 0.3F)
        {
            config.BodyHeight = InPelvisHeight;
        }
        if (InFootHeight > 0.0F)
        {
            config.FootHeight = InFootHeight;
        }
        config.FootSoleThickness[0] = InSoleThicknessLeft;
        config.FootSoleThickness[1] = InSoleThicknessRight;
        config.StairStepMarginM = 0.05F;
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
        }
        else if (phase < 0.5F)
        {
            input.MoveRight = 1.0F;
        }
        else if (phase < 0.75F)
        {
            input.MoveForward = -1.0F;
        }
        else
        {
            input.MoveRight = -1.0F;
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
        const Pcmf::FieldPrimitiveInfo info{InLoop.GetPrimitiveInfo(top)};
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

    /** @return The number of loaded limbs the drive currently reports. */
    [[nodiscard]] std::uint32_t DriveContactCount(const Pcml::PcmlLoop& InLoop) noexcept
    {
        if (InLoop.GetConfig().KernelOnly == 0U)
        {
            const Coupling::MotionReport& report{InLoop.GetReport()};
            return static_cast<std::uint32_t>(report.Limbs[0].Contact != Coupling::ContactState::Swing) +
                   static_cast<std::uint32_t>(report.Limbs[1].Contact != Coupling::ContactState::Swing);
        }
        const Drive::PlantSet& plants{InLoop.GetDrivePlants()};
        return static_cast<std::uint32_t>(plants.Limbs[0].PlantId != 0U) +
               static_cast<std::uint32_t>(plants.Limbs[1].PlantId != 0U);
    }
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
        if (InLoop.GetConfig().KernelOnly != 0U)
        {
            record.Contacts = DriveContactCount(InLoop);
            record.Supports = record.Contacts;
        }
        else
        {
            record.Contacts = query.ContactPointCount;
            record.Supports = query.MotionSupportCount;
        }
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

        const float slipLimit{InLoop.GetSlipLimitMeters()};
        const double slip{std::max(static_cast<double>(record.SlipLeft), static_cast<double>(record.SlipRight))};
        if ((slipLimit > 0.0F) && !gSlipBudgetWarned && (slip > static_cast<double>(slipLimit)))
        {
            gSlipBudgetWarned = true;
            InLogger.Warn("slip_budget",
                          "tick=%llu max_foot_slip=%.4f m exceeds the project %.4f m slip limit",
                          static_cast<unsigned long long>(record.Tick),
                          slip,
                          static_cast<double>(slipLimit));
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
            const Pcmf::FieldPrimitiveInfo info{InLoop.GetPrimitiveInfo(weight.PrimitiveId)};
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
                       "input forward=%.2f right=%.2f turn=%.2f run=%u sprint=%u ladder=%.3f",
                       static_cast<double>(InInput.MoveForward),
                       static_cast<double>(InInput.MoveRight),
                       static_cast<double>(InInput.Turn),
                       static_cast<unsigned int>(InInput.Run),
                       static_cast<unsigned int>(InInput.Sprint),
                       static_cast<double>(InInput.LadderMagnitude));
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
        if (primitive >= InLoop.GetPrimitiveCount())
        {
            return Pcmf::FieldPrimitiveInfo{};
        }
        return InLoop.GetPrimitiveInfo(primitive);
    }

    /** @return A fixed-width gap string; a miss prints no number instead of a false zero. */
    [[nodiscard]] const char* ProbeGapText(const Pcml::GroundProbeSample& InProbe, char (&OutText)[16]) noexcept
    {
        if (InProbe.Hit == 0U)
        {
            std::snprintf(OutText, sizeof(OutText), "   -");
        }
        else
        {
            std::snprintf(OutText, sizeof(OutText), "%+.3f", static_cast<double>(InProbe.Gap));
        }
        return OutText;
    }

    void PrintTraceLine(const Pcml::PcmlLoop& InLoop) noexcept
    {
        const Coupling::MotionQuery& query{InLoop.GetQuery()};
        const Coupling::MotionReport& report{InLoop.GetReport()};
        const Coupling::MotionLedgerState& ledger{InLoop.GetLedger()};
        const Pcmf::PcmfObservability& observation{InLoop.GetObservability()};
        const std::uint32_t contacts{DriveContactCount(InLoop)};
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
            std::printf("  kernel pos=(%.3f, %.3f, %.3f) vel=(%.3f, %.3f) yaw=%.3f disp=%.3f force=%.0f "
                        "load=%.0f,%.0f support=%.0f/%.0f duty=%.2f pure=%u\n",
                        static_cast<double>(InLoop.GetBodyPosition().X),
                        static_cast<double>(InLoop.GetBodyPosition().Y),
                        static_cast<double>(InLoop.GetBodyPosition().Z),
                        static_cast<double>(InLoop.GetBodyVelocity().X),
                        static_cast<double>(InLoop.GetBodyVelocity().Y),
                        static_cast<double>(InLoop.GetBodyYaw()),
                        static_cast<double>(InLoop.GetKernelDisplacement()),
                        static_cast<double>(InLoop.GetKernelTotalForce()),
                        static_cast<double>(InLoop.GetKernelNormalForce(0)),
                        static_cast<double>(InLoop.GetKernelNormalForce(1)),
                        static_cast<double>(InLoop.GetSupportForce()),
                        static_cast<double>(InLoop.GetDrive().SupportTargetNewtons),
                        static_cast<double>(InLoop.GetSupportDuty()),
                        static_cast<unsigned int>(InLoop.GetPureContactProgram()));
            const Pcmf::WorldPose& world{InLoop.GetWorldPose()};
            if (world.JointCount > 0U)
            {
                const std::uint32_t rootIndex{std::min(InLoop.GetSkeleton().RootJoint, world.JointCount - 1U)};
                std::printf("  visible root=(%.3f, %.3f, %.3f)\n",
                            static_cast<double>(world.Joints[rootIndex].Translation.X),
                            static_cast<double>(world.Joints[rootIndex].Translation.Y),
                            static_cast<double>(world.Joints[rootIndex].Translation.Z));
            }
            std::printf("  terrain start=%lld\n", static_cast<long long>(InLoop.GetInfiniteStart()));
            const Drive::Directive& directive{InLoop.GetDriveDirective()};
            const Drive::PlantSet& plants{InLoop.GetDrivePlants()};
            const Drive::StepResult& drive{InLoop.GetDrive()};
            std::printf("  directive active=%u anim0=%u weight0=%u contact=%u/%u release=%u/%u\n",
                        static_cast<unsigned int>(directive.ActiveCount),
                        directive.ActiveAnimId[0],
                        static_cast<unsigned int>(directive.ActiveWeightQ16[0]),
                        static_cast<unsigned int>(directive.ContactIndex[0]),
                        static_cast<unsigned int>(directive.ContactIndex[1]),
                        directive.ReleaseTick[0],
                        directive.ReleaseTick[1]);
            std::printf("  plant id=%u/%u clock=%u/%u rem=%.2f/%.2f deliv=%.2f/%.2f flags=0x%08X "
                        "imp=(%.3f,%.3f) brk=(%.3f,%.3f) grav=(%.3f,%.3f) sn0=(%.3f,%.3f,%.3f)\n",
                        plants.Limbs[0].PlantId,
                        plants.Limbs[1].PlantId,
                        static_cast<unsigned int>(plants.Limbs[0].LimbClock),
                        static_cast<unsigned int>(plants.Limbs[1].LimbClock),
                        static_cast<double>(drive.Drive.Limbs[0].Remaining) * Cbl::Kernel::Math::ImpulseQuantum,
                        static_cast<double>(drive.Drive.Limbs[1].Remaining) * Cbl::Kernel::Math::ImpulseQuantum,
                        static_cast<double>(drive.Drive.Limbs[0].Delivered) * Cbl::Kernel::Math::ImpulseQuantum,
                        static_cast<double>(drive.Drive.Limbs[1].Delivered) * Cbl::Kernel::Math::ImpulseQuantum,
                        drive.Drive.Limbs[0].Flags,
                        static_cast<double>(drive.Drive.TotalX),
                        static_cast<double>(drive.Drive.TotalY),
                        static_cast<double>(drive.Drive.BrakeX),
                        static_cast<double>(drive.Drive.BrakeY),
                        static_cast<double>(drive.Drive.GravityX),
                        static_cast<double>(drive.Drive.GravityY),
                        static_cast<double>(query.MotionSupports[0].Normal.X) / 32767.0,
                        static_cast<double>(query.MotionSupports[0].Normal.Y) / 32767.0,
                        static_cast<double>(query.MotionSupports[0].Normal.Z) / 32767.0);
            const Pcml::GroundContactSample& ground{InLoop.GetGroundContact()};
            for (int foot{0}; foot < 2; ++foot)
            {
                const Pcml::GroundLimbContact& limb{ground.Limbs[foot]};
                const Pcml::GroundProbeSample& heel{limb.Probes[0]};
                const Pcml::GroundProbeSample& ball{limb.Probes[1]};
                const Pcml::GroundProbeSample& toe{limb.Probes[2]};
                char heelGap[16]{};
                char ballGap[16]{};
                char toeGap[16]{};
                std::printf("  gcontact %s hit=%u planes=%u same=%u mixed=%u walk=%u climb=%u step=%.3f "
                            "n=(%.2f,%.2f,%.2f) heel=(%u,%d,%s) ball=(%u,%d,%s) toe=(%u,%d,%s)\n",
                            (foot == 0) ? "L" : "R",
                            static_cast<unsigned int>(limb.HitCount),
                            static_cast<unsigned int>(limb.PlaneCount),
                            static_cast<unsigned int>(limb.SamePlane),
                            static_cast<unsigned int>(limb.Mixed),
                            static_cast<unsigned int>(limb.Walkable),
                            static_cast<unsigned int>(limb.Climbable),
                            static_cast<double>(limb.StepRise),
                            static_cast<double>(limb.Normal.X),
                            static_cast<double>(limb.Normal.Y),
                            static_cast<double>(limb.Normal.Z),
                            static_cast<unsigned int>(heel.Hit),
                            static_cast<int>(heel.Plane),
                            ProbeGapText(heel, heelGap),
                            static_cast<unsigned int>(ball.Hit),
                            static_cast<int>(ball.Plane),
                            ProbeGapText(ball, ballGap),
                            static_cast<unsigned int>(toe.Hit),
                            static_cast<int>(toe.Plane),
                            ProbeGapText(toe, toeGap));
            }
            const Pcml::ContactGroundingResult& grounding{InLoop.GetContactGrounding()};
            std::printf("  grounding rebase=%+.3f bodyZ=%.3f support=%+.3f stand=%.3f reach=%.3f phase=%.3f step=%d\n",
                        static_cast<double>(grounding.RootRebase),
                        static_cast<double>(grounding.BodyZ),
                        static_cast<double>(grounding.SupportZ),
                        static_cast<double>(grounding.BodyZ - grounding.SupportZ),
                        static_cast<double>(grounding.Limbs[0].StanceReach),
                        static_cast<double>(InLoop.GetClipPhase()),
                        grounding.StepDirection);
            for (int foot{0}; foot < 2; ++foot)
            {
                const Pcml::ContactLimbResult& limb{grounding.Limbs[foot]};
                std::printf("  gnd %s set=%u contact=%u load=%u role=%s rej=0x%04X canA=%u canL=%u sw=%.2f otread=%d "
                            "ptread=%d "
                            "cgap=%+.3f corr=%.3f cw=%.2f "
                            "swing=%u ka=%u probe=%d probes=%u pp=%u stance=%.2f plant=%.2f "
                            "lock=%.2f suction=%u strd=%u lrel=%u "
                            "pred=%.2f gap=%+.3f auth=%+.3f clamp=%u tgt=%+.3f ank=%+.3f "
                            "plane=(%.2f,%.2f,%.2f) pz=%+.3f n=(%.2f,%.2f,%.2f) "
                            "anchor=(%.2f,%.2f,%.2f) sole=(%.2f,%.2f,%.2f) authSole=(%.2f,%.2f,%.2f) "
                            "pc=%+.3f desired=(%.3f,%.3f,%.3f) target=(%.3f,%.3f,%.3f) "
                            "soleoff=(%.3f,%.3f,%.3f) slipM/T/N=%.4f/%.4f/%.4f "
                            "lslipM/T/N=%.4f/%.4f/%.4f pitch=%.1f slew=%u/%.4f "
                            "limit=%.2f foot=(%.3f,%.3f,%.3f,%.3f)\n",
                            (foot == 0) ? "L" : "R",
                            static_cast<unsigned int>(limb.Anchored),
                            static_cast<unsigned int>(limb.Contact),
                            static_cast<unsigned int>(limb.Loaded),
                            Pcml::FootContactRoleName(static_cast<Pcml::FootContactRole>(limb.ContactRole)),
                            static_cast<unsigned int>(limb.RejectMask),
                            static_cast<unsigned int>(limb.CanAnchor),
                            static_cast<unsigned int>(limb.CanLoad),
                            static_cast<double>(limb.SupportWeight),
                            static_cast<int>(limb.ObservedTread),
                            static_cast<int>(limb.FootholdTread),
                            static_cast<double>(limb.ContactGapM),
                            static_cast<double>(limb.ContactCorridorM),
                            static_cast<double>(limb.ContactStrength),
                            static_cast<unsigned int>(limb.Swing),
                            static_cast<unsigned int>(limb.KneeAboveHip),
                            static_cast<int>(limb.Probe),
                            static_cast<unsigned int>(limb.ContactProbes),
                            static_cast<unsigned int>(limb.SupportProbes),
                            static_cast<double>(limb.StanceWeight),
                            static_cast<double>(limb.Blend),
                            static_cast<double>(limb.LockWeight),
                            static_cast<unsigned int>(limb.Suction),
                            static_cast<unsigned int>(limb.Straddled),
                            static_cast<unsigned int>(limb.LockReleaseReason),
                            static_cast<double>(limb.PredictWeight),
                            static_cast<double>(limb.Gap),
                            static_cast<double>(limb.AuthoredClearance),
                            static_cast<unsigned int>(limb.Clamped),
                            static_cast<double>(limb.TargetAnkle.Z),
                            static_cast<double>(limb.Ankle.Z),
                            static_cast<double>(limb.PlanePoint.X),
                            static_cast<double>(limb.PlanePoint.Y),
                            static_cast<double>(limb.PlanePoint.Z),
                            static_cast<double>(limb.PlaneHeight),
                            static_cast<double>(limb.Normal.X),
                            static_cast<double>(limb.Normal.Y),
                            static_cast<double>(limb.Normal.Z),
                            static_cast<double>(limb.Anchor.X),
                            static_cast<double>(limb.Anchor.Y),
                            static_cast<double>(limb.Anchor.Z),
                            static_cast<double>(limb.Sole.X),
                            static_cast<double>(limb.Sole.Y),
                            static_cast<double>(limb.Sole.Z),
                            static_cast<double>(limb.AuthoredSole.X),
                            static_cast<double>(limb.AuthoredSole.Y),
                            static_cast<double>(limb.AuthoredSole.Z),
                            static_cast<double>(limb.ProbeClearance),
                            static_cast<double>(limb.DesiredAnkle.X),
                            static_cast<double>(limb.DesiredAnkle.Y),
                            static_cast<double>(limb.DesiredAnkle.Z),
                            static_cast<double>(limb.TargetAnkle.X),
                            static_cast<double>(limb.TargetAnkle.Y),
                            static_cast<double>(limb.TargetAnkle.Z),
                            static_cast<double>(limb.SoleOffset.X),
                            static_cast<double>(limb.SoleOffset.Y),
                            static_cast<double>(limb.SoleOffset.Z),
                            static_cast<double>(limb.AnchorSlipM),
                            static_cast<double>(limb.AnchorSlipTangent),
                            static_cast<double>(limb.AnchorSlipNormal),
                            static_cast<double>(limb.LockSlipM),
                            static_cast<double>(limb.LockSlipTangent),
                            static_cast<double>(limb.LockSlipNormal),
                            static_cast<double>(limb.FootPitch * 57.2957795F),
                            static_cast<unsigned int>(limb.SlewLimited),
                            static_cast<double>(limb.SlewExcessM),
                            static_cast<double>(limb.SlewLimitMps),
                            static_cast<double>(limb.FootDraw.X),
                            static_cast<double>(limb.FootDraw.Y),
                            static_cast<double>(limb.FootDraw.Z),
                            static_cast<double>(limb.FootDraw.W));
            }
            const Pcml::ContactForceResult& force{InLoop.GetContactForce()};
            std::printf("  contact-force active=%u absorbed=%.2f tangent=%.2f input=%.2f "
                        "applied=(%.2f,%.2f) delta=(%.2f,%.2f)\n",
                        static_cast<unsigned int>(force.Active),
                        static_cast<double>(force.AbsorbedImpulse),
                        static_cast<double>(force.TangentImpulse),
                        static_cast<double>(force.InputImpulse),
                        static_cast<double>(force.AppliedX),
                        static_cast<double>(force.AppliedY),
                        static_cast<double>(force.DeltaX),
                        static_cast<double>(force.DeltaY));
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

    /** @brief Report the loaded drive authoring assets and their load warnings. */
    void ReportDriveAssets(const Pcml::PcmlLoop& InLoop, Log::Session& InLogger) noexcept
    {
        const Drive::Bank& bank{InLoop.GetDriveBank()};
        const char* directory{(gDriveAssetsDirectory != nullptr) ? gDriveAssetsDirectory : "(built-in)"};
        const double massKg{Cbl::Kernel::Math::DequantizeMass(bank.Character.Mass)};
        std::printf("profile: %s rows=%u media=%u mass=%.1f kg\n", directory, bank.RowCount, bank.MediaCount, massKg);
        std::printf("tuning: stop=%.3f m/s slip=%.3f m\n",
                    static_cast<double>(InLoop.GetStopSpeedMps()),
                    static_cast<double>(InLoop.GetSlipLimitMeters()));
        InLogger.Info("config",
                      "profile=%s rows=%u media=%u mass=%.1f kg stop=%.3f slip=%.3f",
                      directory,
                      bank.RowCount,
                      bank.MediaCount,
                      massKg,
                      static_cast<double>(InLoop.GetStopSpeedMps()),
                      static_cast<double>(InLoop.GetSlipLimitMeters()));
        for (const std::string& warning : InLoop.GetDriveWarnings())
        {
            InLogger.Warn("drive_load", "%s", warning.c_str());
            std::printf("drive-warning: %s\n", warning.c_str());
        }
    }

    /** @brief Draw the committed directive and the per-limb plant readout. */
    void DrawDriveReadout(const Pcml::PcmlLoop& InLoop) noexcept
    {
        ImGui::Separator();
        if (!InLoop.HasKernel())
        {
            ImGui::TextUnformatted("drive  reference body (no kernel plants)");
            return;
        }
        const Drive::Directive& directive{InLoop.GetDriveDirective()};
        const Drive::PlantSet& plants{InLoop.GetDrivePlants()};
        const Coupling::MotionQuery& query{InLoop.GetQuery()};
        ImGui::Text("directive  active %u  anim %u  weight %u  cadence %s",
                    static_cast<unsigned int>(directive.ActiveCount),
                    directive.ActiveAnimId[0],
                    static_cast<unsigned int>(directive.ActiveWeightQ16[0]),
                    (InLoop.GetObservability().CadenceClamped != 0U) ? "clamped" : "ok");
        const bool kernelOnly{InLoop.GetConfig().KernelOnly != 0U};
        const std::uint32_t limbCount{kernelOnly ? 2U : std::min<std::uint32_t>(query.LimbCount, 2U)};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            const Drive::PlantState& plant{plants.Limbs[limb]};
            if (plant.PlantId == 0U)
            {
                ImGui::Text("  limb %u  swing", limb);
                continue;
            }
            if (kernelOnly)
            {
                const auto magnitude = [](std::int32_t x, std::int32_t y, std::int32_t z)
                {
                    return std::sqrt(static_cast<double>(x) * x + static_cast<double>(y) * y +
                                     static_cast<double>(z) * z);
                };
                ImGui::Text("  limb %u  plant %u  clock %u  rem %.2f Ns  deliv %.2f Ns",
                            limb,
                            static_cast<unsigned int>(plant.PlantId),
                            static_cast<unsigned int>(plant.LimbClock),
                            magnitude(plant.RemainingX, plant.RemainingY, plant.RemainingZ) *
                                Cbl::Kernel::Math::ImpulseQuantum,
                            magnitude(plant.DeliveredX, plant.DeliveredY, plant.DeliveredZ) *
                                Cbl::Kernel::Math::ImpulseQuantum);
                ImGui::Text("            load %.0f N  contact %u  flags 0x%04X  slip %.3f m",
                            static_cast<double>(InLoop.GetKernelNormalForce(static_cast<int>(limb))),
                            static_cast<unsigned int>(plant.ContactIndex),
                            static_cast<unsigned int>(plant.Flags),
                            static_cast<double>(InLoop.GetFootSlip(static_cast<int>(limb))));
                continue;
            }
            const Coupling::MotionLimb& data{query.Limbs[limb]};
            ImGui::Text("  limb %u  plant %u  clock %u  rem %.2f Ns  deliv %.2f Ns",
                        limb,
                        static_cast<unsigned int>(data.PlantId),
                        static_cast<unsigned int>(data.LimbClock),
                        static_cast<double>(data.RemainingImpulse) * Cbl::Kernel::Math::ImpulseQuantum,
                        static_cast<double>(data.DeliveredImpulse) * Cbl::Kernel::Math::ImpulseQuantum);
            ImGui::Text("            load %.0f N  traction %.2f Ns  slip %.3f m  trans %.2f  flags 0x%04X",
                        static_cast<double>(data.NormalLoad) / 1024.0,
                        static_cast<double>(data.Traction) * Cbl::Kernel::Math::ImpulseQuantum,
                        static_cast<double>(data.Slip) / 4096.0,
                        static_cast<double>(data.Transmission) / 32767.0,
                        static_cast<unsigned int>(data.Flags));
        }
    }

    /**
     * @brief Hand the loop the contact windows of the clip the showcase plays.
     *
     * The windows are the host's own detection of the played clip, using the Studio analysis rule
     * and settings. The drive then opens each plant on the frame the foot really lands.
     * The baked plantedness curve is copied with the windows for the continuous grounding weights.
     */
    void SyncClipContacts(Pcml::PcmlLoop& InOutLoop,
                          Cbl::Demo::PcmfLab::UalPreview& InPreview,
                          std::int32_t InPrimitive) noexcept
    {
        Pcml::ClipContactSet set{};
        if (InPrimitive >= 0)
        {
            const std::int32_t clip{InPreview.GetShowcaseClip(static_cast<std::uint32_t>(InPrimitive))};
            const float previousSpeed{InOutLoop.GetPrimitiveInfo(static_cast<std::uint32_t>(InPrimitive)).SpeedAnchor};
            (void)InPreview.EnsureClipContacts(clip);
            InOutLoop.SetPrimitiveInfo(static_cast<std::uint32_t>(InPrimitive),
                                       InPreview.GetShowcaseInfo(static_cast<std::uint32_t>(InPrimitive)));
            const float measuredSpeed{InPreview.GetShowcaseInfo(static_cast<std::uint32_t>(InPrimitive)).SpeedAnchor};
            if ((previousSpeed <= 0.0F) && (measuredSpeed > 0.0F))
            {
                // The first analysis of a clip arrives after the loop seeded its body from an
                // empty primitive table. Seed that entry motion now, once per clip.
                InOutLoop.ReseedEntryVelocity();
            }
            set.DurationS = InPreview.GetClipDuration(clip);
            set.Loop =
                Pcml::IsLoopClipName(InPreview.GetShowcaseInfo(static_cast<std::uint32_t>(InPrimitive)).SourceClip);
            set.StanceReachM = InPreview.GetClipStanceReach(clip);
            for (std::uint32_t limb{0U}; limb < 2U; ++limb)
            {
                const std::vector<Pcml::ClipContact>& windows{InPreview.GetClipContacts(clip, limb)};
                const std::size_t count{std::min<std::size_t>(windows.size(), Pcml::MaxClipContacts)};
                set.Count[limb] = static_cast<std::uint8_t>(count);
                for (std::size_t index{0U}; index < count; ++index)
                {
                    set.Windows[limb][index] = windows[index];
                }
                set.FootLiftM[limb] = InPreview.GetClipFootLift(clip, limb);
                const std::array<float, Pcml::ClipPlantWeightSamples>& curve{InPreview.GetClipPlantWeight(clip, limb)};
                for (std::uint32_t sample{0U}; sample < Pcml::ClipPlantWeightSamples; ++sample)
                {
                    set.PlantWeight[limb][sample] = curve[sample];
                }
                set.HasPlantWeight[limb] = InPreview.HasClipPlantWeight(clip, limb);
            }
        }
        InOutLoop.SetClipContacts(set);
    }

    /**
     * @brief Hand the loop the asset's own pose for the pure-physics showcase.
     *
     * The showcase plays one clip directly at its authored rate, including the clip's own pelvis
     * translation, so the visible feet land where the clip authors them. The PCMF solve still fills
     * the query and report, but the visible pose, the contact probes, and the skin follow the asset.
     *
     * Clip time runs from the tick the primitive was selected, not from the layer start. A one-shot
     * that reaches its duration holds the last frame; the loop closes its plants and brings the
     * body to rest on the same tick.
     *
     * @param InOutPhase Optional out-parameter: the applied clip phase, or a negative value when no
     *                   clip pose was applied.
     * @param OutRawPose Optional out-parameter: the authored pose before phase 2 corrects it.
     * @param OutLoop Optional out-parameter: one when the applied clip loops.
     */
    [[nodiscard]] bool SampleAssetPoseAtPhase(Pcml::PcmlLoop& InOutLoop,
                                              Cbl::Demo::PcmfLab::UalPreview& InPreview,
                                              float InPhase,
                                              Pcmf::Pose& OutPose) noexcept
    {
        const std::int32_t primitive{InOutLoop.GetForcedPrimitive()};
        if (primitive < 0)
        {
            return false;
        }
        const std::int32_t clip{InPreview.GetShowcaseClip(static_cast<std::uint32_t>(primitive))};
        const float duration{InPreview.GetClipDuration(clip)};
        if (!(duration > 0.0F))
        {
            return false;
        }
        Pcmf::Pose rawPose{};
        Pcmf::Vector3 rootOffset{};
        if (!InPreview.SampleClipPose(clip, InPhase, rawPose, &rootOffset))
        {
            return false;
        }
        rawPose.Joints[0].Translation =
            Pcmf::Vector3{rootOffset.X, rootOffset.Y, rootOffset.Z + InPreview.GetSolePlaneHeight()};
        OutPose = rawPose;
        return true;
    }

    void ApplyRawAssetPose(Pcml::PcmlLoop& InOutLoop,
                           Cbl::Demo::PcmfLab::UalPreview& InPreview,
                           bool InEnabled,
                           float* InOutPhase = nullptr,
                           Pcmf::Pose* OutRawPose = nullptr,
                           bool* OutLoop = nullptr) noexcept
    {
        if (InOutPhase != nullptr)
        {
            *InOutPhase = -1.0F;
        }
        if (OutLoop != nullptr)
        {
            *OutLoop = false;
        }
        if (OutRawPose != nullptr)
        {
            *OutRawPose = Pcmf::Pose{};
        }
        if (!InEnabled)
        {
            InOutLoop.SetClipContacts(Pcml::ClipContactSet{});
            return;
        }
        const std::int32_t primitive{InOutLoop.GetForcedPrimitive()};
        SyncClipContacts(InOutLoop, InPreview, primitive);
        if (primitive < 0)
        {
            return;
        }
        const Pcmf::FieldPrimitiveInfo info{InPreview.GetShowcaseInfo(static_cast<std::uint32_t>(primitive))};
        const std::int32_t clip{InPreview.GetShowcaseClip(static_cast<std::uint32_t>(primitive))};
        const float duration{InPreview.GetClipDuration(clip)};
        if (!(duration > 0.0F))
        {
            return;
        }
        if (OutLoop != nullptr)
        {
            *OutLoop = Pcml::IsLoopClipName(info.SourceClip);
        }
        // The loop owns the clip phase: it advances at the natural rate until a tread is
        // measured, then at speed / (2 * tread). Sampling from the tick count would ignore
        // that and desync the pose from the contact program.
        const double phase{static_cast<double>(InOutLoop.GetClipPhase())};
        if (InOutPhase != nullptr)
        {
            *InOutPhase = static_cast<float>(phase);
        }
        Pcmf::Pose rawPose{};
        if (SampleAssetPoseAtPhase(InOutLoop, InPreview, static_cast<float>(phase), rawPose))
        {
            if (OutRawPose != nullptr)
            {
                *OutRawPose = rawPose;
            }
            InOutLoop.SetPoseOverride(rawPose);
        }
    }

    [[nodiscard]] int RunHeadless(const VisualOptions& InOptions, Log::Session& InLogger) noexcept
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
            if (gActiveLayer == Cbl::Demo::ShowcaseLayer::Physics)
            {
                initialized = ualPreview->InitializeClips(
                    DefaultUalModelPath(), DefaultUalSupplementPath(), DefaultUalExpandedPath());
                if (initialized)
                {
                    initialized = loop.InitializeKernelOnly(MakeConfig(InOptions,
                                                                       ualPreview->GetPelvisHeight(),
                                                                       ualPreview->GetFootHeight(),
                                                                       ualPreview->GetMeshSoleOffset(0U),
                                                                       ualPreview->GetMeshSoleOffset(1U)),
                                                            ualPreview->GetSkeleton(),
                                                            ualPreview->GetShowcaseInfos());
                    // The host derives the contact windows and the ground velocity in memory with
                    // the same analysis the Studio runs; no Studio export is read. The loop loads
                    // the project analysis settings, so detect only after it is initialized.
                    if (initialized)
                    {
                        // Detection is lazy: the first selected clip is analyzed before its
                        // first tick, and every later selection reuses the cached result.
                        ualPreview->SetContactSettings(MakeContactSettings(loop.GetAnalysisSettings()));
                    }
                    if (initialized && (InOptions.ClipAnalysisDumpPath != nullptr))
                    {
                        (void)WriteClipAnalysisDump(
                            *ualPreview, loop.GetAnalysisSettings(), InOptions.ClipAnalysisDumpPath);
                    }
                }
            }
            else
            {
                initialized = ualPreview->InitializeField(
                    DefaultUalModelPath(), DefaultUalSupplementPath(), DefaultUalExpandedPath());
                if (initialized)
                {
                    initialized = loop.Initialize(MakeConfig(InOptions,
                                                             ualPreview->GetPelvisHeight(),
                                                             ualPreview->GetFootHeight(),
                                                             ualPreview->GetMeshSoleOffset(0U),
                                                             ualPreview->GetMeshSoleOffset(1U)),
                                                  ualPreview->GetSkeleton(),
                                                  ualPreview->TakeField());
                    (void)ualPreview->DetectClipContacts(MakeContactSettings(loop.GetAnalysisSettings()));
                }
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
        if ((InOptions.ClipAnalysisDumpPath != nullptr) &&
            ((gActiveLayer != Cbl::Demo::ShowcaseLayer::Physics) || !InOptions.UalField))
        {
            std::fprintf(stderr, "--dump-clip-analysis needs --mode physics with the UAL field\n");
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
                        loop.GetPrimitiveCount());
            if (InOptions.DumpClipMotion)
            {
                for (std::uint32_t index{0U}; index < ualPreview->GetShowcaseCount(); ++index)
                {
                    const Pcmf::FieldPrimitiveInfo& info{ualPreview->GetShowcaseInfo(index)};
                    std::printf("clip-motion primitive=%u clip=%s speed=%.3f vel=(%.3f,%.3f) "
                                "refValid=%u ref=(%.3f,%.3f) direction=%u regime=%u\n",
                                static_cast<unsigned int>(index),
                                info.SourceClip,
                                static_cast<double>(info.SpeedAnchor),
                                static_cast<double>(info.VelocityX),
                                static_cast<double>(info.VelocityY),
                                static_cast<unsigned int>(info.ReferenceValid),
                                static_cast<double>(info.ReferenceVelocityX),
                                static_cast<double>(info.ReferenceVelocityY),
                                static_cast<unsigned int>(info.DirectionId),
                                static_cast<unsigned int>(info.RegimeId));
                }
            }
            InLogger.Info("assets",
                          "model=%s supplement=%s expanded=%s joints=%u limbs=%u pelvis=%.3f foot=%.3f primitives=%u",
                          DefaultUalModelPath(),
                          DefaultUalSupplementPath(),
                          DefaultUalExpandedPath(),
                          skeleton.JointCount,
                          skeleton.LimbCount,
                          static_cast<double>(ualPreview->GetPelvisHeight()),
                          static_cast<double>(ualPreview->GetFootHeight()),
                          loop.GetPrimitiveCount());
        }
        else
        {
            InLogger.Info("assets",
                          "reference skeleton root=%u joints=%u primitives=%u",
                          loop.GetSkeleton().RootJoint,
                          loop.GetSkeleton().JointCount,
                          loop.GetPrimitiveCount());
        }

        loop.SetAutoDrivePreset(InOptions.AutoDrivePreset);
        ReportDriveAssets(loop, InLogger);
        float worstAlignment{0.0F};
        std::uint32_t worstJoint{0U};
        const std::uint32_t frames{(InOptions.FrameLimit > 0) ? static_cast<std::uint32_t>(InOptions.FrameLimit)
                                                              : static_cast<std::uint32_t>(DefaultHeadlessFrames)};
        const bool physicsUal{(gActiveLayer == Cbl::Demo::ShowcaseLayer::Physics) && InOptions.UalField};
        // The pose player reports the clip phase it applied; the first and last values prove the
        // forced clip advanced from its first frame and reached its hold frame.
        float firstClipPhase{-1.0F};
        float lastClipPhase{-1.0F};
        // Contact audit: the acceptance metrics of the foot correction. They are reported even
        // without --trace so a CTest probe can gate the three artifacts numerically.
        float auditWorstClearance{0.0F};
        float auditBodyStep{0.0F};
        // A folded leg is a target the IK cannot reach: the ankle stays near the hip while the
        // target is on the ground. The jog screenshot exposed this; gate it so a pose cannot
        // pass on travel and contact counts alone.
        std::uint32_t auditClamped{0U};
        float auditWorstTargetGap{0.0F};
        // Smoothness diagnostics: the body step ratio inside the gait, and the largest one-tick
        // change of the pose-only lock weight, target ankle, and target foot. They are diagnostic;
        // the target-to-ankle gap below is a gate, because a held gap is a folded leg.
        float auditTickDxMin{1.0e30F};
        float auditTickDxMax{0.0F};
        float auditLockSnap{0.0F};
        float auditTargetStep{0.0F};
        float auditFootRotStep{0.0F};
        float auditPrevLock[2]{0.0F, 0.0F};
        std::uint8_t auditPrevLockValid[2]{0U, 0U};
        Pcmf::Vector3 auditPrevTarget[2]{};
        std::uint8_t auditPrevTargetValid[2]{0U, 0U};
        Pcmf::Quaternion auditPrevFoot[2]{};
        std::uint8_t auditPrevFootValid[2]{0U, 0U};
        float auditPrevBodyZ{loop.GetBodyPosition().Z};
        std::uint32_t auditHoverTicks{0U};
        std::uint32_t auditStuckTicks{0U};
        std::uint32_t auditStanceTicks{0U};
        // Diagnostic floors of the foot correction: the largest drawn-sole clearance over its
        // support plane during a stance window (the floating distance), and the largest vertical
        // step of the drawn sole between two stance ticks (the pop). Both are reported so a
        // regression shows a number even when the verdict still passes.
        float auditStanceLift{0.0F};
        float auditSoleStep{0.0F};
        float auditSoleStepAll{0.0F};
        // Largest forward ankle reach ahead of the body. A flat walk's authored stride is the
        // clip's own reach; a landing descent or a reach clamp that pulls the swing boot back
        // shows up here even while every contact metric still passes.
        float auditStride{0.0F};
        // Largest clearance of a boot the clip schedules as stance to the surface actually below
        // it. `lift` measures against the planned plane, so a boot hoisted onto the wrong tread
        // reports zero; this is the terrain fact and is direction free.
        float auditStanceBootFloat{0.0F};
        std::uint32_t auditBootFloatRun{0U};
        std::uint32_t auditBootFloatWorstRun{0U};
        // Ticks from the clip's stance start until the boot column actually reaches its surface.
        // This is the visible post-animation hover: the foot should probe the ground during the
        // swing, so a stance that opens in the air for many ticks is the regression.
        std::uint32_t auditLandingLatencyMax{0U};
        std::uint32_t auditLandingLatencyFrame{0U};
        int auditLandingLatencyFoot{-1};
        std::uint32_t auditStanceStartFrame[2]{0U, 0U};
        std::uint32_t auditStanceLatencyDone[2]{0U, 0U};
        std::uint8_t auditStancePrev[2]{0U, 0U};
        // Largest distance between a boot the pose lock claims and its world anchor. A boot that
        // re-anchors every tick keeps the lock but is being dragged; this is the sliding plant.
        float auditLockSlip{0.0F};
        float auditFootPenetration{0.0F};
        float auditFootPenetrationStance{0.0F};
        float auditFootPenetrationSwing{0.0F};
        float auditFootBoxPenetration{0.0F};
        float auditFootBoxStance{0.0F};
        float auditFootBoxSwing{0.0F};
        Pcmf::Vector3 auditPrevSole[2]{};
        std::uint8_t auditPrevSoleValid[2]{0U, 0U};
        std::uint8_t auditPrevSupport[2]{0U, 0U};
        Pcmf::Vector3 auditPrevSoleAll[2]{};
        std::uint8_t auditPrevSoleAllValid[2]{0U, 0U};
        // A stance knee is the joint the foot anchor and the leg solve must agree on. A snap in
        // the knee plane (a degenerate pole near full extension) moves the knee a hand's width
        // even when the sole stays on its plane, so measure it next to the sole step.
        float auditKneeStep{0.0F};
        Pcmf::Vector3 auditPrevKnee[2]{};
        std::uint8_t auditPrevKneeValid[2]{0U, 0U};
        // The knee must stay on the authored side of the leg. A plane that drifts around the
        // hip-ankle axis keeps the sole on its plane and the knee step small, so the step gate
        // alone cannot see a knee that gradually folds backwards over a stance.
        float auditKneeSideError{0.0F};
        std::uint32_t auditKneeSwaps{0U};
        // A knee above the hip is not a valid walk pose, even when the sole is planted and
        // the knee-side check passes: it is the visible fold this audit exists to catch.
        std::uint32_t auditKneeAbove{0U};
        // Arbiter acceptance counters. A swing blocker must never hold an anchor or a load, a
        // support role must have real contact, and a preload must stay inside the foothold
        // corridor. The Stage 3 load gate reads the previous tick's decision, so a role change may
        // keep one tick of the old load; the counter requires the decision to be non-loadable for
        // two consecutive ticks before counting a load-without-support.
        std::uint32_t auditSwingAnchored{0U};
        std::uint32_t auditSupportNoContact{0U};
        std::uint32_t auditLoadWithoutSupport{0U};
        std::uint32_t auditPreloadOutside{0U};
        std::uint32_t auditSupportGap{0U};
        std::uint32_t auditSingleProbeSupport{0U};
        std::uint8_t auditPrevCanLoad[2]{0U, 0U};
        float auditPrevStanceWeight[2]{0.0F, 0.0F};
        // A body that advances without changing height is sliding up a slope, not climbing it.
        // The body-step gate only sees the largest change, so a long plateau (a whole stance
        // pinned to one anchor) passes it. Count the longest stall separately.
        std::uint32_t auditBodyStall{0U};
        std::uint32_t auditBodyStallRun{0U};
        Pcmf::Vector3 auditPrevBody{};
        std::uint8_t auditPrevBodyValid{0U};
        // The host enters the clip on its own first frame and the body settles onto the terrain
        // over the first ticks. Measuring from zero would report that entry as a gait artifact.
        constexpr std::uint32_t AuditSettleFrames{20U};
        const Pcmf::Vector3 auditStartPosition{loop.GetBodyPosition()};
        bool auditFirst{true};
        for (std::uint32_t frame{0U}; frame < frames; ++frame)
        {
            const Pcml::PcmlInput input{(gActiveLayer == Cbl::Demo::ShowcaseLayer::Animation)
                                            ? AnimationHeadlessInput(frame, frames)
                                            : HeadlessInput(frame, frames)};
            gLastInput = input;
            float clipPhase{-1.0F};
            ApplyRawAssetPose(loop, *ualPreview, physicsUal, &clipPhase);
            if (clipPhase >= 0.0F)
            {
                if (firstClipPhase < 0.0F)
                {
                    firstClipPhase = clipPhase;
                }
                lastClipPhase = clipPhase;
            }
            loop.SetInput(input);
            if ((InOptions.SwitchPrimitive >= 0) && (frame == InOptions.SwitchFrame))
            {
                loop.SetForcedPrimitive(InOptions.SwitchPrimitive);
            }
            loop.Tick();
            loop.SetInfiniteWindow(loop.GetBodyPosition().X);
            {
                const Pcml::ContactGroundingResult& audited{loop.GetContactGrounding()};
                const Pcmf::Vector3 body{loop.GetBodyPosition()};
                const float bodyZ{body.Z};
                auditBodyStep = auditFirst ? 0.0F : std::max(auditBodyStep, std::fabs(bodyZ - auditPrevBodyZ));
                auditPrevBodyZ = bodyZ;
                if ((auditPrevBodyValid != 0U) && (frame >= AuditSettleFrames))
                {
                    const float dx{body.X - auditPrevBody.X};
                    const float dy{body.Y - auditPrevBody.Y};
                    const float tickDistance{std::sqrt((dx * dx) + (dy * dy))};
                    const bool moving{std::sqrt((dx * dx) + (dy * dy)) > 0.001F};
                    if (tickDistance > 1.0e-4F)
                    {
                        auditTickDxMin = std::min(auditTickDxMin, tickDistance);
                        auditTickDxMax = std::max(auditTickDxMax, tickDistance);
                    }
                    if (moving && (std::fabs(bodyZ - auditPrevBody.Z) < 0.0005F))
                    {
                        ++auditBodyStallRun;
                        auditBodyStall = std::max(auditBodyStall, auditBodyStallRun);
                    }
                    else
                    {
                        auditBodyStallRun = 0U;
                    }
                }
                auditPrevBody = body;
                auditPrevBodyValid = 1U;
                auditFirst = false;
                if (frame >= AuditSettleFrames)
                {
                    const Pcmf::WorldPose& auditWorld{loop.GetWorldPose()};
                    const Pcmf::Skeleton& auditSkeleton{loop.GetSkeleton()};
                    for (int foot{0}; foot < 2; ++foot)
                    {
                        const Pcmf::LimbChain& strideChain{auditSkeleton.Limbs[static_cast<std::uint32_t>(foot)]};
                        if (strideChain.AnkleJoint < auditWorld.JointCount)
                        {
                            auditStride =
                                std::max(auditStride, auditWorld.Joints[strideChain.AnkleJoint].Translation.X - body.X);
                        }
                        const Pcml::ContactLimbResult& limb{audited.Limbs[foot]};
                        const PcmfLab::GroundLimbContact& auditedBoot{
                            loop.GetGroundContact().Limbs[static_cast<std::uint32_t>(foot)]};
                        if ((limb.StanceWeight > 0.5F) && (limb.LockWeight > 0.9F))
                        {
                            auditLockSlip = std::max(auditLockSlip, limb.AnchorSlipM);
                        }
                        const bool stanceNow{limb.StanceWeight > 0.5F};
                        const bool bootOnSurface{auditedBoot.BootHit != 0U && auditedBoot.BootGap <= 0.05F};
                        if (stanceNow && (auditStancePrev[foot] == 0U))
                        {
                            auditStanceStartFrame[foot] = frame;
                            auditStanceLatencyDone[foot] = bootOnSurface ? 1U : 0U;
                        }
                        if (stanceNow && (auditStanceLatencyDone[foot] == 0U) && bootOnSurface)
                        {
                            const std::uint32_t latency{frame - auditStanceStartFrame[foot]};
                            if (latency > auditLandingLatencyMax)
                            {
                                auditLandingLatencyMax = latency;
                                auditLandingLatencyFrame = frame;
                                auditLandingLatencyFoot = foot;
                            }
                            auditStanceLatencyDone[foot] = 1U;
                        }
                        auditStancePrev[foot] = stanceNow ? 1U : 0U;
                        if ((limb.StanceWeight > 0.5F) && (auditedBoot.BootHit != 0U))
                        {
                            auditStanceBootFloat = std::max(auditStanceBootFloat, auditedBoot.BootGap);
                            if (auditedBoot.BootGap > 0.25F)
                            {
                                ++auditBootFloatRun;
                                auditBootFloatWorstRun = std::max(auditBootFloatWorstRun, auditBootFloatRun);
                            }
                            else
                            {
                                auditBootFloatRun = 0U;
                            }
                        }
                        else
                        {
                            auditBootFloatRun = 0U;
                        }
                        if (auditPrevLockValid[foot] != 0U)
                        {
                            auditLockSnap = std::max(auditLockSnap, std::fabs(limb.LockWeight - auditPrevLock[foot]));
                        }
                        auditPrevLock[foot] = limb.LockWeight;
                        auditPrevLockValid[foot] = 1U;
                        if (auditPrevTargetValid[foot] != 0U)
                        {
                            auditTargetStep = std::max(
                                auditTargetStep, Pcmf::Length(Pcmf::Subtract(limb.TargetAnkle, auditPrevTarget[foot])));
                        }
                        auditPrevTarget[foot] = limb.TargetAnkle;
                        auditPrevTargetValid[foot] = 1U;
                        if (auditPrevFootValid[foot] != 0U)
                        {
                            const float dot{
                                Pcmf::Dot(
                                    Pcmf::Vector3{auditPrevFoot[foot].X, auditPrevFoot[foot].Y, auditPrevFoot[foot].Z},
                                    Pcmf::Vector3{limb.Foot.X, limb.Foot.Y, limb.Foot.Z}) +
                                (auditPrevFoot[foot].W * limb.Foot.W)};
                            auditFootRotStep =
                                std::max(auditFootRotStep, 2.0F * std::acos(std::clamp(std::fabs(dot), 0.0F, 1.0F)));
                        }
                        auditPrevFoot[foot] = limb.Foot;
                        auditPrevFootValid[foot] = 1U;
                        const Pcml::FootContactRole role{static_cast<Pcml::FootContactRole>(limb.ContactRole)};
                        if ((role == Pcml::FootContactRole::SwingBlocker) && (limb.Anchored != 0U))
                        {
                            ++auditSwingAnchored;
                        }
                        if ((role == Pcml::FootContactRole::Support) && (limb.ContactStrength <= 0.0F))
                        {
                            ++auditSupportNoContact;
                        }
                        if ((role == Pcml::FootContactRole::Support) && (limb.ContactProbes < 2U) &&
                            (limb.BootConfirmed == 0U) && (limb.ContactStrength < 0.5F))
                        {
                            ++auditSingleProbeSupport;
                        }
                        if ((role == Pcml::FootContactRole::Preload) &&
                            (limb.ContactCorridorM > limb.SupportToleranceM))
                        {
                            ++auditPreloadOutside;
                        }
                        // The first tick of a new stance is bootstrapped from the clip intent
                        // because the contact decision is one tick old; it is not a load without
                        // support. A persistent load while the arbiter refuses support is.
                        const bool stanceStart{(auditPrevStanceWeight[foot] < 0.5F) && (limb.StanceWeight >= 0.5F)};
                        if (!stanceStart && (loop.GetKernelNormalForce(foot) > 1.0F) && (limb.CanLoad == 0U) &&
                            (auditPrevCanLoad[foot] == 0U))
                        {
                            ++auditLoadWithoutSupport;
                        }
                        if ((limb.StanceWeight > 0.5F) && (limb.CanLoad == 0U))
                        {
                            ++auditSupportGap;
                        }
                        auditPrevCanLoad[foot] = limb.CanLoad;
                        auditPrevStanceWeight[foot] = limb.StanceWeight;
                        auditWorstClearance = std::min(auditWorstClearance, limb.ProbeClearance);
                        if (limb.Clamped != 0U)
                        {
                            ++auditClamped;
                        }
                        auditWorstTargetGap =
                            std::max(auditWorstTargetGap, Pcmf::Length(Pcmf::Subtract(limb.TargetAnkle, limb.Ankle)));
                        auditFootPenetration = std::max(auditFootPenetration, limb.FootPenetrationM);
                        auditFootBoxPenetration = std::max(auditFootBoxPenetration, limb.FootBoxPenetrationM);
                        if (limb.StanceWeight > 0.5F)
                        {
                            auditFootBoxStance = std::max(auditFootBoxStance, limb.FootBoxPenetrationM);
                        }
                        else
                        {
                            auditFootBoxSwing = std::max(auditFootBoxSwing, limb.FootBoxPenetrationM);
                        }
                        if (limb.StanceWeight > 0.5F)
                        {
                            auditFootPenetrationStance = std::max(auditFootPenetrationStance, limb.FootPenetrationM);
                        }
                        else
                        {
                            auditFootPenetrationSwing = std::max(auditFootPenetrationSwing, limb.FootPenetrationM);
                        }
                        if (auditPrevSoleAllValid[foot] != 0U)
                        {
                            auditSoleStepAll = std::max(
                                auditSoleStepAll, Pcmf::Length(Pcmf::Subtract(limb.Sole, auditPrevSoleAll[foot])));
                        }
                        auditPrevSoleAll[foot] = limb.Sole;
                        auditPrevSoleAllValid[foot] = 1U;
                        if (limb.KneeAboveHip != 0U)
                        {
                            ++auditKneeAbove;
                        }
                        if ((limb.StanceWeight > 0.5F) && (limb.Blend < 0.5F))
                        {
                            ++auditHoverTicks;
                        }
                        if ((limb.StanceWeight < 0.2F) && (limb.Blend > 0.5F))
                        {
                            ++auditStuckTicks;
                        }
                        if (limb.StanceWeight > 0.5F)
                        {
                            ++auditStanceTicks;
                            // The lift is the floating distance of a boot the correction has
                            // actually anchored. The plant weight is the contact; the lock weight
                            // is the world anchor, and a released anchor is expected to follow the
                            // authored pose instead of hovering on the support plane.
                            if (limb.LockWeight > 0.9F)
                            {
                                auditStanceLift = std::max(auditStanceLift, limb.Gap);
                                auditKneeSideError = std::max(auditKneeSideError, limb.KneeSideError);
                                auditKneeSwaps += (limb.KneeSwapped != 0U) ? 1U : 0U;
                            }
                            const bool supported{
                                (limb.ContactRole == static_cast<std::uint8_t>(Pcml::FootContactRole::Support)) ||
                                (limb.ContactRole == static_cast<std::uint8_t>(Pcml::FootContactRole::Release))};
                            if ((auditPrevSoleValid[foot] != 0U) && supported && auditPrevSupport[foot])
                            {
                                auditSoleStep = std::max(auditSoleStep, std::fabs(limb.Sole.Z - auditPrevSole[foot].Z));
                            }
                            auditPrevSole[foot] = limb.Sole;
                            auditPrevSoleValid[foot] = 1U;
                            auditPrevSupport[foot] = supported;
                            const Pcmf::LimbChain& chain{auditSkeleton.Limbs[static_cast<std::uint32_t>(foot)]};
                            if (chain.KneeJoint < auditWorld.JointCount)
                            {
                                const Pcmf::Vector3 knee{auditWorld.Joints[chain.KneeJoint].Translation};
                                if (auditPrevKneeValid[foot] != 0U)
                                {
                                    const float kneeStep{Pcmf::Length(Pcmf::Subtract(knee, auditPrevKnee[foot]))};
                                    auditKneeStep = std::max(auditKneeStep, kneeStep);
                                }
                                auditPrevKnee[foot] = knee;
                                auditPrevKneeValid[foot] = 1U;
                            }
                        }
                        else
                        {
                            auditPrevSoleValid[foot] = 0U;
                            auditPrevSupport[foot] = 0U;
                            auditPrevKneeValid[foot] = 0U;
                        }
                    }
                }
            }
            UpdateMotionFieldState(loop);
            if (!loop.IsHealthy())
            {
                InLogger.Error("tick", "tick %u failed: %s", frame, loop.GetLastError());
                std::fprintf(stderr, "pcml: tick %u failed: %s\n", frame, loop.GetLastError());
                (void)FinishLogging(InLogger, FailureSummary("tick failed"), InOptions.LogSelfTest);
                return 1;
            }
            LogInputSnapshot(InLogger, frame, input);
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
                            if (!ualPreview->GetJointWorldPosition(debugJoint, root, loop.GetBodyYaw(), actual))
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
        const std::uint32_t contacts{DriveContactCount(loop)};
        // The forced primitive names the animation the layer ran; -1 means a blended field.
        const std::int32_t forcedPrimitive{loop.GetForcedPrimitive()};
        const char* forcedName{"-"};
        const char* forcedClip{"-"};
        if ((forcedPrimitive >= 0) && (static_cast<std::uint32_t>(forcedPrimitive) < loop.GetPrimitiveCount()))
        {
            const Pcmf::FieldPrimitiveInfo info{loop.GetPrimitiveInfo(static_cast<std::uint32_t>(forcedPrimitive))};
            forcedName = (info.Name[0] != '\0') ? info.Name : "-";
            forcedClip = (info.SourceClip[0] != '\0') ? info.SourceClip : "-";
        }
        if (physicsUal && (firstClipPhase >= 0.0F) && (forcedPrimitive >= 0))
        {
            const std::int32_t clip{ualPreview->GetShowcaseClip(static_cast<std::uint32_t>(forcedPrimitive))};
            std::printf("pcml-clip primitive=%d clip=%s duration=%.4f start_tick=%llu first_phase=%.4f "
                        "last_phase=%.4f hold_tick=%llu speed=%.3f\n",
                        forcedPrimitive,
                        forcedClip,
                        static_cast<double>(ualPreview->GetClipDuration(clip)),
                        static_cast<unsigned long long>(loop.GetPrimitiveStartTick()),
                        static_cast<double>(firstClipPhase),
                        static_cast<double>(lastClipPhase),
                        static_cast<unsigned long long>(loop.GetPrimitiveHoldTick()),
                        static_cast<double>(loop.GetSpeed()));
        }
        {
            // Acceptance thresholds of the foot correction. A probe gates on the verdict instead
            // of parsing the numbers: penetration is the strict contract, and hover, stuck, lift,
            // and sole step are bounded so a visible artifact fails the run rather than hiding in
            // the average. The sole-step and knee-step gates catch the two leg snaps: the old
            // argmin heel/toe selection moved a planted boot about 100 mm in one tick, and a
            // knee plane that crossed its hip-ankle line flipped the knee about 0.6 m in one tick.
            constexpr float PenetrationLimitM{-0.050F};
            constexpr float FootPenetrationLimitM{0.005F};
            constexpr float FootBoxPenetrationLimitM{0.005F};
            constexpr float BodyStepLimitM{0.090F};
            constexpr float StanceLiftLimitM{0.100F};
            constexpr float SoleStepLimitM{0.055F};
            constexpr float KneeStepLimitM{0.200F};
            constexpr float KneeSideLimitRadians{1.0472F};
            constexpr float TravelTolerance{0.10F};
            const float stanceCount{static_cast<float>(std::max(auditStanceTicks, 1U))};
            const bool penetrationOk{auditWorstClearance >= PenetrationLimitM};
            const bool footPenetrationOk{auditFootPenetration <= FootPenetrationLimitM};
            const bool footBoxPenetrationOk{auditFootBoxPenetration <= FootBoxPenetrationLimitM};
            const bool hoverOk{static_cast<float>(auditHoverTicks) <= (0.35F * stanceCount)};
            const bool stuckOk{auditStuckTicks <= std::max<std::uint32_t>(8U, frames / 50U)};
            const bool bodyStepOk{auditBodyStep <= BodyStepLimitM};
            const bool liftOk{auditStanceLift <= StanceLiftLimitM};
            // The Clamped bit is a transient reach/safety clamp and fires on normal stance
            // transfers; the folded-leg failure is a large target-to-ankle gap held for ticks.
            const bool clampOk{auditWorstTargetGap <= 0.15F};
            // A fore/aft walk keeps the clip's authored reach. The landing descent and the reach
            // clamp used to pull the forward swing boot back by about 30 mm while every contact
            // metric still passed; the stride is that authored step's forward extreme. The check
            // follows the clip's own direction, not a terrain or primitive index, so a backward
            // walk on a staircase is covered by the same rule.
            bool foreAftWalk{false};
            if ((forcedPrimitive >= 0) && (static_cast<std::uint32_t>(forcedPrimitive) < loop.GetPrimitiveCount()))
            {
                const Pcmf::FieldPrimitiveInfo info{loop.GetPrimitiveInfo(static_cast<std::uint32_t>(forcedPrimitive))};
                // The clip's own direction is the stride axis: forward and back walk the facing
                // axis, while strafes and aims do not. Speed separates a walk from a jog.
                foreAftWalk = Pcml::IsLoopClipName(info.SourceClip) &&
                              (info.DirectionId <= static_cast<std::uint8_t>(Coupling::GaitDirection::Back)) &&
                              (info.SpeedAnchor > 0.30F) && (info.SpeedAnchor < 2.50F);
            }
            constexpr float MinWalkStrideM{0.288F};
            const bool strideAudit{foreAftWalk && (InOptions.SwitchPrimitive < 0)};
            const bool strideOk{!strideAudit || (auditStride >= MinWalkStrideM)};
            // A step-down naturally holds a boot above the next tread for a few ticks; the old
            // backward hoist held its stance boot two risers above the stairs for a whole stance.
            // Gate the sustained float, not a one-tick edge/argmin transient. The run metric
            // counts consecutive evaluated stance ticks above one 0.18 m riser + margin.
            constexpr float BootFloatHardLimitM{0.450F};
            constexpr std::uint32_t BootFloatRunLimit{8U};
            const bool bootFloatOk{(auditStanceBootFloat <= BootFloatHardLimitM) &&
                                   (auditBootFloatWorstRun <= BootFloatRunLimit)};
            // A pose lock whose boot sits this far from its anchor is being dragged, not planted.
            constexpr float LockSlipLimitM{0.260F};
            const bool lockSlipOk{auditLockSlip <= LockSlipLimitM};
            // A fast swing target may move quickly, but a target-ankle step over 0.4 m in one
            // tick is a snap, not a swing. The staircase front-leg fold was exactly this: the
            // discrete tread plan moved the boot a whole stride in one tick when the body had
            // already crossed the tread. The macro foot path for fast gaits keeps it under 0.30 m.
            constexpr float TargetStepLimitM{0.40F};
            const bool targetStepOk{(InOptions.SwitchPrimitive >= 0) || (auditTargetStep <= TargetStepLimitM)};
            // The stance window must not open in the air for a visible pause. The foot probes the
            // ground during the swing; 15 evaluated ticks (0.25 s) is the outer bound.
            constexpr std::uint32_t LandingLatencyLimitTicks{15U};
            // Lateral strafes plant with a different toe/edge mix; the latency gate is for the
            // fore/aft stairs where a post-stance hover reads as a skipped step.
            const bool landingLatencyAudit{(InOptions.SwitchPrimitive < 0) &&
                                           (loop.GetContactGrounding().StepDirection != 0)};
            const bool landingLatencyOk{!landingLatencyAudit || (auditLandingLatencyMax <= LandingLatencyLimitTicks)};
            const bool soleStepOk{auditSoleStep <= SoleStepLimitM};
            const bool kneeStepOk{auditKneeStep <= KneeStepLimitM};
            const bool kneeSideOk{auditKneeSideError <= KneeSideLimitRadians};
            const bool kneeAboveOk{auditKneeAbove == 0U};
            // Travel audit: on level ground a steady loop must cover the clip's measured ground
            // speed. The body velocity follows the clip's measured seed, so a mismatched seed or
            // a wrong mirror shows up here instead of only as foot skate.
            const Pcmf::Vector3 endPosition{loop.GetBodyPosition()};
            const float travelSeconds{static_cast<float>(frames) * InOptions.FixedDeltaSeconds};
            const float travelSpeed{(travelSeconds > 1.0e-4F) ? (std::hypot(endPosition.X - auditStartPosition.X,
                                                                            endPosition.Y - auditStartPosition.Y) /
                                                                 travelSeconds)
                                                              : 0.0F};
            float expectedSpeed{0.0F};
            bool travelAudit{false};
            if ((forcedPrimitive >= 0) && (static_cast<std::uint32_t>(forcedPrimitive) < loop.GetPrimitiveCount()))
            {
                const Pcmf::FieldPrimitiveInfo info{loop.GetPrimitiveInfo(static_cast<std::uint32_t>(forcedPrimitive))};
                if ((InOptions.Terrain == 0U) && Pcml::IsLoopClipName(info.SourceClip) && (info.SpeedAnchor > 0.10F))
                {
                    expectedSpeed = info.SpeedAnchor;
                    travelAudit = true;
                }
            }
            // A switch probe enters on one clip and leaves on another, so its average travel
            // cannot match either clip's single speed. The pose and contact gates still apply.
            const bool switching{(InOptions.SwitchPrimitive >= 0)};
            const bool travelOk{!travelAudit || switching ||
                                (std::fabs(travelSpeed - expectedSpeed) <= (TravelTolerance * expectedSpeed))};
            // Stage 3 arbiter acceptance: a swing blocker is never anchored, a support role has
            // real contact, a preload stays in the corridor, and no plant carries a load while
            // the arbiter refuses support (apart from the one-tick stance-start bootstrap). The
            // staircase still uses the clip contact program until its tail/phase data is fixed.
            const bool loadOk{(InOptions.Terrain == 3U) || (auditLoadWithoutSupport == 0U)};
            // A stair stance needs two probes in the same plane. Continuous terrain keeps its
            // boot-column support, so the gate is scoped to the stair path.
            const bool singleOk{(InOptions.Terrain != 3U) || (auditSingleProbeSupport == 0U)};
            const bool arbiterOk{(auditSwingAnchored == 0U) && (auditSupportNoContact == 0U) &&
                                 (auditPreloadOutside == 0U) && loadOk && singleOk};
            const bool auditOk{penetrationOk && footPenetrationOk && footBoxPenetrationOk && hoverOk && stuckOk &&
                               bodyStepOk && liftOk && soleStepOk && kneeStepOk && kneeSideOk && travelOk &&
                               arbiterOk && clampOk && strideOk && bootFloatOk && lockSlipOk && targetStepOk &&
                               landingLatencyOk && kneeAboveOk};
            std::printf("contact-audit terrain=%s primitive=%d frames=%u stance=%u hover=%u stuck=%u "
                        "clearance=%+.3f footpen=%.3f footbox=%.3f fbstance=%.3f fbswing=%.3f fpstance=%.3f "
                        "fpswing=%.3f lift=%.3f bootfloat=%.3f bootfloatrun=%u landinglatency=%u "
                        "lockslip=%.3f llframe=%u llfoot=%d solestep=%.3f "
                        "soleall=%.3f stride=%.3f kneestep=%.3f "
                        "kneeside=%.1f kneeswaps=%u kneeabove=%u "
                        "swinganchor=%u supportnocontact=%u singlesupport=%u loadnosupport=%u preloadout=%u "
                        "supportgap=%u "
                        "step=%d "
                        "dxratio=%.2f locksnap=%.3f targetstep=%.3f footrot=%.1f "
                        "clamped=%u targetgap=%.3f "
                        "bodystep=%.3f bodystall=%u travel=%.3f expected=%.3f "
                        "verdict=%s\n",
                        TerrainNameFromIndex(InOptions.Terrain),
                        InOptions.ForcedPrimitive,
                        frames,
                        auditStanceTicks,
                        auditHoverTicks,
                        auditStuckTicks,
                        static_cast<double>(auditWorstClearance),
                        static_cast<double>(auditFootPenetration),
                        static_cast<double>(auditFootBoxPenetration),
                        static_cast<double>(auditFootBoxStance),
                        static_cast<double>(auditFootBoxSwing),
                        static_cast<double>(auditFootPenetrationStance),
                        static_cast<double>(auditFootPenetrationSwing),
                        static_cast<double>(auditStanceLift),
                        static_cast<double>(auditStanceBootFloat),
                        auditBootFloatWorstRun,
                        auditLandingLatencyMax,
                        static_cast<double>(auditLockSlip),
                        auditLandingLatencyFrame,
                        auditLandingLatencyFoot,
                        static_cast<double>(auditSoleStep),
                        static_cast<double>(auditSoleStepAll),
                        static_cast<double>(auditStride),
                        static_cast<double>(auditKneeStep),
                        static_cast<double>(auditKneeSideError * 57.2957795F),
                        auditKneeSwaps,
                        auditKneeAbove,
                        auditSwingAnchored,
                        auditSupportNoContact,
                        auditSingleProbeSupport,
                        auditLoadWithoutSupport,
                        auditPreloadOutside,
                        auditSupportGap,
                        loop.GetContactGrounding().StepDirection,
                        (auditTickDxMin > 1.0e-4F) ? (auditTickDxMax / auditTickDxMin) : 0.0F,
                        static_cast<double>(auditLockSnap),
                        static_cast<double>(auditTargetStep),
                        static_cast<double>(auditFootRotStep * 57.2957795F),
                        auditClamped,
                        static_cast<double>(auditWorstTargetGap),
                        static_cast<double>(auditBodyStep),
                        auditBodyStall,
                        static_cast<double>(travelSpeed),
                        static_cast<double>(expectedSpeed),
                        auditOk ? "pass" : "fail");
        }
        std::printf("pcml-headless frames=%u terrain=%s primitive=%d anim=%s clip=%s body=(%.3f, %.3f, %.3f) "
                    "yaw=%.4f speed=%.3f pattern=%u/%u/%u/%u plan=%u phase=%.4f contacts=%u quality=0x%08X\n",
                    frames,
                    TerrainNameFromIndex(InOptions.Terrain),
                    forcedPrimitive,
                    forcedName,
                    forcedClip,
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
        // Keep the showcase pinned to the work-area corner even when a saved imgui.ini
        // or a previous drag would otherwise restore a centered position.
        const ImGuiViewport* viewport{ImGui::GetMainViewport()};
        ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + viewport->WorkSize.x - 12.0F, viewport->WorkPos.y + 12.0F),
                                ImGuiCond_Always,
                                ImVec2(1.0F, 0.0F));
        ImGui::SetNextWindowSize(ImVec2(440.0F, 0.0F), ImGuiCond_Always);
        const bool physics{gActiveLayer == Cbl::Demo::ShowcaseLayer::Physics};
        ImGui::Begin(physics ? "Pure physics showcase" : "Pure animation showcase",
                     nullptr,
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize);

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

        const std::uint32_t primitiveCount{InLoop.GetPrimitiveCount()};
        const std::int32_t forced{InLoop.GetForcedPrimitive()};
        char current[64]{};
        if ((forced >= 0) && (static_cast<std::uint32_t>(forced) < primitiveCount))
        {
            const Pcmf::FieldPrimitiveInfo info{InLoop.GetPrimitiveInfo(static_cast<std::uint32_t>(forced))};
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
                const Pcmf::FieldPrimitiveInfo info{InLoop.GetPrimitiveInfo(primitive)};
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

        if (physics)
        {
            const std::vector<std::string>& media{InLoop.GetDriveMediaNames()};
            if (!media.empty())
            {
                const std::int32_t active{InLoop.GetGroundMedium()};
                const bool valid{(active >= 0) && (static_cast<std::size_t>(active) < media.size())};
                const char* label{valid ? media[static_cast<std::size_t>(active)].c_str() : "ground"};
                if (ImGui::BeginCombo("ground medium", label))
                {
                    for (std::size_t index{0U}; index < media.size(); ++index)
                    {
                        if (ImGui::Selectable(media[index].c_str(), active == static_cast<std::int32_t>(index)))
                        {
                            InLoop.SetGroundMedium(static_cast<std::int32_t>(index));
                        }
                    }
                    ImGui::EndCombo();
                }
                ImGui::TextDisabled("mu %.3f", static_cast<double>(InLoop.GetGroundMuStatic()));
            }
            ImGui::Text("step limit %.3f m  clip lift %.3f m",
                        static_cast<double>(InLoop.GetClimbLimitM()),
                        static_cast<double>(InLoop.GetAnimatedFootLiftM()));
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
            const Pcml::ContactGroundingResult& grounding{InLoop.GetContactGrounding()};
            for (int foot{0}; foot < 2; ++foot)
            {
                const Pcml::ContactLimbResult& limb{grounding.Limbs[foot]};
                ImGui::Text("foot %s  %s  contact %s  loaded %s  swing %s  plant %.2f",
                            (foot == 0) ? "L" : "R",
                            (limb.Anchored != 0U) ? "anchor" : "free",
                            (limb.Contact != 0U) ? "yes" : "no",
                            (limb.Loaded != 0U) ? "yes" : "no",
                            (limb.Swing != 0U) ? "yes" : "no",
                            static_cast<double>(limb.Blend));
                ImGui::Text("      stance %.2f  predict %.2f  probe %d  clamp %u",
                            static_cast<double>(limb.StanceWeight),
                            static_cast<double>(limb.PredictWeight),
                            static_cast<int>(limb.Probe),
                            static_cast<unsigned int>(limb.Clamped));
                ImGui::Text("      clearance %+.3f  probe clearance %+.3f",
                            static_cast<double>(limb.Gap),
                            static_cast<double>(limb.ProbeClearance));
                ImGui::Text("      knee side %+.0f deg%s",
                            static_cast<double>(limb.KneeSideError * 57.2957795F),
                            (limb.KneeSwapped != 0U) ? "  swapped" : "");
                ImGui::Text("      target %+.3f  ankle %+.3f",
                            static_cast<double>(limb.TargetAnkle.Z),
                            static_cast<double>(limb.Ankle.Z));
                ImGui::Text("      slew %u  excess %.3f m  limit %.2f m/s",
                            static_cast<unsigned int>(limb.SlewLimited),
                            static_cast<double>(limb.SlewExcessM),
                            static_cast<double>(limb.SlewLimitMps));
                ImGui::Text("      slip %.3f m  tangent %.3f  pitch %.0f deg",
                            static_cast<double>(limb.AnchorSlipM),
                            static_cast<double>(limb.AnchorSlipTangent),
                            static_cast<double>(limb.FootPitch * 57.2957795F));
                ImGui::Text("      lock %.2f  suction %u  strd %u  lrel %u  slip %.3f m",
                            static_cast<double>(limb.LockWeight),
                            static_cast<unsigned int>(limb.Suction),
                            static_cast<unsigned int>(limb.Straddled),
                            static_cast<unsigned int>(limb.LockReleaseReason),
                            static_cast<double>(limb.LockSlipM));
            }
            ImGui::Checkbox("ground probes", &gShowGroundProbes);
            if (gShowGroundProbes)
            {
                ImGui::TextColored(ImVec4(1.0F, 0.20F, 0.20F, 1.0F), "  heel  foot/ankle bone");
                ImGui::TextColored(ImVec4(1.0F, 0.25F, 1.0F, 1.0F), "  ball  foot bone @ ball joint");
                ImGui::TextColored(ImVec4(0.20F, 1.0F, 1.0F, 1.0F), "  toe   ball bone @ ball-leaf joint");
                ImGui::TextDisabled("  white dots = skeleton joints");
                ImGui::TextDisabled("  colored dots = probes (joint / sole)");
                ImGui::TextDisabled("  probes: previous corrected pose");
                ImGui::TextDisabled("  labels: left foot; right mirrors");
                ImGui::TextDisabled("  hides sole/contact overlays");
            }
            const Pcml::ContactForceResult& force{InLoop.GetContactForce()};
            ImGui::Text("contact force  absorbed %.2f  tangent %.2f",
                        static_cast<double>(force.AbsorbedImpulse),
                        static_cast<double>(force.TangentImpulse));
            ImGui::Text("               applied %.2f/%.2f  delta %.2f/%.2f",
                        static_cast<double>(force.AppliedX),
                        static_cast<double>(force.AppliedY),
                        static_cast<double>(force.DeltaX),
                        static_cast<double>(force.DeltaY));
            float drive{0.0F};
            for (std::uint32_t foot{0U}; foot < 2U; ++foot)
            {
                drive += InLoop.GetKernelNormalForce(foot);
            }
            if (InLoop.GetConfig().KernelOnly != 0U)
            {
                ImGui::Text("contact points %u   load sum %.0f N   kernel-only",
                            DriveContactCount(InLoop),
                            static_cast<double>(drive));
            }
            else
            {
                ImGui::Text("contact points %u   load sum %.0f N   phase %.3f",
                            InLoop.GetQuery().ContactPointCount,
                            static_cast<double>(drive),
                            static_cast<double>(InLoop.GetObservability().BodyPhase) / 32767.0);
            }
        }
        else
        {
            ImGui::Text("reference body   speed %.2f m/s   phase %.3f",
                        static_cast<double>(InLoop.GetSpeed()),
                        static_cast<double>(InLoop.GetObservability().BodyPhase) / 32767.0);
        }
        ImGui::Text("primitive %d / %u   terrain %s", forced, primitiveCount, TerrainNameFromIndex(InOutTerrain));

        DrawDriveReadout(InLoop);

        const Pcmf::PcmfObservability& observation{InLoop.GetObservability()};
        const std::uint32_t weightCount{std::min(observation.WeightCount, Pcmf::MaxDisplayedWeights)};
        if (!physics)
        {
            ImGui::Separator();
            ImGui::Text("motion field: %s / %s  (%s)",
                        RegimeName(observation.ContactRegimeId),
                        DirectionName(observation.DirectionId),
                        gAutoDriveEnabled ? "auto-drive" : "manual");
            ImGui::Text("%s forward %.2f  right %.2f  turn %.2f  ladder %.2f",
                        gAutoDriveEnabled ? "auto input" : "input",
                        static_cast<double>(gLastInput.MoveForward),
                        static_cast<double>(gLastInput.MoveRight),
                        static_cast<double>(gLastInput.Turn),
                        static_cast<double>(gLastInput.LadderMagnitude));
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
                const Pcmf::FieldPrimitiveInfo info{InLoop.GetPrimitiveInfo(weight.PrimitiveId)};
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
        const ImGuiViewport* viewport{ImGui::GetMainViewport()};
        ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + viewport->WorkSize.x - 12.0F, viewport->WorkPos.y + 12.0F),
                                ImGuiCond_Always,
                                ImVec2(1.0F, 0.0F));
        ImGui::SetNextWindowSize(ImVec2(360.0F, 0.0F), ImGuiCond_Always);
        ImGui::Begin("Pure animation showcase", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize);

        int terrain{(InOutTerrain == 0U) ? 0 : ((InOutTerrain == 2U) ? 1 : ((InOutTerrain == 3U) ? 2 : -1))};
        if (ImGui::Combo("terrain", &terrain, "flat\0slope\0stairs\0"))
        {
            gTerrainRequest = static_cast<std::uint8_t>((terrain == 0) ? 0U : ((terrain == 1) ? 2U : 3U));
        }

        ImGui::TextUnformatted("field  PCMF motion field (top-k pose match)");
        ImGui::Text("mode  %s", gAutoDriveEnabled ? "auto-drive preset" : "manual");
        ImGui::Text("input  forward %.2f  right %.2f  turn %.2f  ladder %.2f",
                    static_cast<double>(gLastInput.MoveForward),
                    static_cast<double>(gLastInput.MoveRight),
                    static_cast<double>(gLastInput.Turn),
                    static_cast<double>(gLastInput.LadderMagnitude));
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
            const Pcmf::FieldPrimitiveInfo info{InLoop.GetPrimitiveInfo(weight.PrimitiveId)};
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

        // The pure-physics HUD is short. Let it fit its text instead of reserving a fixed
        // 580 x 660 panel with empty space on the right and below. The fused/animation HUDs keep
        // the fixed panel because their readout is long and scrolls.
        const bool compactHud{InLoop.GetConfig().KernelOnly != 0U};
        ImGui::SetNextWindowPos(ImVec2(12.0F, 12.0F), ImGuiCond_FirstUseEver);
        if (compactHud)
        {
            ImGui::SetNextWindowSizeConstraints(ImVec2(360.0F, 0.0F),
                                                ImVec2(540.0F, std::numeric_limits<float>::max()));
            ImGui::SetNextWindowSize(ImVec2(0.0F, 0.0F), ImGuiCond_Always);
            ImGui::Begin(gShowcaseLayer, &InOutShowHud, ImGuiWindowFlags_AlwaysAutoResize);
        }
        else
        {
            ImGui::SetNextWindowSize(ImVec2(static_cast<float>(PanelWidth), 660.0F), ImGuiCond_FirstUseEver);
            ImGui::Begin(gShowcaseLayer, &InOutShowHud);
        }
        ImGui::Text("frame %u  tick %llu  kind %s  %s",
                    InRenderedFrames,
                    static_cast<unsigned long long>(query.Tick),
                    TickKindName(InLoop.GetTickKind()),
                    InLoop.IsHealthy() ? "running" : "FAILED");
        // The controls stay in a fixed header. The readout below grows with the limb records and
        // scrolls inside its own child, so a plant/swing switch cannot move the combo under the pointer.
        const std::uint32_t primitiveCount{InLoop.GetPrimitiveCount()};
        if (primitiveCount > 0U)
        {
            char current[64]{};
            const std::int32_t forced{InLoop.GetForcedPrimitive()};
            if ((forced >= 0) && (static_cast<std::uint32_t>(forced) < primitiveCount))
            {
                const Pcmf::FieldPrimitiveInfo info{InLoop.GetPrimitiveInfo(static_cast<std::uint32_t>(forced))};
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
                    const Pcmf::FieldPrimitiveInfo info{InLoop.GetPrimitiveInfo(primitive)};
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
        if (!compactHud)
        {
            ImGui::BeginChild("hud-readout", ImVec2(0.0F, 0.0F), ImGuiChildFlags_None);
        }
        if (!InLoop.IsHealthy())
        {
            ImGui::TextColored(ImVec4(1.0F, 0.35F, 0.35F, 1.0F), "error: %s", InLoop.GetLastError());
        }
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
        DrawDriveReadout(InLoop);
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
        if (InLoop.GetConfig().KernelOnly != 0U)
        {
            ImGui::Text("body height %.2f m  kernel-only", static_cast<double>(InLoop.GetBodyHeight()));
            if (!compactHud)
            {
                ImGui::EndChild();
            }
            ImGui::End();
            return;
        }
        ImGui::Text("body height %.2f m  solver root %.2f m  lowest support %.2f m",
                    static_cast<double>(InLoop.GetBodyHeight()),
                    static_cast<double>(observation.RootHeight),
                    static_cast<double>(lowestSupport));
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
        ImGui::Text("normal load  L %.0f N  R %.0f N",
                    static_cast<double>(report.Limbs[0].NormalLoad) / 1024.0,
                    static_cast<double>(report.Limbs[1].NormalLoad) / 1024.0);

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
                          ContactName(report.Limbs[limb].Contact));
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
            const Pcmf::FieldPrimitiveInfo info{InLoop.GetPrimitiveInfo(weight.PrimitiveId)};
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
        ImGui::Text("applied root correction (%.1f, %.1f, %.1f) mm  %s",
                    static_cast<double>(appliedCorrection.X) * 1000.0,
                    static_cast<double>(appliedCorrection.Y) * 1000.0,
                    static_cast<double>(appliedCorrection.Z) * 1000.0,
                    InLoop.HasPoseOverride() ? "[host clip]" : "");
        ImGui::Text("solver pose root (%.1f, %.1f, %.1f) mm  display (%.1f, %.1f, %.1f) mm",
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
        if (!compactHud)
        {
            ImGui::EndChild();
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
                // The authored clips are flat-ground loops, so the showcase opens on endless
                // flat ground with the forward walk: Walk_Fwd_Loop on flat, by default.
                if (!options.TerrainSpecified)
                {
                    options.Terrain = 0U;  // endless flat ground
                }
                if (!options.PrimitiveSpecified)
                {
                    options.ForcedPrimitive = 1;  // Walk_Fwd_Loop: the first per-animation entry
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

        // Drive authoring assets: the loop loads the locomotion profile, the binding, and the
        // project tuning once and reports the first load error. The directory can be overridden
        // for gates and for authored data checks.
        gDriveAssetsDirectory = (options.DriveAssetsDirectory != nullptr) ? options.DriveAssetsDirectory
                                                                          : DefaultDriveAssetsDirectory.c_str();
        ResetMotionFieldState();
        if (options.Headless)
        {
            const int result{RunHeadless(options, *logger)};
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
        windowConfig.Width = options.WindowWidth;
        windowConfig.Height = options.WindowHeight;
        windowConfig.Hidden = options.Hidden;
        windowConfig.VSync = true;
        Core::Window window{windowConfig};
        if (!window.IsValid())
        {
            std::fprintf(stderr, "pcml: window/OpenGL initialization failed\n");
            return failVisual("window/OpenGL initialization failed");
        }
        int swapInterval{-1};
        (void)SDL_GL_GetSwapInterval(&swapInterval);
        logger->Info("window",
                     "width=%d height=%d hidden=%d vsync=1 swap_interval=%d frame_cap=%d",
                     windowConfig.Width,
                     windowConfig.Height,
                     options.Hidden ? 1 : 0,
                     swapInterval,
                     options.FrameCapHz);

        auto ualPreview{std::make_unique<PcmfLab::UalPreview>()};
        Pcml::PcmlLoop loop{};
        bool initialized{false};
        if (options.UalField)
        {
            if (gActiveLayer == Cbl::Demo::ShowcaseLayer::Physics)
            {
                if (!ualPreview->InitializeClipModel(
                        DefaultUalModelPath(), DefaultUalSupplementPath(), DefaultUalExpandedPath()))
                {
                    std::fprintf(stderr, "pcml: UAL clip model load failed: %s\n", DefaultUalModelPath());
                    return failVisual("UAL clip model load failed");
                }
                initialized = loop.InitializeKernelOnly(MakeConfig(options,
                                                                   ualPreview->GetPelvisHeight(),
                                                                   ualPreview->GetFootHeight(),
                                                                   ualPreview->GetMeshSoleOffset(0U),
                                                                   ualPreview->GetMeshSoleOffset(1U)),
                                                        ualPreview->GetSkeleton(),
                                                        ualPreview->GetShowcaseInfos());
                if (initialized)
                {
                    ualPreview->SetContactSettings(MakeContactSettings(loop.GetAnalysisSettings()));
                    if (options.ClipAnalysisDumpPath != nullptr)
                    {
                        (void)WriteClipAnalysisDump(
                            *ualPreview, loop.GetAnalysisSettings(), options.ClipAnalysisDumpPath);
                    }
                }
            }
            else
            {
                if (!ualPreview->Initialize(
                        DefaultUalModelPath(), DefaultUalSupplementPath(), DefaultUalExpandedPath()))
                {
                    std::fprintf(stderr, "pcml: UAL model load failed: %s\n", DefaultUalModelPath());
                    return failVisual("UAL model load failed");
                }
                initialized = loop.Initialize(MakeConfig(options,
                                                         ualPreview->GetPelvisHeight(),
                                                         ualPreview->GetFootHeight(),
                                                         ualPreview->GetMeshSoleOffset(0U),
                                                         ualPreview->GetMeshSoleOffset(1U)),
                                              ualPreview->GetSkeleton(),
                                              ualPreview->TakeField());
                (void)ualPreview->DetectClipContacts(MakeContactSettings(loop.GetAnalysisSettings()));
            }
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
        if ((options.ClipAnalysisDumpPath != nullptr) &&
            ((gActiveLayer != Cbl::Demo::ShowcaseLayer::Physics) || !options.UalField))
        {
            std::fprintf(stderr, "--dump-clip-analysis needs --mode physics with the UAL field\n");
        }
        if (options.UalField)
        {
            const Pcmf::Skeleton& skeleton{ualPreview->GetSkeleton()};
            logger->Info("assets",
                         "model=%s supplement=%s expanded=%s joints=%u limbs=%u pelvis=%.3f foot=%.3f primitives=%u",
                         DefaultUalModelPath(),
                         DefaultUalSupplementPath(),
                         DefaultUalExpandedPath(),
                         skeleton.JointCount,
                         skeleton.LimbCount,
                         static_cast<double>(ualPreview->GetPelvisHeight()),
                         static_cast<double>(ualPreview->GetFootHeight()),
                         loop.GetPrimitiveCount());
        }
        else
        {
            logger->Info("assets",
                         "reference skeleton root=%u joints=%u primitives=%u",
                         loop.GetSkeleton().RootJoint,
                         loop.GetSkeleton().JointCount,
                         loop.GetPrimitiveCount());
        }
        ReportDriveAssets(loop, *logger);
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

        // The physics showcase plays the asset clip itself: the host samples the clip at its own
        // time and hands the pose to the loop, so the visible animation is the authored one and the
        // PCMF contacts never warp it. Every other layer keeps the solved pose.
        const bool rawAssetPose{(gActiveLayer == ShowcaseLayer::Physics) && options.UalField};
        const auto applyRawAssetPose = [&](Pcmf::Pose* OutRawPose, float* OutPhase, bool* OutLoop)
        { ApplyRawAssetPose(loop, *ualPreview, rawAssetPose, OutPhase, OutRawPose, OutLoop); };
        Render::SceneRenderer sceneRenderer{};
        sceneRenderer.SetFrame(true);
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
        camera.SetFrame(Scene::CameraFrame::ZUp);
        camera.SetDistance(options.CameraDistance);
        camera.SetOrbitAngles(options.CameraYaw, options.CameraPitch);
        camera.SetTarget({0.0F, 0.0F, 1.0F});

        bool showHud{!(options.HideUi || options.HideHud)};
        bool running{true};
        bool runtimeFailed{false};
        bool failureReported{false};
        std::int32_t renderedFrames{0};
        float accumulator{0.0F};
        std::uint64_t previousCounter{SDL_GetPerformanceCounter()};
        const std::uint64_t performanceFrequency{
            std::max<std::uint64_t>(static_cast<std::uint64_t>(1U), SDL_GetPerformanceFrequency())};
        std::uint64_t nextFrameCounter{previousCounter};
        const bool deterministicCapture{options.FrameLimit > 0};
        LogStats stats{};
        std::uint32_t lastQuality{0U};
        std::uint64_t lastMouseMotionLogMs{0U};
        float lastInfiniteCenter{-1.0e9F};
        std::int32_t loggedPrimitive{loop.GetForcedPrimitive()};
        std::int32_t visualPrimitive{loop.GetForcedPrimitive()};
        std::uint8_t loggedPreset{loop.GetAutoDrivePreset()};
        std::uint8_t loggedTerrain{options.Terrain};
        bool loggedHud{showHud};
        Pcmf::Pose previousVisualPose{};
        Pcmf::Vector3 previousVisualBody{};
        Pcmf::Vector3 previousVisualVelocity{};
        Pcmf::Vector3 currentVisualVelocity{};
        bool havePreviousVisualVelocity{false};
        float previousVisualYaw{0.0F};
        bool havePreviousVisual{false};
        float visualAlpha{1.0F};
        float frameSeconds{1.0F / 60.0F};
        Pcmf::Pose previousRawPose{};
        Pcmf::Pose currentRawPose{};
        bool havePreviousRaw{false};
        bool haveCurrentRaw{false};
        float previousRawPhase{0.0F};
        float currentRawPhase{0.0F};
        bool havePreviousRawPhase{false};
        bool haveCurrentRawPhase{false};
        bool rawPhaseLoops{false};
        Pcml::ContactGroundingResult previousGrounding{};
        Pcml::ContactGroundingResult currentGrounding{};
        bool havePreviousGrounding{false};
        bool haveCurrentGrounding{false};
        Pcmf::Quaternion visualFoot[2]{};
        Pcmf::Vector3 visualAnkle[2]{};
        bool haveVisualFoot[2]{false, false};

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
                        // Reset the free orbit too; otherwise a zoomed-out side view hides the
                        // L-forward grid behind a misleading diagonal and a distant ground edge.
                        camera.SetDistance(options.CameraDistance);
                        camera.SetOrbitAngles(options.CameraYaw, options.CameraPitch);
                        havePreviousVisual = false;
                        havePreviousRaw = false;
                        haveCurrentRaw = false;
                        havePreviousRawPhase = false;
                        haveCurrentRawPhase = false;
                        havePreviousGrounding = false;
                        haveCurrentGrounding = false;
                        haveVisualFoot[0] = false;
                        haveVisualFoot[1] = false;
                        visualPrimitive = loop.GetForcedPrimitive();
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
                        BuildRenderScene(options.Terrain, scene, loop.GetBodyPosition().X);
                        (void)sceneRenderer.Initialize(scene);
                        loop.SetScenePreset(options.Terrain);
                        loop.SetGroundModel(Cbl::Demo::PcmfLab::MakeGroundModel(options.Terrain));
                        havePreviousVisual = false;
                        havePreviousRaw = false;
                        haveCurrentRaw = false;
                        havePreviousRawPhase = false;
                        haveCurrentRawPhase = false;
                        havePreviousGrounding = false;
                        haveCurrentGrounding = false;
                        haveVisualFoot[0] = false;
                        haveVisualFoot[1] = false;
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
                BuildRenderScene(options.Terrain, scene, loop.GetBodyPosition().X);
                (void)sceneRenderer.Initialize(scene);
                loop.SetScenePreset(options.Terrain);
                loop.SetGroundModel(Cbl::Demo::PcmfLab::MakeGroundModel(options.Terrain));
                havePreviousVisual = false;
                havePreviousRaw = false;
                haveCurrentRaw = false;
                havePreviousRawPhase = false;
                haveCurrentRawPhase = false;
                havePreviousGrounding = false;
                haveCurrentGrounding = false;
                haveVisualFoot[0] = false;
                haveVisualFoot[1] = false;
                visualPrimitive = loop.GetForcedPrimitive();
                runtimeFailed = false;
                failureReported = false;
            }
            if (loop.GetForcedPrimitive() != visualPrimitive)
            {
                visualPrimitive = loop.GetForcedPrimitive();
                havePreviousVisual = false;
                havePreviousRaw = false;
                haveCurrentRaw = false;
                havePreviousRawPhase = false;
                haveCurrentRawPhase = false;
                havePreviousGrounding = false;
                haveCurrentGrounding = false;
                haveVisualFoot[0] = false;
                haveVisualFoot[1] = false;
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
                applyRawAssetPose(nullptr, nullptr, nullptr);
                loop.SetInput(input);
                if ((options.SwitchPrimitive >= 0) &&
                    (renderedFrames == static_cast<std::uint64_t>(options.SwitchFrame)))
                {
                    loop.SetForcedPrimitive(options.SwitchPrimitive);
                    applyRawAssetPose(nullptr, nullptr, nullptr);
                }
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
                visualAlpha = 1.0F;
                frameSeconds = loop.GetConfig().FixedDeltaSeconds;
            }
            else
            {
                const std::uint64_t now{SDL_GetPerformanceCounter()};
                const float deltaSeconds{static_cast<float>(now - previousCounter) /
                                         static_cast<float>(SDL_GetPerformanceFrequency())};
                previousCounter = now;
                const float frameDelta{std::clamp(deltaSeconds, 0.0F, 0.1F)};
                frameSeconds = frameDelta;
                accumulator += frameDelta;
                std::uint32_t steps{0U};
                Pcmf::Pose lastStepPreviousPose{};
                Pcmf::Vector3 lastStepPreviousBody{};
                Pcmf::Vector3 lastStepPreviousVelocity{};
                float lastStepPreviousYaw{0.0F};
                Pcmf::Vector3 lastStepCurrentVelocity{};
                Pcmf::Pose lastStepPreviousRaw{};
                Pcmf::Pose lastStepCurrentRaw{};
                float lastStepPreviousPhase{currentRawPhase};
                float lastStepCurrentPhase{-1.0F};
                bool lastStepPreviousPhaseValid{haveCurrentRawPhase};
                bool lastStepCurrentPhaseValid{false};
                bool lastStepCurrentLoop{false};
                float previousStepPhase{currentRawPhase};
                bool previousStepPhaseValid{haveCurrentRawPhase};
                Pcml::ContactGroundingResult lastStepPreviousGrounding{};
                Pcml::ContactGroundingResult lastStepCurrentGrounding{};
                bool lastStepPreviousRawValid{haveCurrentRaw};
                bool lastStepCurrentRawValid{haveCurrentRaw};
                bool lastStepPreviousGroundingValid{haveCurrentGrounding};
                Pcmf::Pose previousStepRaw{currentRawPose};
                Pcml::ContactGroundingResult previousStepGrounding{currentGrounding};
                while ((accumulator >= loop.GetConfig().FixedDeltaSeconds) && (steps < maxSteps))
                {
                    accumulator -= loop.GetConfig().FixedDeltaSeconds;
                    lastStepPreviousBody = loop.GetBodyPosition();
                    lastStepPreviousVelocity = loop.GetBodyVelocity();
                    lastStepPreviousYaw = loop.GetBodyYaw();
                    Pcmf::DecodePose(loop.GetPose(), lastStepPreviousPose);
                    lastStepPreviousRaw = previousStepRaw;
                    lastStepPreviousRawValid = (steps > 0U) || haveCurrentRaw;
                    lastStepPreviousPhase = previousStepPhase;
                    lastStepPreviousPhaseValid = previousStepPhaseValid;
                    lastStepPreviousGrounding = previousStepGrounding;
                    lastStepPreviousGroundingValid = (steps > 0U) || haveCurrentGrounding;
                    Pcmf::Pose stepRawPose{};
                    float stepPhase{-1.0F};
                    bool stepPhaseLoop{false};
                    applyRawAssetPose(&stepRawPose, &stepPhase, &stepPhaseLoop);
                    loop.SetInput(input);
                    loop.Tick();
                    lastStepCurrentVelocity = loop.GetBodyVelocity();
                    lastStepCurrentRaw = stepRawPose;
                    lastStepCurrentRawValid = stepRawPose.JointCount > 0U;
                    lastStepCurrentPhase = stepPhase;
                    lastStepCurrentPhaseValid = stepPhase >= 0.0F;
                    lastStepCurrentLoop = stepPhaseLoop;
                    lastStepCurrentGrounding = loop.GetContactGrounding();
                    previousStepRaw = stepRawPose;
                    previousStepPhase = stepPhase;
                    previousStepPhaseValid = lastStepCurrentPhaseValid;
                    previousStepGrounding = lastStepCurrentGrounding;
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
                visualAlpha = std::clamp(accumulator / loop.GetConfig().FixedDeltaSeconds, 0.0F, 1.0F);
                if (steps > 0U)
                {
                    previousVisualPose = lastStepPreviousPose;
                    previousVisualBody = lastStepPreviousBody;
                    previousVisualYaw = lastStepPreviousYaw;
                    if (lastStepCurrentRawValid)
                    {
                        currentRawPose = lastStepCurrentRaw;
                        haveCurrentRaw = true;
                        if (lastStepPreviousRawValid)
                        {
                            previousRawPose = lastStepPreviousRaw;
                            havePreviousRaw = true;
                        }
                    }
                    if (lastStepPreviousGroundingValid)
                    {
                        previousGrounding = lastStepPreviousGrounding;
                        havePreviousGrounding = true;
                    }
                    currentGrounding = lastStepCurrentGrounding;
                    haveCurrentGrounding = true;
                    if (lastStepCurrentPhaseValid)
                    {
                        currentRawPhase = lastStepCurrentPhase;
                        haveCurrentRawPhase = true;
                        rawPhaseLoops = lastStepCurrentLoop;
                        if (lastStepPreviousPhaseValid)
                        {
                            previousRawPhase = lastStepPreviousPhase;
                            havePreviousRawPhase = true;
                        }
                    }
                    previousVisualVelocity = lastStepPreviousVelocity;
                    currentVisualVelocity = lastStepCurrentVelocity;
                    havePreviousVisualVelocity = true;
                    havePreviousVisual = true;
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
            gLastInput = loop.GetInput();
            UpdateMotionFieldState(loop);
            if (options.Terrain != 1U)
            {
                loop.SetInfiniteWindow(loop.GetBodyPosition().X);
                const float center{loop.GetBodyPosition().X};
                // The scene keeps a wide margin on both sides and refreshes only after a coarse
                // move, because rebuilding it every frame re-creates thousands of grid lines.
                // The render margins in ProceduralTerrain.h keep the generated edge well behind
                // the body between two rebuilds, so a backward walk never outruns the stairs.
                if (Scene::InfiniteRenderNeedsRebuild(lastInfiniteCenter, center))
                {
                    lastInfiniteCenter = center;
                    BuildRenderScene(options.Terrain, scene, center);
                    (void)sceneRenderer.Initialize(scene);
                }
            }

            const Pcmf::Vector3 currentBody{loop.GetBodyPosition()};
            const float currentYaw{loop.GetBodyYaw()};
            Pcmf::Pose visiblePose{};
            Pcmf::DecodePose(loop.GetPose(), visiblePose);
            Pcmf::Pose renderPose{visiblePose};
            Pcmf::Vector3 renderRoot{};
            Pcmf::Vector3 renderBody{currentBody};
            float renderYaw{currentYaw};
            const float tickSeconds{loop.GetConfig().FixedDeltaSeconds};
            Pcmf::Vector3 visualTargets[2]{};
            Pcmf::Quaternion visualFeet[2]{};
            if (havePreviousVisual && (visualAlpha < 1.0F))
            {
                renderPose = BlendVisualPose(previousVisualPose, visiblePose, visualAlpha);
                if (havePreviousVisualVelocity && (tickSeconds > 1.0e-6F))
                {
                    // A linear body blend keeps the per-tick position exact but leaves a velocity
                    // step at every tick; with the authored row profile that step reads as a
                    // 60 Hz lurch. Match the endpoint velocities instead: the tick positions and
                    // the kernel velocities are both known, so a cubic Hermite is C1 and keeps
                    // the same displacement over the tick. Z stays linear because the support
                    // height is a phase-2 constraint, not a ballistic velocity.
                    renderBody =
                        Pcmf::Vector3{HermiteVisual(previousVisualBody.X,
                                                    currentBody.X,
                                                    previousVisualVelocity.X,
                                                    currentVisualVelocity.X,
                                                    tickSeconds,
                                                    visualAlpha),
                                      HermiteVisual(previousVisualBody.Y,
                                                    currentBody.Y,
                                                    previousVisualVelocity.Y,
                                                    currentVisualVelocity.Y,
                                                    tickSeconds,
                                                    visualAlpha),
                                      previousVisualBody.Z + ((currentBody.Z - previousVisualBody.Z) * visualAlpha)};
                }
                else
                {
                    renderBody =
                        Pcmf::Vector3{previousVisualBody.X + ((currentBody.X - previousVisualBody.X) * visualAlpha),
                                      previousVisualBody.Y + ((currentBody.Y - previousVisualBody.Y) * visualAlpha),
                                      previousVisualBody.Z + ((currentBody.Z - previousVisualBody.Z) * visualAlpha)};
                }
                renderYaw = previousVisualYaw +
                            (std::remainder(currentYaw - previousVisualYaw, 6.283185307179586F) * visualAlpha);
            }
            // The tick pose already carries the phase-2 latch and plane state. Blending those
            // output poses leaves a one- or two-tick correction ramp, which reads as a 30 Hz step
            // on a slope. The pure-physics layer instead blends the authored clip pose and the
            // grounding targets, then runs one display-frame leg solve per limb. Stairs keep the
            // tick solve because their foothold plan is a discrete tread, and deterministic
            // captures keep the exact tick pose so --frames stays reproducible.
            const bool visualGrounding{!deterministicCapture && (gActiveLayer == Cbl::Demo::ShowcaseLayer::Physics) &&
                                       loop.HasPoseOverride() && (options.Terrain != 3U) && havePreviousRaw &&
                                       haveCurrentRaw && havePreviousGrounding && haveCurrentGrounding &&
                                       havePreviousRawPhase && haveCurrentRawPhase && (visualAlpha < 1.0F)};
            if (visualGrounding)
            {
                // Sample the authored clip at the display phase instead of blending two tick poses.
                // The phase advances with the tick, so the upper body keeps its authored angular
                // velocity even when a tick boundary falls between two display frames.
                float phaseDelta{currentRawPhase - previousRawPhase};
                if (rawPhaseLoops && (phaseDelta < 0.0F))
                {
                    phaseDelta += 1.0F;
                }
                float renderPhase{previousRawPhase + (phaseDelta * visualAlpha)};
                if (rawPhaseLoops)
                {
                    renderPhase -= std::floor(renderPhase);
                }
                Pcmf::Pose sampledPose{};
                if (SampleAssetPoseAtPhase(loop, *ualPreview, renderPhase, sampledPose))
                {
                    renderPose = sampledPose;
                }
                else
                {
                    renderPose = BlendVisualPose(previousRawPose, currentRawPose, visualAlpha);
                }
                Pcmf::WorldPose visualWorld{};
                Pcmf::EvaluateFk(loop.GetSkeleton(), renderPose, renderBody, renderYaw, visualWorld);
                const Pcmf::Vector3 fallbackSide{std::cos(renderYaw), std::sin(renderYaw), 0.0F};
                const float maxReach{loop.GetGroundingConfig().MaxReachScale};
                const std::uint32_t limbCount{
                    std::min<std::uint32_t>(loop.GetSkeleton().LimbCount, Pcml::GroundProbeLimbCount)};
                for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
                {
                    const Pcml::ContactLimbResult& from{previousGrounding.Limbs[limb]};
                    const Pcml::ContactLimbResult& to{currentGrounding.Limbs[limb]};
                    Pcmf::Vector3 target{Pcmf::Add(Pcmf::Scale(from.TargetAnkle, 1.0F - visualAlpha),
                                                   Pcmf::Scale(to.TargetAnkle, visualAlpha))};
                    // A linear target blend plus the render-rate follower below is smoother than a
                    // velocity-matched cubic here: when the tick target steps at a contact seam,
                    // the cubic's endpoint slopes overshoot the step instead of spreading it.
                    Pcmf::Quaternion foot{SlerpVisual(from.Foot, to.Foot, visualAlpha)};
                    // The clip's authored foot can step a hand's width at a contact seam: the
                    // swing target arrives faster than the leg can follow, and the sole point
                    // flips from toe to heel as the foot flattens. A render-rate follower spreads
                    // that step over several display frames. It changes only the visible pose;
                    // the tick target, the contact audit, and the plant state stay exact.
                    const bool visualWalk{loop.GetGroundingConfig().MaxTargetSpeedMps > 0.0F};
                    const float footFollow{1.0F -
                                           std::exp(-std::max(frameSeconds, 1.0e-5F) / (visualWalk ? 0.050F : 0.012F))};
                    const float ankleFollow{
                        1.0F - std::exp(-std::max(frameSeconds, 1.0e-5F) / (visualWalk ? 0.050F : 0.008F))};
                    if (!haveVisualFoot[limb])
                    {
                        visualAnkle[limb] = target;
                        visualFoot[limb] = foot;
                        haveVisualFoot[limb] = true;
                    }
                    else
                    {
                        visualAnkle[limb] = Pcmf::Add(Pcmf::Scale(visualAnkle[limb], 1.0F - ankleFollow),
                                                      Pcmf::Scale(target, ankleFollow));
                        visualFoot[limb] = SlerpVisual(visualFoot[limb], foot, footFollow);
                    }
                    target = visualAnkle[limb];
                    foot = visualFoot[limb];
                    visualTargets[limb] = target;
                    visualFeet[limb] = foot;
                    const Pcmf::Vector3 pole{
                        Pcmf::Add(Pcmf::Scale(from.Pole, 1.0F - visualAlpha), Pcmf::Scale(to.Pole, visualAlpha))};
                    const Pcmf::Vector3 side{Pcmf::Add(Pcmf::Scale(from.SideLock, 1.0F - visualAlpha),
                                                       Pcmf::Scale(to.SideLock, visualAlpha))};
                    float clampM{0.0F};
                    (void)Pcml::ContactGrounding::SolveVisualLeg(renderPose,
                                                                 loop.GetSkeleton(),
                                                                 limb,
                                                                 visualWorld,
                                                                 target,
                                                                 foot,
                                                                 pole,
                                                                 side,
                                                                 fallbackSide,
                                                                 maxReach,
                                                                 clampM);
                }
            }
            Pcmf::WorldPose renderWorld{};
            Pcmf::EvaluateFk(loop.GetSkeleton(), renderPose, renderBody, renderYaw, renderWorld);
            if (renderWorld.JointCount > 0U)
            {
                const std::uint32_t rootJoint{std::min(loop.GetSkeleton().RootJoint, renderWorld.JointCount - 1U)};
                renderRoot = renderWorld.Joints[rootJoint].Translation;
            }
            if (options.Trace && (gActiveLayer == Cbl::Demo::ShowcaseLayer::Physics) && haveCurrentGrounding &&
                havePreviousGrounding && (renderedFrames < 240))
            {
                const Pcmf::LimbChain& traceChain{loop.GetSkeleton().Limbs[0]};
                const Pcml::ContactLimbResult& traceLimb{currentGrounding.Limbs[0]};
                if (traceChain.AnkleJoint < renderWorld.JointCount)
                {
                    const Pcmf::Vector3& ankle{renderWorld.Joints[traceChain.AnkleJoint].Translation};
                    const Pcmf::Vector3& knee{renderWorld.Joints[traceChain.KneeJoint].Translation};
                    const Pcmf::Vector3& pelvis{renderWorld.Joints[loop.GetSkeleton().RootJoint].Translation};
                    const Pcmf::Vector3& spine{
                        renderWorld.Joints[std::min<std::uint32_t>(1U, renderWorld.JointCount - 1U)].Translation};
                    const Pcmf::Vector3& lastJoint{renderWorld.Joints[renderWorld.JointCount - 1U].Translation};
                    const Pcmf::Quaternion& drawnFoot{renderWorld.Joints[traceChain.AnkleJoint].Rotation};
                    const Pcmf::Quaternion& drawnSpine{
                        renderWorld.Joints[std::min<std::uint32_t>(1U, renderWorld.JointCount - 1U)].Rotation};
                    const Pcmf::Vector3 traceTarget{visualGrounding ? visualTargets[0] : traceLimb.TargetAnkle};
                    const Pcmf::Quaternion traceFoot{visualGrounding ? visualFeet[0] : traceLimb.Foot};
                    std::printf("render frame=%d tick=%llu a=%.3f body=(%.4f,%.4f,%.4f) "
                                "root=(%.4f,%.4f,%.4f) pelvis=(%.4f,%.4f,%.4f) "
                                "spine=(%.4f,%.4f,%.4f) lastJoint=(%.4f,%.4f,%.4f) "
                                "kneeL=(%.4f,%.4f,%.4f) ankleL=(%.4f,%.4f,%.4f) "
                                "targetCurL=(%.4f,%.4f,%.4f) targetVisL=(%.4f,%.4f,%.4f) "
                                "footTargetL=(%.3f,%.3f,%.3f,%.3f) "
                                "footDrawnL=(%.3f,%.3f,%.3f,%.3f) spineDrawn=(%.3f,%.3f,%.3f,%.3f) lockL=%.3f "
                                "reasonL=%u suctionL=%u anchL=%u contactL=%u swingL=%u blendL=%.2f "
                                "stanceL=%.2f gapL=%.3f anchorSlipL=%.3f lockSlipL=%.3f "
                                "vg=%d raw=%d/%d gnd=%d/%d ph=%d/%d\n",
                                renderedFrames,
                                static_cast<unsigned long long>(loop.GetTick()),
                                static_cast<double>(visualAlpha),
                                static_cast<double>(renderBody.X),
                                static_cast<double>(renderBody.Y),
                                static_cast<double>(renderBody.Z),
                                static_cast<double>(renderRoot.X),
                                static_cast<double>(renderRoot.Y),
                                static_cast<double>(renderRoot.Z),
                                static_cast<double>(pelvis.X),
                                static_cast<double>(pelvis.Y),
                                static_cast<double>(pelvis.Z),
                                static_cast<double>(spine.X),
                                static_cast<double>(spine.Y),
                                static_cast<double>(spine.Z),
                                static_cast<double>(lastJoint.X),
                                static_cast<double>(lastJoint.Y),
                                static_cast<double>(lastJoint.Z),
                                static_cast<double>(knee.X),
                                static_cast<double>(knee.Y),
                                static_cast<double>(knee.Z),
                                static_cast<double>(ankle.X),
                                static_cast<double>(ankle.Y),
                                static_cast<double>(ankle.Z),
                                static_cast<double>(traceLimb.TargetAnkle.X),
                                static_cast<double>(traceLimb.TargetAnkle.Y),
                                static_cast<double>(traceLimb.TargetAnkle.Z),
                                static_cast<double>(traceTarget.X),
                                static_cast<double>(traceTarget.Y),
                                static_cast<double>(traceTarget.Z),
                                static_cast<double>(traceFoot.X),
                                static_cast<double>(traceFoot.Y),
                                static_cast<double>(traceFoot.Z),
                                static_cast<double>(traceFoot.W),
                                static_cast<double>(drawnFoot.X),
                                static_cast<double>(drawnFoot.Y),
                                static_cast<double>(drawnFoot.Z),
                                static_cast<double>(drawnFoot.W),
                                static_cast<double>(drawnSpine.X),
                                static_cast<double>(drawnSpine.Y),
                                static_cast<double>(drawnSpine.Z),
                                static_cast<double>(drawnSpine.W),
                                static_cast<double>(traceLimb.LockWeight),
                                static_cast<unsigned int>(traceLimb.LockReleaseReason),
                                static_cast<unsigned int>(traceLimb.Suction),
                                static_cast<unsigned int>(traceLimb.Anchored),
                                static_cast<unsigned int>(traceLimb.Contact),
                                static_cast<unsigned int>(traceLimb.Swing),
                                static_cast<double>(traceLimb.Blend),
                                static_cast<double>(traceLimb.StanceWeight),
                                static_cast<double>(traceLimb.Gap),
                                static_cast<double>(traceLimb.AnchorSlipM),
                                static_cast<double>(traceLimb.LockSlipM),
                                visualGrounding ? 1 : 0,
                                havePreviousRaw ? 1 : 0,
                                haveCurrentRaw ? 1 : 0,
                                havePreviousGrounding ? 1 : 0,
                                haveCurrentGrounding ? 1 : 0,
                                havePreviousRawPhase ? 1 : 0,
                                haveCurrentRawPhase ? 1 : 0);
                }
            }
            {
                float renderFootBox{0.0F};
                for (std::uint32_t limb{0U}; limb < loop.GetSkeleton().LimbCount; ++limb)
                {
                    const Pcmf::LimbChain& chain{loop.GetSkeleton().Limbs[limb]};
                    const std::uint32_t ankleJoint{chain.AnkleJoint};
                    if (ankleJoint >= renderWorld.JointCount)
                    {
                        continue;
                    }
                    renderFootBox =
                        std::max(renderFootBox,
                                 MeasureRenderFootBox(loop.GetReferenceWorld(), chain, renderWorld.Joints[ankleJoint]));
                }
                if ((renderFootBox > 0.005F) && ((renderedFrames % 30) == 0))
                {
                    std::printf(
                        "render-footbox frame=%d pen=%.3f\n", renderedFrames, static_cast<double>(renderFootBox));
                }
            }
            // The pure-physics camera follows the terrain under the body on the endless flat,
            // slope, and stair windows, not the animated pelvis root. The authored pelvis
            // translation and the gait bob are motion of the character; following them moved the
            // whole world up and down every step. A target at a fixed stand height above the
            // surface keeps the ground steady and lets the bob read on the skin. The staircase
            // uses its macro line through the tread tops: following the step function itself
            // moved the camera one riser per tread and read as a jump at every edge. The finite
            // course keeps the body follow because it has no analytic ground height, and the
            // fused and animation layers keep their root follow.
            const bool followGround{(loop.GetConfig().KernelOnly != 0U) && (options.Terrain != 1U)};
            const Math::Vec3 bodyDemo{ToDemo(renderBody)};
            Math::Vec3 desiredTarget{bodyDemo.x, bodyDemo.y, bodyDemo.z + 0.20F + options.CameraTargetLift};
            if (followGround)
            {
                float groundZ{0.0F};
                if (options.Terrain == 2U)
                {
                    groundZ = Scene::InfiniteMacroHeight(Scene::InfiniteProfile::Slope, bodyDemo.x);
                }
                else if (options.Terrain == 3U)
                {
                    groundZ = Scene::InfiniteMacroHeight(Scene::InfiniteProfile::Stairs, bodyDemo.x);
                }
                desiredTarget.z = groundZ + loop.GetStandHeight() + 0.20F + options.CameraTargetLift;
            }
            else if (!loop.HasPoseOverride())
            {
                const Math::Vec3 rootDemo{ToDemo(renderRoot)};
                desiredTarget.x = rootDemo.x;
                desiredTarget.y = rootDemo.y;
                desiredTarget.z = rootDemo.z + 0.20F + options.CameraTargetLift;
            }
            if (gHasSmoothedCameraTarget == 0U)
            {
                gSmoothedCameraTarget = desiredTarget;
                gHasSmoothedCameraTarget = 1U;
            }
            else
            {
                // The camera is a render-frame filter. Using the fixed tick here made its time
                // constant depend on the display rate: at 240 Hz it followed every tick's body
                // bob, at 60 Hz it smoothed the same bob. The render delta keeps one wall-clock
                // response and one visible amount of smoothing on every display.
                const float alpha{1.0F - std::exp(-std::max(frameSeconds, 1.0e-5F) / 0.12F)};
                gSmoothedCameraTarget.x += (desiredTarget.x - gSmoothedCameraTarget.x) * alpha;
                gSmoothedCameraTarget.y += (desiredTarget.y - gSmoothedCameraTarget.y) * alpha;
                gSmoothedCameraTarget.z += (desiredTarget.z - gSmoothedCameraTarget.z) * alpha;
            }
            camera.SetTarget(gSmoothedCameraTarget);
            ualPreview->Update(renderPose);
            if (((renderedFrames % 30) == 0) || options.TraceAlign)
            {
                std::uint32_t worstJoint{0U};
                const float error{ualPreview->MeasureAlignment(renderWorld, renderRoot, renderYaw, worstJoint)};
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
            Pcml::GroundProbePose visibleProbes[Pcml::GroundProbeLimbCount][Pcml::GroundProbeCount]{};
            const bool haveVisibleProbes{loop.EvaluateGroundProbes(renderWorld, visibleProbes)};
            ualPreview->Render(renderRoot, renderYaw, viewProjection);
            draw.BeginFrame();
            draw.SetDepthTestEnabled(false);
            if (!options.HideDebug)
            {
                DrawSkeleton(draw, loop.GetSkeleton(), renderWorld);
                if (!gShowGroundProbes)
                {
                    DrawSolesAndFeet(draw, loop.GetSkeleton(), renderWorld);
                    DrawContactEvidence(draw, loop, loop.GetSkeleton(), renderWorld);
                }
                DrawPredictionAndFootholds(draw, loop);
                DrawBodyAndAim(draw, loop, renderBody, renderRoot, renderYaw);
            }
            draw.Submit(viewProjection);

            // A capture shows the live HUD unless --hide-ui asks for a clean frame.
            if ((options.ScreenshotPath != nullptr) && !options.HideUi)
            {
                showHud = true;
            }
            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplSDL3_NewFrame();
            // Keep ImGui's logical layout mapped to the real framebuffer on high-DPI displays.
            // The OpenGL viewport uses pixel size, so a missing framebuffer scale lays the UI
            // out at logical coordinates inside a larger framebuffer and leaves a pinned
            // right edge looking centered.
            int windowWidth{0};
            int windowHeight{0};
            int pixelWidth{0};
            int pixelHeight{0};
            if (SDL_GetWindowSize(window.GetHandle(), &windowWidth, &windowHeight) && (windowWidth > 0) &&
                (windowHeight > 0) && SDL_GetWindowSizeInPixels(window.GetHandle(), &pixelWidth, &pixelHeight) &&
                (pixelWidth > 0) && (pixelHeight > 0))
            {
                ImGui::GetIO().DisplayFramebufferScale =
                    ImVec2(static_cast<float>(pixelWidth) / static_cast<float>(windowWidth),
                           static_cast<float>(pixelHeight) / static_cast<float>(windowHeight));
            }
            ImGui::NewFrame();
            if (!options.HideDebug)
            {
                DrawSkeletonDots(loop.GetSkeleton(), renderWorld, viewProjection);
                if (gShowGroundProbes && haveVisibleProbes)
                {
                    DrawProbeOverlay(visibleProbes, viewProjection);
                }
            }
            if (!options.HideUi)
            {
                if (gActiveLayer == Cbl::Demo::ShowcaseLayer::Animation)
                {
                    if (showHud)
                    {
                        DrawPureAnimationPanel(loop, options.Terrain);
                    }
                }
                else
                {
                    if (!options.HideHud)
                    {
                        DrawHud(loop, showHud, static_cast<std::uint32_t>(renderedFrames));
                    }
                    DrawShowcasePanel(loop, options.Terrain);
                }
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
            const bool captureFrame{(options.CaptureFrame >= 0) && (renderedFrames >= options.CaptureFrame)};
            const bool finish{((options.FrameLimit > 0) && (renderedFrames >= options.FrameLimit)) || captureFrame};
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
            // A display rate that is not a multiple of the tick rate samples a 60 Hz simulation on a
            // 2/3-frame grid. Cap to a tick multiple (120 Hz default) so every tick spans the same
            // number of display frames; the deterministic capture path is exempt so --frames stays
            // one tick per frame.
            if (!deterministicCapture && !finish && (options.FrameCapHz > 0))
            {
                const std::uint64_t interval{
                    std::max<std::uint64_t>(static_cast<std::uint64_t>(1U),
                                            performanceFrequency / static_cast<std::uint64_t>(options.FrameCapHz))};
                nextFrameCounter += interval;
                const std::uint64_t now{SDL_GetPerformanceCounter()};
                if (now < nextFrameCounter)
                {
                    const std::uint64_t remaining{nextFrameCounter - now};
                    SDL_DelayPrecise((remaining * 1000000000ULL) / performanceFrequency);
                }
                else
                {
                    nextFrameCounter = now;
                }
            }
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
