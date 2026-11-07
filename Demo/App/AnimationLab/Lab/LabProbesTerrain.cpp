// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabProbesTerrain.cpp
 * @brief 测试地形与前向预测探针。
 *
 * 地形探针从 CourseLayout 的锚点进入，驱动真实 `TickLab()` 后按同一份布局断言
 * 位移、支撑面与坡度；预测探针检查查询轨迹的截断/贴墙/坡面跟随。
 */

#include <AnimationLab/Lab/LabInternal.h>
#include <AnimationLab/Lab/LabProbes.h>

#include <Demo/Kit/Scene/TestCourse.h>

#include <SDL3/SDL.h>
#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace Cbl::Demo::AnimationLab
{
    struct TerrainSegment
    {
        Math::Vec3 Start{};
        Math::Vec3 End{};
        float PeakY{0.0F};
        /** 单 tick 最大上升量；用于抓“一步瞬移上台”的回归。 */
        float MaxRisePerTick{0.0F};
        /** 显示层单脚竖直修正峰值；台阶上过大就是折膝抬脚。 */
        float MaxFootLift{0.0F};
        /** 支撑面法线的最小 Y 分量（即 cos 坡度）；平地恒为 1。 */
        float MinSupportNormalY{1.0F};
        /** 逐脚支撑面的最大高差；台阶与窄梁上两脚会落在不同表面。 */
        float MaxSupportHeightDelta{0.0F};
        std::uint32_t ElevatedTicks{0U};
        std::uint32_t SupportTicks{0U};
    };

    /** 把角色放到测试场入口，并让相机视线与控制帧朝向一致。 */
    void PlaceOnCourse(LabApp& InOutApp,
                       Scene::Camera& InOutCamera,
                       Math::Vec3 InEntry,
                       float InYaw,
                       const Options& InOptions) noexcept
    {
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Position = InEntry;
        InOutApp.Movement.Yaw = InYaw;
        InOutApp.Movement.ControlYaw = InYaw;
        InOutApp.Movement.ControlValid = true;
        InOutApp.Movement.LastViewYaw = InYaw;
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        // 轨道偏航是“眼睛相对目标”的方位，与视线方向差半圈再减 90°；这里反解成
        // 让 ViewYawOf(camera) 恰好等于入口朝向，控制帧因此不会被转向逻辑拧一下。
        InOutCamera.SetOrbitAngles(std::remainder(-1.5707963F - InYaw, 6.2831853F), 0.18F);
        InOutCamera.SetTarget(InEntry + Math::Vec3{0.0F, 1.0F, 0.0F});
        if (InOptions.MotionMatching && InOutApp.MotionMatchingReady)
        {
            // 换分区等于换初始状态：重启运行时，避免上一段选中的帧、支撑脚与过渡污染这一段。
            InOutApp.MotionMatchingReady =
                InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, InOptions.DiagonalClips));
            if (InOutApp.MotionMatchingReady)
            {
                (void)ConfigureContinuousLocomotion(InOutApp, InOptions.Continuous, false);
            }
        }
    }

    /**
     * @brief 从入口直行 InTicks 个 tick，采样高度与逐脚支撑面。
     *
     * 步长固定 1/60 s，不跟随 --fixed-dt：下面的 tick 数与门限是按 60 Hz 标定的，跟随
     * 用户步长会让同一个用例在慢步长下走不够距离、在快步长下冲过头，看起来像地形坏了。
     */
    [[nodiscard]] TerrainSegment RunTerrainSegment(LabApp& InOutApp,
                                                   Scene::Camera& InOutCamera,
                                                   const Options& InOptions,
                                                   const LabMoveConfig& InConfig,
                                                   Math::Vec3 InEntry,
                                                   float InYaw,
                                                   std::uint32_t InTicks,
                                                   bool InStrafeRight,
                                                   float InElevatedThreshold) noexcept
    {
        PlaceOnCourse(InOutApp, InOutCamera, InEntry, InYaw, InOptions);

        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        keys[SDL_SCANCODE_D] = InStrafeRight;

        TerrainSegment segment{};
        segment.Start = InOutApp.Movement.Position;
        segment.PeakY = segment.Start.y;
        float previousY{segment.Start.y};
        constexpr float FixedStep{1.0F / 60.0F};
        for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
        {
            TickLab(InOutApp,
                    InOutApp.Scene.GetCollision(),
                    InOutCamera,
                    keys.data(),
                    FixedStep,
                    InConfig,
                    InOptions.MotionMatching);
            if (!(InOptions.MotionMatching && InOutApp.MotionMatchingReady))
            {
                InOutApp.Player.Evaluate(InOutApp.JointMatrices);
            }
            const Math::Vec3 position{InOutApp.Movement.Position};
            InOutCamera.SetTarget({position.x, position.y + 1.0F, position.z});

            segment.PeakY = std::max(segment.PeakY, position.y);
            segment.MaxRisePerTick = std::max(segment.MaxRisePerTick, position.y - previousY);
            previousY = position.y;
            for (std::uint32_t foot{0U}; foot < InOutApp.GroundingDebug.FootCount; ++foot)
            {
                segment.MaxFootLift = std::max(segment.MaxFootLift, InOutApp.GroundingDebug.Lift[foot]);
            }
            if (position.y >= InElevatedThreshold)
            {
                ++segment.ElevatedTicks;
            }

            if (InOptions.MotionMatching && InOutApp.MotionMatchingReady && (InOutApp.MotionQuery.SupportCount > 0U))
            {
                float minNormalY{1.0F};
                float minHeight{std::numeric_limits<float>::max()};
                float maxHeight{std::numeric_limits<float>::lowest()};
                for (std::uint32_t index{0U}; index < InOutApp.MotionQuery.SupportCount; ++index)
                {
                    const Anim::SupportPlane& plane{InOutApp.MotionQuery.Supports[index]};
                    minNormalY = std::min(minNormalY, plane.Normal.Y);
                    minHeight = std::min(minHeight, plane.Point.Y);
                    maxHeight = std::max(maxHeight, plane.Point.Y);
                }
                segment.MinSupportNormalY = std::min(segment.MinSupportNormalY, minNormalY);
                if (InOutApp.MotionQuery.SupportCount > 1U)
                {
                    segment.MaxSupportHeightDelta = std::max(segment.MaxSupportHeightDelta, maxHeight - minHeight);
                }
                ++segment.SupportTicks;
            }
        }
        segment.End = InOutApp.Movement.Position;
        return segment;
    }

    /**
     * @brief 地形探针：逐分区驱动真实 TickLab，并按 CourseLayout 断言位移与支撑面。
     *
     * 覆盖墙（正面撞击 + 贴墙滑动）、低障碍（0.15/0.25 可上、0.45 阻挡）、楼梯（上行/下行/
     * 逐脚不同台面）、坡（12°/22°/32° 可走、50° 阻挡）、高台（上台 + 1.2 m 落差）与窄梁。
     */
    [[nodiscard]] bool RunTerrainProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        const Scene::CourseLayout& layout{Scene::GetCourseLayout()};
        const Scene::SceneCollision& collision{InOutApp.Scene.GetCollision()};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        const bool mmReady{InOptions.MotionMatching && InOutApp.MotionMatchingReady};
        Scene::Camera camera{};
        std::uint32_t failures{0U};

        const bool courseLoaded{(collision.GetBoxCount() >= 18U) && (collision.GetTriangleCount() >= 12U)};
        if (!courseLoaded)
        {
            ++failures;
        }
        std::printf("TERRAIN_COURSE boxes=%zu triangles=%zu groundHalf=%.0f loaded=%u\n",
                    collision.GetBoxCount(),
                    collision.GetTriangleCount(),
                    static_cast<double>(layout.GroundHalfSize),
                    courseLoaded ? 1U : 0U);

        // 墙：正面必须停在“墙面 - 半径”处；贴墙走 W+D 时 X 被挡住、Z 继续滑。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::Wall)};
            const float faceX{layout.WallMinX - moveConfig.RadiusMeters};
            const TerrainSegment frontal{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 420U, false, 0.05F)};
            const bool blocked{std::fabs(frontal.End.x - faceX) < 0.06F};
            const bool aligned{std::fabs(frontal.End.z - anchor.Entry.z) < 0.05F};
            const bool grounded{std::fabs(frontal.End.y) < 0.02F};
            const bool frontalPass{blocked && aligned && grounded};
            if (!frontalPass)
            {
                ++failures;
            }
            std::printf("TERRAIN wall faceX=%.2f endX=%.3f endZ=%.3f endY=%.3f blocked=%u aligned=%u grounded=%u %s\n",
                        static_cast<double>(faceX),
                        static_cast<double>(frontal.End.x),
                        static_cast<double>(frontal.End.z),
                        static_cast<double>(frontal.End.y),
                        blocked ? 1U : 0U,
                        aligned ? 1U : 0U,
                        grounded ? 1U : 0U,
                        frontalPass ? "PASS" : "FAIL");

            // 从墙前 1.5 m 起步：正面撞击的读数留给上一个用例，这里只看“X 停住、Z 继续滑”。
            const Math::Vec3 slideStart{layout.WallMinX - 1.5F, 0.0F, anchor.Entry.z};
            const TerrainSegment slide{
                RunTerrainSegment(InOutApp, camera, InOptions, moveConfig, slideStart, anchor.Yaw, 240U, true, 0.05F)};
            const float slideSpeed{
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
            const bool slideBlocked{std::fabs(slide.End.x - faceX) < 0.06F};
            const bool slid{(slide.End.z - slideStart.z) > 2.5F};
            const bool keptSpeed{slideSpeed > 0.6F};
            const bool slidePass{slideBlocked && slid && keptSpeed};
            if (!slidePass)
            {
                ++failures;
            }
            std::printf("TERRAIN wall_slide endX=%.3f dz=%.3f speed=%.2f blocked=%u slid=%u moving=%u %s\n",
                        static_cast<double>(slide.End.x),
                        static_cast<double>(slide.End.z - slideStart.z),
                        static_cast<double>(slideSpeed),
                        slideBlocked ? 1U : 0U,
                        slid ? 1U : 0U,
                        keptSpeed ? 1U : 0U,
                        slidePass ? "PASS" : "FAIL");
        }

        // 低障碍：0.15 / 0.25 m 两级要踩上去，0.45 m 一级按墙挡住。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::StepOver)};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 540U, false, 0.05F)};
            const float blockedX{layout.StepCenterX[2] - (layout.StepDepth * 0.5F) - moveConfig.RadiusMeters};
            // 第二块（0.25 m）是“上得去”的最高一级，峰值必须落在它的顶面高度附近。
            const bool climbed{(run.PeakY > (layout.StepHeight[1U] - 0.02F)) &&
                               (run.PeakY < (layout.StepHeight[1U] + 0.02F))};
            const bool blocked{std::fabs(run.End.x - blockedX) < 0.08F};
            const bool grounded{std::fabs(run.End.y) < 0.02F};
            const bool pass{climbed && blocked && grounded};
            if (!pass)
            {
                ++failures;
            }
            std::printf(
                "TERRAIN steps peakY=%.3f endX=%.3f expectedX=%.2f endY=%.3f climbed=%u blocked=%u grounded=%u %s\n",
                static_cast<double>(run.PeakY),
                static_cast<double>(run.End.x),
                static_cast<double>(blockedX),
                static_cast<double>(run.End.y),
                climbed ? 1U : 0U,
                blocked ? 1U : 0U,
                grounded ? 1U : 0U,
                pass ? "PASS" : "FAIL");
        }

        // 楼梯：上行到平台高度、下行回到地面；台阶上两脚应落在不同台面。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::Stairs)};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 600U, false, 0.30F)};
            const float top{layout.StairRise * static_cast<float>(layout.StairCount)};
            const float flightEndX{layout.StairStartX +
                                   ((static_cast<float>(layout.StairCount) * layout.StairTread) * 2.0F) +
                                   layout.StairLanding};
            const bool climbed{(run.PeakY > (top - 0.03F)) && (run.PeakY < (top + 0.03F))};
            const bool descended{(run.End.y < 0.05F) && (run.End.x > (flightEndX + 0.3F))};
            const bool split{!mmReady || (run.MaxSupportHeightDelta > 0.08F)};
            const bool noTeleport{run.MaxRisePerTick < (layout.StairRise + 0.02F)};
            // 台面高差交给根高度/支撑面；单脚抬脚超过 0.12 m 会把膝盖折成锐角。
            const bool liftOk{!mmReady || (run.MaxFootLift <= 0.12F)};
            const bool pass{climbed && descended && split && noTeleport && liftOk};
            if (!pass)
            {
                ++failures;
            }
            std::printf("TERRAIN stairs peakY=%.3f expectedY=%.3f endX=%.3f endY=%.3f feetSplit=%.3f maxRise=%.3f "
                        "maxFootLift=%.3f climbed=%u descended=%u split=%u noTeleport=%u liftOk=%u %s\n",
                        static_cast<double>(run.PeakY),
                        static_cast<double>(top),
                        static_cast<double>(run.End.x),
                        static_cast<double>(run.End.y),
                        static_cast<double>(run.MaxSupportHeightDelta),
                        static_cast<double>(run.MaxRisePerTick),
                        static_cast<double>(run.MaxFootLift),
                        climbed ? 1U : 0U,
                        descended ? 1U : 0U,
                        split ? 1U : 0U,
                        noTeleport ? 1U : 0U,
                        liftOk ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // 坡：12° / 22° / 32° 必须走到屋脊高度、下坡回到地面，支撑面法线等于 cos(坡度)；
        // 50° 对照坡必须被坡度门限挡在坡脚。
        for (const Scene::CourseSlope& slope : layout.Slopes)
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(slope.Zone)};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 420U, false, 0.05F)};
            const float expectedPeak{Scene::GetSlopePeakHeight(slope)};
            const float expectedNormal{std::cos(slope.AngleDegrees * 0.017453292F)};
            const bool unwalkable{slope.Zone == Scene::CourseZone::SlopeUnwalkable};
            bool pass{false};
            if (unwalkable)
            {
                const bool blocked{run.End.x <= (layout.SlopeStartX + 0.12F)};
                const bool flat{run.PeakY < 0.10F};
                pass = blocked && flat;
                if (!pass)
                {
                    ++failures;
                }
                std::printf("TERRAIN slope name=%s angle=%.0f endX=%.3f maxX=%.2f peakY=%.3f blocked=%u flat=%u %s\n",
                            slope.Name,
                            static_cast<double>(slope.AngleDegrees),
                            static_cast<double>(run.End.x),
                            static_cast<double>(layout.SlopeStartX + 0.12F),
                            static_cast<double>(run.PeakY),
                            blocked ? 1U : 0U,
                            flat ? 1U : 0U,
                            pass ? "PASS" : "FAIL");
            }
            else
            {
                const bool climbed{std::fabs(run.PeakY - expectedPeak) < 0.08F};
                const bool crossed{run.End.x > ((layout.SlopeStartX + (2.0F * slope.HalfLength)) - 0.10F)};
                const bool grounded{std::fabs(run.End.y) < 0.05F};
                const bool normalOk{!mmReady || (std::fabs(run.MinSupportNormalY - expectedNormal) < 0.06F)};
                pass = climbed && crossed && grounded && normalOk;
                if (!pass)
                {
                    ++failures;
                }
                std::printf("TERRAIN slope name=%s angle=%.0f peakY=%.3f expectedY=%.3f endX=%.3f endY=%.3f "
                            "normalY=%.3f expectedNormalY=%.3f climbed=%u crossed=%u grounded=%u normal=%u %s\n",
                            slope.Name,
                            static_cast<double>(slope.AngleDegrees),
                            static_cast<double>(run.PeakY),
                            static_cast<double>(expectedPeak),
                            static_cast<double>(run.End.x),
                            static_cast<double>(run.End.y),
                            static_cast<double>(run.MinSupportNormalY),
                            static_cast<double>(expectedNormal),
                            climbed ? 1U : 0U,
                            crossed ? 1U : 0U,
                            grounded ? 1U : 0U,
                            normalOk ? 1U : 0U,
                            pass ? "PASS" : "FAIL");
            }
        }

        // 坡体侧面墙：从 z 侧正面走向坡体，不能穿进渲染的竖直侧面；这条路径
        // 旧碰撞只有坡顶三角形，角色能从侧面走进去。
        {
            const Scene::CourseSlope& sideSlope{layout.Slopes[1U]};
            const float ridgeX{layout.SlopeStartX + sideSlope.HalfLength};
            const float sideZ{sideSlope.CenterZ + sideSlope.HalfWidth};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, {ridgeX, 0.0F, sideZ + 0.60F}, 3.1415927F, 90U, false, 0.05F)};
            const bool blocked{run.End.z >= (sideZ + moveConfig.RadiusMeters - 0.02F)};
            const bool pass{blocked};
            if (!pass)
            {
                ++failures;
            }
            std::printf("TERRAIN slopeSide name=%s angle=%.0f endZ=%.3f wallZ=%.3f minZ=%.3f blocked=%u %s\n",
                        sideSlope.Name,
                        static_cast<double>(sideSlope.AngleDegrees),
                        static_cast<double>(run.End.z),
                        static_cast<double>(sideZ),
                        static_cast<double>(sideZ + moveConfig.RadiusMeters - 0.02F),
                        blocked ? 1U : 0U,
                        pass ? "PASS" : "FAIL");

            // 已经嵌在侧墙里的恢复：Idle 也要被 push-out，下一帧不能再留在墙内。
            PlaceOnCourse(InOutApp, camera, {ridgeX, 0.0F, sideZ + 0.10F}, 3.1415927F, InOptions);
            std::array<bool, SDL_SCANCODE_COUNT> idleKeys{};
            for (std::uint32_t tick{0U}; tick < 30U; ++tick)
            {
                TickLab(InOutApp,
                        InOutApp.Scene.GetCollision(),
                        camera,
                        idleKeys.data(),
                        1.0F / 60.0F,
                        moveConfig,
                        InOptions.MotionMatching);
            }
            const bool recovered{InOutApp.Movement.Position.z >= (sideZ + moveConfig.RadiusMeters - 0.02F)};
            if (!recovered)
            {
                ++failures;
            }
            std::printf("TERRAIN slopeSideRecover endZ=%.3f minZ=%.3f recovered=%u %s\n",
                        static_cast<double>(InOutApp.Movement.Position.z),
                        static_cast<double>(sideZ + moveConfig.RadiusMeters - 0.02F),
                        recovered ? 1U : 0U,
                        recovered ? "PASS" : "FAIL");
        }

        // 高台：经台阶上台到 1.2 m，再从远边走出；落差按 MaxFallSpeed 分多 tick 下降。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::Platform)};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 660U, false, 0.30F)};
            const bool onPlatform{std::fabs(run.PeakY - layout.PlatformHeight) < 0.03F};
            const bool dropped{(run.End.y < 0.05F) && (run.End.x > (layout.PlatformMaxX + 0.5F))};
            const bool pass{onPlatform && dropped};
            if (!pass)
            {
                ++failures;
            }
            std::printf("TERRAIN platform peakY=%.3f expectedY=%.3f endX=%.3f endY=%.3f onPlatform=%u dropped=%u %s\n",
                        static_cast<double>(run.PeakY),
                        static_cast<double>(layout.PlatformHeight),
                        static_cast<double>(run.End.x),
                        static_cast<double>(run.End.y),
                        onPlatform ? 1U : 0U,
                        dropped ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // 窄梁：脚中心离开梁面就掉回地面；梁高 0.25 m 可跨上，走满一段仍应保持在梁上。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::Beam)};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 420U, false, 0.20F)};
            const bool onBeam{(run.PeakY > (layout.BeamHeight - 0.01F)) && (run.PeakY < (layout.BeamHeight + 0.02F))};
            const bool walking{(run.ElevatedTicks > 120U) && (run.End.y > (layout.BeamHeight - 0.05F))};
            const bool pass{onBeam && walking};
            if (!pass)
            {
                ++failures;
            }
            std::printf("TERRAIN beam peakY=%.3f endY=%.3f elevatedTicks=%u onBeam=%u walking=%u %s\n",
                        static_cast<double>(run.PeakY),
                        static_cast<double>(run.End.y),
                        run.ElevatedTicks,
                        onBeam ? 1U : 0U,
                        walking ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        const bool ok{failures == 0U};
        std::printf("TERRAIN_PROBE %s failures=%u mm=%u\n", ok ? "OK" : "FAIL", failures, mmReady ? 1U : 0U);
        return ok;
    }

    /** 一段预测探针的统计。 */
    struct PredictionSegment
    {
        std::uint32_t ContactTicks{0U};
        std::uint32_t HeadOnTicks{0U};
        std::uint32_t IdleFlagTicks{0U};
        std::uint32_t IdleClipTicks{0U};
        std::uint32_t WalkClipTicks{0U};
        float MinPredictedDistance{std::numeric_limits<float>::max()};
        float LastPredictedDistance{0.0F};
        float LastFreeDistance{0.0F};
        float LastExitSpeed{0.0F};
        float LastContactTime{-1.0F};
        float LastSampleTime{0.0F};
        float LastSampleHeight{0.0F};
        float MaxSampleHeight{-std::numeric_limits<float>::max()};
        /** 预测末段越过指定阻挡平面 X 的最大值（> 0 表示预测穿墙）。 */
        float MaxOvershoot{0.0F};
        bool LastHeadOnBlocked{false};
        Math::Vec3 End{};
    };

    /**
     * @brief 从入口按住 W（可选 +D）直行，逐 tick 采样预测轨迹的接触、速度与选中的片段。
     *
     * @param InBlockPlaneX 阻挡面 X；@c NaN 表示不检查“预测越过阻挡面”的穿透。
     */
    [[nodiscard]] PredictionSegment RunPredictionSegment(LabApp& InOutApp,
                                                         Scene::Camera& InOutCamera,
                                                         const Options& InOptions,
                                                         const LabMoveConfig& InConfig,
                                                         Math::Vec3 InEntry,
                                                         float InYaw,
                                                         std::uint32_t InTicks,
                                                         bool InStrafeRight,
                                                         float InBlockPlaneX) noexcept
    {
        PlaceOnCourse(InOutApp, InOutCamera, InEntry, InYaw, InOptions);
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        keys[SDL_SCANCODE_D] = InStrafeRight;

        PredictionSegment segment{};
        constexpr float FixedStep{1.0F / 60.0F};
        for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
        {
            TickLab(InOutApp,
                    InOutApp.Scene.GetCollision(),
                    InOutCamera,
                    keys.data(),
                    FixedStep,
                    InConfig,
                    InOptions.MotionMatching);
            if (!(InOptions.MotionMatching && InOutApp.MotionMatchingReady))
            {
                InOutApp.Player.Evaluate(InOutApp.JointMatrices);
            }

            const Anim::TrajectoryPredictionResult& prediction{InOutApp.LastPrediction};
            if (prediction.FirstContactTimeSeconds >= 0.0F)
            {
                ++segment.ContactTicks;
                segment.LastContactTime = prediction.FirstContactTimeSeconds;
            }
            if (prediction.HeadOnBlocked)
            {
                ++segment.HeadOnTicks;
            }
            if ((InOutApp.MotionQuery.Flags & Anim::MotionQueryFlagIdle) != 0U)
            {
                ++segment.IdleFlagTicks;
            }
            segment.MinPredictedDistance = std::min(segment.MinPredictedDistance, prediction.PredictedDistanceMeters);
            segment.LastPredictedDistance = prediction.PredictedDistanceMeters;
            segment.LastFreeDistance = prediction.FreeDistanceMeters;
            segment.LastExitSpeed = prediction.ExitSpeedMps;
            segment.LastHeadOnBlocked = prediction.HeadOnBlocked;
            segment.LastSampleTime = prediction.Samples[Anim::TrajectorySampleCount - 1U].Time;
            segment.LastSampleHeight = prediction.SampleHeights[Anim::TrajectorySampleCount - 1U];
            segment.MaxSampleHeight = std::max(segment.MaxSampleHeight, segment.LastSampleHeight);
            if (std::isfinite(InBlockPlaneX))
            {
                const Math::Vec3 last{prediction.Samples[Anim::TrajectorySampleCount - 1U].Position.X,
                                      0.0F,
                                      prediction.Samples[Anim::TrajectorySampleCount - 1U].Position.Y};
                const Math::Vec3 world{RotateY(last, InOutApp.Movement.Yaw)};
                const float predictedX{InOutApp.Movement.Position.x + world.x};
                segment.MaxOvershoot = std::max(segment.MaxOvershoot, predictedX - InBlockPlaneX);
            }

            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const Anim::MotionReport& report{InOutApp.MotionReport};
            if (report.SelectedClip < database.Clips.size())
            {
                const std::string& name{database.Clips[report.SelectedClip].Name};
                if (name.find("Idle") != std::string::npos)
                {
                    ++segment.IdleClipTicks;
                }
                else if (name.find("Walk") != std::string::npos)
                {
                    ++segment.WalkClipTicks;
                }
            }

            const Math::Vec3 position{InOutApp.Movement.Position};
            InOutCamera.SetTarget({position.x, position.y + 1.0F, position.z});
            segment.End = position;
        }
        return segment;
    }

    /**
     * @brief 预测探针：1.2 s 前向可视距离、墙面截断、贴墙滑动与 0.45 m 台阶阻挡。
     *
     * 走真实 TickLab，因此同时验证宿主查询、Animation/Trajectory.h 与运行时 Idle 切换。
     */
    [[nodiscard]] bool RunPredictionProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        const Scene::CourseLayout& layout{Scene::GetCourseLayout()};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        Scene::Camera camera{};
        std::uint32_t failures{0U};
        const bool mmReady{InOptions.MotionMatching && InOutApp.MotionMatchingReady};
        if (!mmReady)
        {
            std::printf("PREDICTION_PROBE FAIL motion matching not ready\n");
            return false;
        }

        constexpr float HalfPi{1.5707963267948966F};
        constexpr float Tolerance{0.03F};
        const float faceX{layout.WallMinX - moveConfig.RadiusMeters};
        const float noPlane{std::numeric_limits<float>::quiet_NaN()};

        // 开阔地：末端采样必须仍到 1.2 s，且 1.2 s 的可见距离明显超过旧 0.6 s 契约。
        {
            const PredictionSegment run{RunPredictionSegment(
                InOutApp, camera, InOptions, moveConfig, Math::Vec3{0.0F, 0.0F, 0.0F}, 0.0F, 90U, false, noPlane)};
            const bool timeOk{std::fabs(run.LastSampleTime - 1.2F) < 1.0e-4F};
            const bool reachOk{run.LastPredictedDistance > 1.25F};
            const bool freeOk{(run.ContactTicks == 0U) && !run.LastHeadOnBlocked};
            const bool pass{timeOk && reachOk && freeOk};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION free lastTime=%.2f predicted=%.3f contact=%u headOn=%u %s\n",
                        static_cast<double>(run.LastSampleTime),
                        static_cast<double>(run.LastPredictedDistance),
                        run.ContactTicks,
                        run.LastHeadOnBlocked ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // 墙面：预测被截面截断（不穿墙），贴住后仅允许 Idle，不再贴墙原地踏步。
        {
            const PredictionSegment run{RunPredictionSegment(InOutApp,
                                                             camera,
                                                             InOptions,
                                                             moveConfig,
                                                             Math::Vec3{layout.WallMinX - 1.2F, 0.0F, -14.0F},
                                                             HalfPi,
                                                             150U,
                                                             false,
                                                             faceX)};
            const bool blocked{run.LastHeadOnBlocked};
            const bool distanceOk{run.MinPredictedDistance < 0.10F};
            const bool overshootOk{run.MaxOvershoot < Tolerance};
            const bool idleOk{run.IdleFlagTicks > 20U};
            const bool clipOk{run.IdleClipTicks > 10U};
            const bool stopped{std::fabs(run.End.x - faceX) < 0.08F};
            const bool pass{blocked && distanceOk && overshootOk && idleOk && clipOk && stopped};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION wall predicted=%.3f free=%.3f contact=%u headOn=%u overshoot=%.3f "
                        "idleFlag=%u idleClip=%u endX=%.3f faceX=%.2f %s\n",
                        static_cast<double>(run.LastPredictedDistance),
                        static_cast<double>(run.LastFreeDistance),
                        run.ContactTicks,
                        run.LastHeadOnBlocked ? 1U : 0U,
                        static_cast<double>(run.MaxOvershoot),
                        run.IdleFlagTicks,
                        run.IdleClipTicks,
                        static_cast<double>(run.End.x),
                        static_cast<double>(faceX),
                        pass ? "PASS" : "FAIL");
        }

        // 贴墙滑动：预测末端仍有切向速度，查询保持 Walk，不触发 Idle。
        {
            const PredictionSegment run{RunPredictionSegment(InOutApp,
                                                             camera,
                                                             InOptions,
                                                             moveConfig,
                                                             Math::Vec3{layout.WallMinX - 1.5F, 0.0F, -14.0F},
                                                             HalfPi,
                                                             180U,
                                                             true,
                                                             faceX)};
            const bool contact{run.ContactTicks > 30U};
            const bool moving{!run.LastHeadOnBlocked && (run.LastExitSpeed > 0.40F)};
            const bool walked{run.WalkClipTicks > 60U};
            const bool slid{std::fabs(run.End.z + 14.0F) > 0.80F};
            const bool overshootOk{run.MaxOvershoot < 0.05F};
            const bool pass{contact && moving && walked && slid && overshootOk};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION slide contact=%u headOn=%u exit=%.2f walk=%u dz=%.2f overshoot=%.3f %s\n",
                        run.ContactTicks,
                        run.LastHeadOnBlocked ? 1U : 0U,
                        static_cast<double>(run.LastExitSpeed),
                        run.WalkClipTicks,
                        static_cast<double>(run.End.z + 14.0F),
                        static_cast<double>(run.MaxOvershoot),
                        pass ? "PASS" : "FAIL");
        }

        // 低台阶不挡预测；0.45 m 台阶按墙截断。
        {
            const float stepFaceX{layout.StepCenterX[2U] - (layout.StepDepth * 0.5F) - moveConfig.RadiusMeters};
            const PredictionSegment low{RunPredictionSegment(InOutApp,
                                                             camera,
                                                             InOptions,
                                                             moveConfig,
                                                             Math::Vec3{9.8F, 0.0F, layout.StepCenterZ},
                                                             HalfPi,
                                                             90U,
                                                             false,
                                                             noPlane)};
            const PredictionSegment high{RunPredictionSegment(InOutApp,
                                                              camera,
                                                              InOptions,
                                                              moveConfig,
                                                              Math::Vec3{stepFaceX - 0.9F, 0.0F, layout.StepCenterZ},
                                                              HalfPi,
                                                              150U,
                                                              false,
                                                              stepFaceX)};
            const bool lowPass{(low.ContactTicks == 0U) && !low.LastHeadOnBlocked};
            const bool highBlocked{high.LastHeadOnBlocked};
            const bool highDistance{high.MinPredictedDistance < 0.10F};
            const bool highOvershoot{high.MaxOvershoot < Tolerance};
            const bool highStopped{std::fabs(high.End.x - stepFaceX) < 0.08F};
            const bool pass{lowPass && highBlocked && highDistance && highOvershoot && highStopped};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION steps lowContact=%u highHeadOn=%u highPredicted=%.3f overshoot=%.3f "
                        "endX=%.3f faceX=%.2f %s\n",
                        low.ContactTicks,
                        high.LastHeadOnBlocked ? 1U : 0U,
                        static_cast<double>(high.LastPredictedDistance),
                        static_cast<double>(high.MaxOvershoot),
                        static_cast<double>(high.End.x),
                        static_cast<double>(stepFaceX),
                        pass ? "PASS" : "FAIL");
        }

        // 斜坡：50° 不可行走必须在坡脚截断预测；12° 可行走要跟着地面抬升，不能穿进坡体。
        {
            const Scene::CourseSlope& steep{layout.Slopes[3U]};
            const PredictionSegment blocked{RunPredictionSegment(InOutApp,
                                                                 camera,
                                                                 InOptions,
                                                                 moveConfig,
                                                                 Math::Vec3{4.0F, 0.0F, steep.CenterZ},
                                                                 HalfPi,
                                                                 240U,
                                                                 false,
                                                                 layout.SlopeStartX)};
            const bool contact{blocked.ContactTicks > 20U};
            const bool blockedOk{blocked.LastHeadOnBlocked};
            const bool distanceOk{blocked.MinPredictedDistance < 0.10F};
            const bool overshootOk{blocked.MaxOvershoot < 0.05F};
            const bool idleOk{blocked.IdleFlagTicks > 10U};
            const bool footOk{blocked.End.x <= (layout.SlopeStartX + 0.12F)};
            // 移动壳的前缘探针按半径提前停：中心应留在坡脚前，胶囊前半不插进坡面。
            const bool standoffOk{blocked.End.x <= (layout.SlopeStartX - 0.15F)};
            const bool pass{contact && blockedOk && distanceOk && overshootOk && idleOk && footOk && standoffOk};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION slope50 contact=%u headOn=%u predicted=%.3f overshoot=%.3f idle=%u "
                        "endX=%.3f slopeX=%.2f %s\n",
                        blocked.ContactTicks,
                        blocked.LastHeadOnBlocked ? 1U : 0U,
                        static_cast<double>(blocked.LastPredictedDistance),
                        static_cast<double>(blocked.MaxOvershoot),
                        blocked.IdleFlagTicks,
                        static_cast<double>(blocked.End.x),
                        static_cast<double>(layout.SlopeStartX),
                        pass ? "PASS" : "FAIL");

            const Scene::CourseSlope& gentle{layout.Slopes[0U]};
            const PredictionSegment climb{RunPredictionSegment(InOutApp,
                                                               camera,
                                                               InOptions,
                                                               moveConfig,
                                                               Math::Vec3{4.0F, 0.0F, gentle.CenterZ},
                                                               HalfPi,
                                                               240U,
                                                               false,
                                                               noPlane)};
            const bool freeContact{climb.ContactTicks == 0U};
            const bool notBlocked{!climb.LastHeadOnBlocked};
            const bool lifted{climb.MaxSampleHeight > 0.40F};
            const bool climbed{climb.End.x > (layout.SlopeStartX + 1.0F)};
            const bool climbPass{freeContact && notBlocked && lifted && climbed};
            if (!climbPass)
            {
                ++failures;
            }
            std::printf("PREDICTION slope12 contact=%u headOn=%u endX=%.3f sampleH=%.2f %s\n",
                        climb.ContactTicks,
                        climb.LastHeadOnBlocked ? 1U : 0U,
                        static_cast<double>(climb.End.x),
                        static_cast<double>(climb.MaxSampleHeight),
                        climbPass ? "PASS" : "FAIL");
        }

        // 坡体侧面：从 -Z 侧走进 12° 坡的侧缘（避开相邻坡带），前缘探针必须把中心
        // 挡在侧缘外，而不是穿进去。坡顶在该 x 处高于台阶高，但法线仍是可行走坡。
        {
            const Scene::CourseSlope& slope{layout.Slopes[0U]};
            const float sideZ{slope.CenterZ - slope.HalfWidth};
            const PredictionSegment run{RunPredictionSegment(InOutApp,
                                                             camera,
                                                             InOptions,
                                                             moveConfig,
                                                             Math::Vec3{layout.SlopeStartX + 2.0F, 0.0F, sideZ - 0.50F},
                                                             0.0F,
                                                             240U,
                                                             false,
                                                             noPlane)};
            const bool contact{run.ContactTicks > 20U};
            const bool blocked{run.LastHeadOnBlocked};
            const bool stopped{(run.End.z < (sideZ - 0.15F)) && (run.End.z > (sideZ - 0.50F))};
            const bool idle{run.IdleFlagTicks > 10U};
            const bool pass{contact && blocked && stopped && idle};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION slope_side contact=%u headOn=%u endZ=%.3f sideZ=%.2f idle=%u %s\n",
                        run.ContactTicks,
                        run.LastHeadOnBlocked ? 1U : 0U,
                        static_cast<double>(run.End.z),
                        static_cast<double>(sideZ),
                        run.IdleFlagTicks,
                        pass ? "PASS" : "FAIL");
        }

        // 转向曲线：先按住 W 建立速度，再切到纯侧移 A。预测应在切换后弯向新目标，
        // 而不是继续沿原速度画直线；直行段作为近零曲率基线。
        {
            PlaceOnCourse(InOutApp, camera, Math::Vec3{0.0F, 0.0F, 0.0F}, 0.0F, InOptions);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_W] = true;
            constexpr float FixedStep{1.0F / 60.0F};
            const auto curvatureOf = [](const Anim::TrajectoryPredictionResult& InPrediction) noexcept
            {
                const Anim::TrajectorySample& first{InPrediction.Samples[0U]};
                const Anim::TrajectorySample& last{InPrediction.Samples[Anim::TrajectorySampleCount - 1U]};
                const Anim::TrajectorySample& previous{InPrediction.Samples[Anim::TrajectorySampleCount - 2U]};
                const float ax{first.Position.X};
                const float az{first.Position.Y};
                const float bx{last.Position.X - previous.Position.X};
                const float bz{last.Position.Y - previous.Position.Y};
                const float aLength{std::sqrt((ax * ax) + (az * az))};
                const float bLength{std::sqrt((bx * bx) + (bz * bz))};
                if ((aLength < 1.0e-4F) || (bLength < 1.0e-4F))
                {
                    return 0.0F;
                }
                const float cross{(ax * bz) - (az * bx)};
                const float dot{(ax * bx) + (az * bz)};
                return std::fabs(std::atan2(cross, dot));
            };
            float baseline{0.0F};
            float peak{0.0F};
            for (std::uint32_t tick{0U}; tick < 60U; ++tick)
            {
                TickLab(InOutApp,
                        InOutApp.Scene.GetCollision(),
                        camera,
                        keys.data(),
                        FixedStep,
                        moveConfig,
                        InOptions.MotionMatching);
                baseline = std::max(baseline, curvatureOf(InOutApp.LastPrediction));
            }
            keys[SDL_SCANCODE_W] = false;
            keys[SDL_SCANCODE_A] = true;
            for (std::uint32_t tick{0U}; tick < 30U; ++tick)
            {
                TickLab(InOutApp,
                        InOutApp.Scene.GetCollision(),
                        camera,
                        keys.data(),
                        FixedStep,
                        moveConfig,
                        InOptions.MotionMatching);
                peak = std::max(peak, curvatureOf(InOutApp.LastPrediction));
            }
            const bool baselineOk{baseline < 0.05F};
            const bool curved{peak > 0.20F};
            const bool pass{baselineOk && curved};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION curve baseline=%.3f peak=%.3f %s\n",
                        static_cast<double>(baseline),
                        static_cast<double>(peak),
                        pass ? "PASS" : "FAIL");
        }

        const bool ok{failures == 0U};
        std::printf("PREDICTION_PROBE %s failures=%u\n", ok ? "OK" : "FAIL", failures);
        return ok;
    }

    /**
     * @brief 让 --spawn 落在地形表面上。
     *
     * 直接写 y=0 会把角色放进台阶、高台或坡体内部：地面吸附只接受台阶高以内的抬升，
     * 落在高台里时角色会卡在几何内部，截图上什么也看不到。
     */
}  // namespace Cbl::Demo::AnimationLab
