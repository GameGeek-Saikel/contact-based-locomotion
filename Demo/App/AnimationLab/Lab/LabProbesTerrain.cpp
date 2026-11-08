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
#include <cstdlib>
#include <cstring>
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
        /** 支撑相单脚抬升峰值：支撑中途弹脚会把它顶高。 */
        float MaxStanceLift{0.0F};
        /** 支撑相最低接触点相对自己支撑面的净空：正=悬空，负=穿透。 */
        float MaxStanceFloat{0.0F};
        float MinStanceClearance{0.0F};
        double TotalStanceFloat{0.0};
        std::uint32_t StanceSamples{0U};
        /** 角色**可见**高度的单 tick 最大变化：胶囊竖向位移 + 显示根位移。 */
        float MaxBodyStep{0.0F};
        /** 重基生效的那几帧里可见高度的单 tick 最大变化：超过它就是“抵消没跟上”。 */
        float MaxRebaseBodyStep{0.0F};
        /** 脚在**世界空间**的单 tick 最大位移：胶囊 + 显示根 + 单脚修正的合成。 */
        float MaxFootStep{0.0F};
        std::uint32_t MaxFootStepTick{0U};
        std::uint32_t MaxFootStepIndex{0U};
        std::uint32_t MaxRebaseBodyStepTick{0U};
        /** 显示姿态里最弯的那条腿的伸直比（|踝−髋| / 大腿+小腿）；越小膝盖越折。 */
        float MinLegRatio{1.0F};
        /** 坡面脚掌朝向权重的峰值；坡上一直为 0 说明脚掌没跟着坡面转。 */
        float MaxPitchWeight{0.0F};
        /** 支撑相残差超过 4 cm 的帧数；用它抓“脚一直悬着/插着”。 */
        std::uint32_t StanceBadFrames{0U};
        /** 支撑面法线的最小 Y 分量（即 cos 坡度）；平地恒为 1。 */
        float MinSupportNormalY{1.0F};
        /** 逐脚支撑面的最大高差；台阶与窄梁上两脚会落在不同表面。 */
        float MaxSupportHeightDelta{0.0F};
        std::uint32_t ElevatedTicks{0U};
        std::uint32_t SupportTicks{0U};
        /** 结束时播放的片段；用来断言“被挡住后确实回到 Idle”。 */
        const char* EndClip{"?"};
        std::uint32_t IdleTicks{0U};
        std::uint32_t WalkTicks{0U};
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
        InOutApp.LastPrediction = Anim::TrajectoryPredictionResult{};
        InOutApp.LastPredictionFresh = false;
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
        float previousRoot{InOutApp.GroundingDebug.RootOffset};
        float previousBodyY{InOutApp.Movement.Position.y};
        std::array<float, Anim::MaxFeet> previousFoot{};
        std::array<bool, Anim::MaxFeet> previousFootValid{};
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
            const char* clipName{CurrentClipName(InOutApp)};
            segment.EndClip = clipName;
            if (std::strstr(clipName, "Idle") != nullptr)
            {
                ++segment.IdleTicks;
            }
            else if ((std::strstr(clipName, "Walk") != nullptr) || (std::strstr(clipName, "Jog") != nullptr))
            {
                ++segment.WalkTicks;
            }

            segment.PeakY = std::max(segment.PeakY, position.y);
            segment.MaxRisePerTick = std::max(segment.MaxRisePerTick, position.y - previousY);
            previousY = position.y;
            if (position.y >= InElevatedThreshold)
            {
                ++segment.ElevatedTicks;
            }

            // 接地质量：只看显示层的最终数值。支撑相的脚必须在自己的支撑面上；
            // 可见高度（胶囊 + 显示根）的单 tick 变化用来抓跨级瞬移没被抵消。
            const FootGroundingDebug& ground{InOutApp.GroundingDebug};
            // 显示根抵消胶囊的台阶瞬移：可见高度 = 胶囊高度 + 显示根偏移，两者一起看。
            const float bodyStep{(position.y - previousBodyY) + (ground.RootOffset - previousRoot)};
            segment.MaxBodyStep = std::max(segment.MaxBodyStep, std::fabs(bodyStep));
            if ((ground.RootTarget < -0.05F) && (std::fabs(bodyStep) > segment.MaxRebaseBodyStep))
            {
                segment.MaxRebaseBodyStep = std::fabs(bodyStep);
                segment.MaxRebaseBodyStepTick = tick;
            }
            previousBodyY = position.y;
            previousRoot = ground.RootOffset;
            for (std::uint32_t foot{0U}; foot < ground.FootCount; ++foot)
            {
                segment.MaxFootLift = std::max(segment.MaxFootLift, ground.Lift[foot]);
                segment.MaxPitchWeight = std::max(segment.MaxPitchWeight, ground.PitchWeight[foot]);
                // 脚的世界位移同样要扣掉胶囊与显示根的瞬移，剩下的才是玩家看到的脚动。
                const float footY{position.y + ground.RootOffset + ground.Lift[foot]};
                if (previousFootValid[foot] && (std::fabs(footY - previousFoot[foot]) > segment.MaxFootStep))
                {
                    segment.MaxFootStep = std::fabs(footY - previousFoot[foot]);
                    segment.MaxFootStepTick = tick;
                    segment.MaxFootStepIndex = foot;
                }
                previousFoot[foot] = footY;
                previousFootValid[foot] = true;

                if ((ground.Phase[foot] != FootGroundingPhase::Stance) ||
                    !HasFlag(ground.Flags[foot], FootGroundingFlag::HasSurface))
                {
                    continue;
                }
                segment.MaxStanceLift = std::max(segment.MaxStanceLift, ground.Lift[foot]);
                segment.MaxStanceFloat = std::max(segment.MaxStanceFloat, ground.Clearance[foot]);
                segment.MinStanceClearance = std::min(segment.MinStanceClearance, ground.Clearance[foot]);
                segment.TotalStanceFloat += static_cast<double>(ground.Clearance[foot]);
                ++segment.StanceSamples;
                if (std::fabs(ground.Clearance[foot]) > 0.04F)
                {
                    ++segment.StanceBadFrames;
                }
            }

            // 折膝门禁：抬脚修正不能把膝盖折死。伸直比 = 髋到踝的距离 / 两段腿长之和。
            if (InOutApp.MotionMatchingReady)
            {
                const Anim::Pose& display{InOutApp.DisplayPose};
                const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
                if (display.IsValid(skeleton.Joints.size()))
                {
                    for (const Anim::FootDefinition& definition : skeleton.Feet)
                    {
                        if (!skeleton.IsFootValid(definition))
                        {
                            continue;
                        }
                        const Anim::Vec3 hip{display.JointPosition(definition.Hip)};
                        const Anim::Vec3 knee{display.JointPosition(definition.Knee)};
                        const Anim::Vec3 ankle{display.JointPosition(definition.Ankle)};
                        const float lengths{Anim::Length(knee - hip) + Anim::Length(ankle - knee)};
                        if (lengths > 1.0e-4F)
                        {
                            segment.MinLegRatio = std::min(segment.MinLegRatio, Anim::Length(ankle - hip) / lengths);
                        }
                    }
                }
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

    /** @return 支撑相脚的平均悬空量；没有样本时为 0。 */
    [[nodiscard]] float GroundMeanStanceFloat(const TerrainSegment& InSegment) noexcept
    {
        return (InSegment.StanceSamples > 0U)
                   ? static_cast<float>(InSegment.TotalStanceFloat / static_cast<double>(InSegment.StanceSamples))
                   : 0.0F;
    }

    /** @return 支撑相残差超过 4 cm 的帧占比。 */
    [[nodiscard]] float GroundStanceBadRatio(const TerrainSegment& InSegment) noexcept
    {
        return (InSegment.StanceSamples > 0U)
                   ? (static_cast<float>(InSegment.StanceBadFrames) / static_cast<float>(InSegment.StanceSamples))
                   : 0.0F;
    }

    /**
     * @return 支撑脚是否都贴在自己的支撑面上。
     *
     * 只要求“绝大多数帧贴地、残差有界”，不要求单帧零误差：跨上台阶的那一帧两只脚确实
     * 分处两级踏面，根只能满足其中一只，另一只会在 2–4 tick 内被抬脚 IK 拉回；摆动脚
     * 穿过立面也属于同一类瞬时残差。旧实现的支撑脚有 58% 的帧悬空 2 cm 以上、35% 悬空
     * 5 cm 以上，会被下面两条门禁直接挡住。
     */
    /**
     * @return 支撑脚是否都贴在自己的支撑面上。
     *
     * 只要求“绝大多数帧贴地、残差有界”，不要求单帧零误差：跨级那一帧两只脚确实分处两
     * 层面，根只能满足一只；32° 坡上后脚位于身体侧后方 0.3 m、地面比身体低 0.19 m，
     * 腿长在这个距离上本来就够不着，后脚离地几厘米属于收步。旧实现的支撑脚有 58% 的帧
     * 悬空 2 cm 以上、35% 悬空 5 cm 以上，会被这里直接挡住。
     */
    [[nodiscard]] bool GroundContactOk(const TerrainSegment& InSegment) noexcept
    {
        // 单帧残差的上限是一级台阶（0.15 m）：跨级那一帧两只脚分处两层面，根只能选一层。
        return (InSegment.StanceSamples > 0U) && (GroundStanceBadRatio(InSegment) <= 0.15F) &&
               (InSegment.MaxStanceFloat <= 0.15F) && (InSegment.MinStanceClearance >= -0.15F);
    }

    /**
     * @return 可见运动是否连续。
     *
     * 显示根与单脚修正都可以在单帧内抵消一次胶囊跨级（各自会到 0.2 m）；玩家看到的是
     * “胶囊 + 显示根 + 单脚修正”的合成高度，它才必须连续。只要该帧真的在做重基
     * （@c FootGroundingDebug::RootTarget < -0.05），合成位移就不能超过 6 cm。
     */
    [[nodiscard]] bool GroundMotionOk(const TerrainSegment& InSegment) noexcept
    {
        return (InSegment.MaxRebaseBodyStep <= 0.06F);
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
            const bool idle{std::strstr(frontal.EndClip, "Idle") != nullptr};
            const bool frontalPass{blocked && aligned && grounded && idle};
            if (!frontalPass)
            {
                ++failures;
            }
            std::printf("TERRAIN wall faceX=%.2f endX=%.3f endZ=%.3f endY=%.3f blocked=%u aligned=%u grounded=%u "
                        "idle=%u %s\n",
                        static_cast<double>(faceX),
                        static_cast<double>(frontal.End.x),
                        static_cast<double>(frontal.End.z),
                        static_cast<double>(frontal.End.y),
                        blocked ? 1U : 0U,
                        aligned ? 1U : 0U,
                        grounded ? 1U : 0U,
                        idle ? 1U : 0U,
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
            const bool contact{!mmReady || GroundContactOk(run)};
            const bool smooth{!mmReady || GroundMotionOk(run)};
            const bool pass{climbed && blocked && grounded && contact && smooth};
            if (!pass)
            {
                ++failures;
            }
            std::printf("TERRAIN steps peakY=%.3f endX=%.3f expectedX=%.2f endY=%.3f climbed=%u blocked=%u grounded=%u "
                        "stanceFloat=%.3f/%+.3f bad=%.2f stanceLift=%.3f bodyStep=%.3f footStep=%.3f "
                        "contact=%u smooth=%u %s\n",
                        static_cast<double>(run.PeakY),
                        static_cast<double>(run.End.x),
                        static_cast<double>(blockedX),
                        static_cast<double>(run.End.y),
                        climbed ? 1U : 0U,
                        blocked ? 1U : 0U,
                        grounded ? 1U : 0U,
                        static_cast<double>(GroundMeanStanceFloat(run)),
                        static_cast<double>(run.MinStanceClearance),
                        static_cast<double>(GroundStanceBadRatio(run)),
                        static_cast<double>(run.MaxStanceLift),
                        static_cast<double>(run.MaxBodyStep),
                        static_cast<double>(run.MaxFootStep),
                        contact ? 1U : 0U,
                        smooth ? 1U : 0U,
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
            // 台面高差交给根高度/支撑面。台阶要求：支撑脚贴在自己的踏面上（不悬空、
            // 不穿模）、支撑中途不弹脚、根与单脚修正不瞬移；摆动脚可以抬一整级。
            const bool contact{!mmReady || GroundContactOk(run)};
            const bool smooth{!mmReady || GroundMotionOk(run)};
            // 抬脚上限不再按旧版的 0.12 m：根重基之后支撑脚也可能需要抬一级台阶。真正要
            // 保住的是 knee 不折死（legRatio）与修正不瞬移（smooth）。
            const bool liftOk{
                !mmReady || ((run.MaxStanceLift <= 0.25F) && (run.MaxFootLift <= 0.25F) && (run.MinLegRatio >= 0.60F))};
            const bool pass{climbed && descended && split && noTeleport && liftOk && contact && smooth};
            if (!pass)
            {
                ++failures;
            }
            std::printf("TERRAIN stairs peakY=%.3f expectedY=%.3f endX=%.3f endY=%.3f feetSplit=%.3f maxRise=%.3f "
                        "maxFootLift=%.3f stanceLift=%.3f stanceFloat=%.3f/%.3f bad=%.2f bodyStep=%.3f "
                        "rebaseStep=%.3f@%u footStep=%.3f@%u/%u legRatio=%.2f climbed=%u descended=%u split=%u "
                        "noTeleport=%u liftOk=%u contact=%u smooth=%u %s\n",
                        static_cast<double>(run.PeakY),
                        static_cast<double>(top),
                        static_cast<double>(run.End.x),
                        static_cast<double>(run.End.y),
                        static_cast<double>(run.MaxSupportHeightDelta),
                        static_cast<double>(run.MaxRisePerTick),
                        static_cast<double>(run.MaxFootLift),
                        static_cast<double>(run.MaxStanceLift),
                        static_cast<double>(GroundMeanStanceFloat(run)),
                        static_cast<double>(run.MaxStanceFloat),
                        static_cast<double>(GroundStanceBadRatio(run)),
                        static_cast<double>(run.MaxBodyStep),
                        static_cast<double>(run.MaxRebaseBodyStep),
                        run.MaxRebaseBodyStepTick,
                        static_cast<double>(run.MaxFootStep),
                        run.MaxFootStepTick,
                        run.MaxFootStepIndex,
                        static_cast<double>(run.MinLegRatio),
                        climbed ? 1U : 0U,
                        descended ? 1U : 0U,
                        split ? 1U : 0U,
                        noTeleport ? 1U : 0U,
                        liftOk ? 1U : 0U,
                        contact ? 1U : 0U,
                        smooth ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // 楼梯 Idle：两脚跨在两级踏面上（x=11.55 位于 1.08 m 平台与第一级下行台阶之间）。
        // 显示根由两脚支撑面平均值驱动，高脚抬高、低脚向下够到自己的踏面；逐脚比较
        // SoleWorld 与 SurfaceHeight，并断言根位移受限、没有用胶囊中心硬顶。
        if (std::getenv("CBL_IK_TRACE") != nullptr)
        {
            // TEMP: 验证 SolveTwoBoneIk 的“参考点”语义：给脚底参考点一个 +0.10 m 的目标，
            // 求解后参考点应当正好移动 0.10 m。
            const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
            Anim::Pose test{pose};
            const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
            for (std::uint32_t foot{0U}; foot < skeleton.Feet.size(); ++foot)
            {
                const Anim::FootDefinition& definition{skeleton.Feet[foot]};
                if (!skeleton.IsFootValid(definition))
                {
                    continue;
                }
                const Anim::Vec3 before{FootContactPoint(test, definition)};
                const Anim::Vec3 target{before.X, before.Y + 0.10F, before.Z};
                Anim::FootLockConfig config{};
                bool clamped{false};
                const bool solved{Anim::SolveTwoBoneIk(test, skeleton, definition, target, config, &clamped)};
                test.ComputeGlobals(skeleton);
                const Anim::Vec3 after{FootContactPoint(test, definition)};
                std::printf("IKCHECK foot=%u solved=%u clamped=%u beforeY=%.4f afterY=%.4f delta=%.4f ankleDelta=%.4f\n",
                            foot,
                            solved ? 1U : 0U,
                            clamped ? 1U : 0U,
                            static_cast<double>(before.Y),
                            static_cast<double>(after.Y),
                            static_cast<double>(after.Y - before.Y),
                            static_cast<double>(test.JointPosition(definition.Ankle).Y -
                                                pose.JointPosition(definition.Ankle).Y));
            }
        }
        if (mmReady)
        {
            const std::array<float, 3> entryXs{11.55F, 11.70F, 13.45F};
            for (const float entryX : entryXs)
            {
                PlaceOnCourse(InOutApp, camera, {entryX, 0.0F, 0.0F}, 3.1415927F, InOptions);
                SnapSpawnToGround(InOutApp);
                std::array<bool, SDL_SCANCODE_COUNT> idleKeys{};
                for (std::uint32_t tick{0U}; tick < 150U; ++tick)
                {
                    TickLab(InOutApp,
                            InOutApp.Scene.GetCollision(),
                            camera,
                            idleKeys.data(),
                            1.0F / 60.0F,
                            moveConfig,
                            InOptions.MotionMatching);
                }
                const FootGroundingDebug& debug{InOutApp.GroundingDebug};
                float highestSurface{-std::numeric_limits<float>::max()};
                float lowestSurface{std::numeric_limits<float>::max()};
                float minimumClearance{std::numeric_limits<float>::max()};
                for (std::uint32_t foot{0U}; foot < debug.FootCount; ++foot)
                {
                    if (!HasFlag(debug.Flags[foot], FootGroundingFlag::HasSurface))
                    {
                        continue;
                    }
                    highestSurface = std::max(highestSurface, debug.SurfaceHeight[foot]);
                    lowestSurface = std::min(lowestSurface, debug.SurfaceHeight[foot]);
                    minimumClearance = std::min(minimumClearance, debug.SoleWorld[foot].Y - debug.SurfaceHeight[foot]);
                }
                const bool split{(highestSurface - lowestSurface) > 0.10F};
                const bool rootOk{std::fabs(debug.RootOffset) < 0.20F};
                const bool clearanceOk{minimumClearance > -0.02F};
                const bool pass{split && rootOk && clearanceOk};
                if (!pass)
                {
                    ++failures;
                }
                std::printf("TERRAIN stairsIdle x=%.2f root=%.3f surfaceHigh=%.3f surfaceLow=%.3f "
                            "clearance=%.3f split=%u rootOk=%u clearanceOk=%u %s\n",
                            static_cast<double>(entryX),
                            static_cast<double>(debug.RootOffset),
                            static_cast<double>(highestSurface),
                            static_cast<double>(lowestSurface),
                            static_cast<double>(minimumClearance),
                            split ? 1U : 0U,
                            rootOk ? 1U : 0U,
                            clearanceOk ? 1U : 0U,
                            pass ? "PASS" : "FAIL");
            }

            // 同一楼梯脚底、但身体朝向 +Z：两脚沿 Z 排开，都在平地/同一踏面上。
            // 这条路径没有“跨级高差”，仍要检查 Idle 的过渡脚是否落回地面，不能
            // 因为 measuredSpread=0 就只允许下探 5 cm。
            PlaceOnCourse(InOutApp, camera, {13.45F, 0.0F, 0.0F}, 0.0F, InOptions);
            SnapSpawnToGround(InOutApp);
            std::array<bool, SDL_SCANCODE_COUNT> flatIdleKeys{};
            for (std::uint32_t tick{0U}; tick < 150U; ++tick)
            {
                TickLab(InOutApp,
                        InOutApp.Scene.GetCollision(),
                        camera,
                        flatIdleKeys.data(),
                        1.0F / 60.0F,
                        moveConfig,
                        InOptions.MotionMatching);
            }
            const FootGroundingDebug& flatDebug{InOutApp.GroundingDebug};
            float flatClearance{std::numeric_limits<float>::max()};
            for (std::uint32_t foot{0U}; foot < flatDebug.FootCount; ++foot)
            {
                if (!HasFlag(flatDebug.Flags[foot], FootGroundingFlag::HasSurface))
                {
                    continue;
                }
                flatClearance = std::min(flatClearance, flatDebug.SoleWorld[foot].Y - flatDebug.SurfaceHeight[foot]);
            }
            const bool flatPass{(std::fabs(flatDebug.RootOffset) < 0.20F) && (flatClearance > -0.02F)};
            if (!flatPass)
            {
                ++failures;
            }
            for (std::uint32_t foot{0U}; foot < flatDebug.FootCount; ++foot)
            {
                std::printf("TERRAIN stairsIdleFoot foot=%u phase=%u soleY=%.3f targetY=%.3f surfaceY=%.3f "
                            "height=%.3f lift=%.3f flags=%u hasSole=%u penetration=%.3f\n",
                            foot,
                            static_cast<unsigned>(flatDebug.Phase[foot]),
                            static_cast<double>(flatDebug.SoleWorld[foot].Y),
                            static_cast<double>(flatDebug.TargetWorld[foot].Y),
                            static_cast<double>(flatDebug.SurfacePoint[foot].Y),
                            static_cast<double>(flatDebug.SurfaceHeight[foot]),
                            static_cast<double>(flatDebug.Lift[foot]),
                            flatDebug.Flags[foot],
                            flatDebug.HasSole[foot] ? 1U : 0U,
                            static_cast<double>(flatDebug.SolePenetration[foot]));
            }
            std::printf("TERRAIN stairsIdleFlat root=%.3f clearance=%.3f footCount=%u %s\n",
                        static_cast<double>(flatDebug.RootOffset),
                        static_cast<double>(flatClearance),
                        flatDebug.FootCount,
                        flatPass ? "PASS" : "FAIL");

            // 站在楼梯边缘原地转向：Turn 片段一脚支撑、一脚摆动，不能把摆动脚
            // 强制按 stance 向下拉。逐 tick 检查两脚 SoleWorld 不低于支撑面。
            PlaceOnCourse(InOutApp, camera, {11.55F, 0.0F, 0.0F}, 3.1415927F, InOptions);
            SnapSpawnToGround(InOutApp);
            std::array<bool, SDL_SCANCODE_COUNT> turnIdleKeys{};
            for (std::uint32_t tick{0U}; tick < 30U; ++tick)
            {
                TickLab(InOutApp,
                        InOutApp.Scene.GetCollision(),
                        camera,
                        turnIdleKeys.data(),
                        1.0F / 60.0F,
                        moveConfig,
                        InOptions.MotionMatching);
            }
            camera.SetOrbitAngles(camera.GetOrbitYaw() + 1.5707963F, camera.GetOrbitPitch());
            float turnClearance{std::numeric_limits<float>::max()};
            for (std::uint32_t tick{0U}; tick < 90U; ++tick)
            {
                TickLab(InOutApp,
                        InOutApp.Scene.GetCollision(),
                        camera,
                        turnIdleKeys.data(),
                        1.0F / 60.0F,
                        moveConfig,
                        InOptions.MotionMatching);
                for (std::uint32_t foot{0U}; foot < InOutApp.GroundingDebug.FootCount; ++foot)
                {
                    if (HasFlag(InOutApp.GroundingDebug.Flags[foot], FootGroundingFlag::HasSurface))
                    {
                        turnClearance = std::min(turnClearance,
                                                 InOutApp.GroundingDebug.SoleWorld[foot].Y -
                                                     InOutApp.GroundingDebug.SurfaceHeight[foot]);
                    }
                }
            }
            const bool turnPass{turnClearance > -0.005F};
            if (!turnPass)
            {
                ++failures;
            }
            std::printf("TERRAIN stairsTurn clearance=%.3f clip=%s %s\n",
                        static_cast<double>(turnClearance),
                        CurrentClipName(InOutApp),
                        turnPass ? "PASS" : "FAIL");

            // 坡面 Idle：站在 32° 坡上不动。脚掌必须转到坡面上（pitch → 1）并且整只脚
            // 贴在坡面上；脚掌不转时只能趾尖点着坡、脚跟悬空。
            {
                const Scene::CourseSlope& steepest{layout.Slopes[2U]};
                const float standX{layout.SlopeStartX + (steepest.HalfLength * 0.5F)};
                PlaceOnCourse(InOutApp, camera, {standX, 0.0F, steepest.CenterZ}, 3.1415927F, InOptions);
                SnapSpawnToGround(InOutApp);
                std::array<bool, SDL_SCANCODE_COUNT> slopeKeys{};
                for (std::uint32_t tick{0U}; tick < 150U; ++tick)
                {
                    TickLab(InOutApp,
                            InOutApp.Scene.GetCollision(),
                            camera,
                            slopeKeys.data(),
                            1.0F / 60.0F,
                            moveConfig,
                            InOptions.MotionMatching);
                }
                const FootGroundingDebug& debug{InOutApp.GroundingDebug};
                float minimumPitch{1.0F};
                float maximumClearance{0.0F};
                std::uint32_t samples{0U};
                for (std::uint32_t foot{0U}; foot < debug.FootCount; ++foot)
                {
                    if (!HasFlag(debug.Flags[foot], FootGroundingFlag::HasSurface))
                    {
                        continue;
                    }
                    minimumPitch = std::min(minimumPitch, debug.PitchWeight[foot]);
                    maximumClearance = std::max(maximumClearance, std::fabs(debug.Clearance[foot]));
                    ++samples;
                }
                const bool pitched{(samples > 0U) && (minimumPitch >= 0.90F)};
                const bool planted{(samples > 0U) && (maximumClearance <= 0.03F)};
                const bool pass{pitched && planted};
                if (!pass)
                {
                    ++failures;
                }
                // 平地走一段再停下：惯性化过渡会把整具姿态相对代理抬高/压低几厘米，
                // 停下来后两只脚必须都回到支撑面上（否则就是“平地上浮空/陷进地面”）。
                {
                    PlaceOnCourse(InOutApp, camera, {0.0F, 0.0F, -6.0F}, 3.1415927F, InOptions);
                    std::array<bool, SDL_SCANCODE_COUNT> settleKeys{};
                    settleKeys[SDL_SCANCODE_W] = true;
                    // 移动中也要盯住支撑脚的抬脚量：冻结支撑面若锚在脚参考点而不是
                    // 鞋底平面上，走起来会把整只脚抬离地面（实测 8 cm），停下后也不落回。
                    float walkStanceLift{0.0F};
                    for (std::uint32_t tick{0U}; tick < 150U; ++tick)
                    {
                        TickLab(InOutApp,
                                InOutApp.Scene.GetCollision(),
                                camera,
                                settleKeys.data(),
                                1.0F / 60.0F,
                                moveConfig,
                                InOptions.MotionMatching);
                        for (std::uint32_t foot{0U}; foot < InOutApp.GroundingDebug.FootCount; ++foot)
                        {
                            if ((InOutApp.GroundingDebug.Phase[foot] == FootGroundingPhase::Stance) &&
                                HasFlag(InOutApp.GroundingDebug.Flags[foot], FootGroundingFlag::HasSurface))
                            {
                                walkStanceLift = std::max(walkStanceLift, InOutApp.GroundingDebug.Lift[foot]);
                            }
                        }
                    }
                    settleKeys[SDL_SCANCODE_W] = false;
                    float settleClearance{0.0F};
                    for (std::uint32_t tick{0U}; tick < 120U; ++tick)
                    {
                        TickLab(InOutApp,
                                InOutApp.Scene.GetCollision(),
                                camera,
                                settleKeys.data(),
                                1.0F / 60.0F,
                                moveConfig,
                                InOptions.MotionMatching);
                    }
                    const FootGroundingDebug& settleDebug{InOutApp.GroundingDebug};
                    float settleLift{0.0F};
                    float settleSoleRise{std::numeric_limits<float>::lowest()};
                    for (std::uint32_t foot{0U}; foot < settleDebug.FootCount; ++foot)
                    {
                        if (HasFlag(settleDebug.Flags[foot], FootGroundingFlag::HasSurface))
                        {
                            settleClearance = std::max(settleClearance, std::fabs(settleDebug.Clearance[foot]));
                            settleLift = std::max(settleLift, std::fabs(settleDebug.Lift[foot]));
                            settleSoleRise = std::max(settleSoleRise,
                                                      settleDebug.SoleWorld[foot].Y - settleDebug.SurfaceHeight[foot]);
                        }
                    }
                    const bool settlePass{(settleClearance <= 0.02F) && (walkStanceLift <= 0.04F) &&
                                          (settleLift <= 0.02F) && (settleSoleRise <= 0.025F) &&
                                          (settleDebug.RootOffset >= -0.30F) && (settleDebug.RootOffset <= 0.001F)};
                    if (!settlePass)
                    {
                        ++failures;
                    }
                    std::printf("TERRAIN flatIdleSettle clearance=%.3f walkLift=%.3f settleLift=%.3f "
                                "soleRise=%.3f root=%+.3f feet=%u %s\n",
                                static_cast<double>(settleClearance),
                                static_cast<double>(walkStanceLift),
                                static_cast<double>(settleLift),
                                static_cast<double>(settleSoleRise),
                                static_cast<double>(settleDebug.RootOffset),
                                settleDebug.FootCount,
                                settlePass ? "PASS" : "FAIL");
                }
                std::printf("TERRAIN slopeIdle angle=%.0f pitch=%.2f clearance=%.3f samples=%u %s\n",
                            static_cast<double>(steepest.AngleDegrees),
                            static_cast<double>(minimumPitch),
                            static_cast<double>(maximumClearance),
                            samples,
                            pass ? "PASS" : "FAIL");
            }
        }

        // 坡：12° / 22° / 32° 必须走到屋脊高度、下坡回到地面，支撑面法线等于 cos(坡度)；
        // 50° 对照坡必须被坡度门限挡在坡脚。
        for (const Scene::CourseSlope& slope : layout.Slopes)
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(slope.Zone)};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 480U, false, 0.05F)};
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
                const bool contact{!mmReady || GroundContactOk(run)};
                pass = climbed && crossed && grounded && normalOk && contact;
                if (!pass)
                {
                    ++failures;
                }
                std::printf("TERRAIN slope name=%s angle=%.0f peakY=%.3f expectedY=%.3f endX=%.3f endY=%.3f "
                            "normalY=%.3f expectedNormalY=%.3f stanceFloat=%.3f/%+.3f bad=%.2f pitch=%.2f "
                            "climbed=%u crossed=%u grounded=%u normal=%u contact=%u %s\n",
                            slope.Name,
                            static_cast<double>(slope.AngleDegrees),
                            static_cast<double>(run.PeakY),
                            static_cast<double>(expectedPeak),
                            static_cast<double>(run.End.x),
                            static_cast<double>(run.End.y),
                            static_cast<double>(run.MinSupportNormalY),
                            static_cast<double>(expectedNormal),
                            static_cast<double>(GroundMeanStanceFloat(run)),
                            static_cast<double>(run.MinStanceClearance),
                            static_cast<double>(GroundStanceBadRatio(run)),
                            static_cast<double>(run.MaxPitchWeight),
                            climbed ? 1U : 0U,
                            crossed ? 1U : 0U,
                            grounded ? 1U : 0U,
                            normalOk ? 1U : 0U,
                            contact ? 1U : 0U,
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

        // 坡体低侧缘：局部侧墙高度不超过台阶高时必须能踩上去。旧碰撞按整块侧面三角形
        // 的最高点（1.2 m）判墙，12° 坡脚 0.1 m 的低侧缘也被挡住，且预测看不到三角形，
        // 动画会原地走。这里从 -Z 侧走向 12° 坡，断言脚底随坡面抬升。
        {
            const Scene::CourseSlope& sideSlope{layout.Slopes[0U]};
            const float sideZ{sideSlope.CenterZ - sideSlope.HalfWidth};
            const float entryX{layout.SlopeStartX + 0.5F};
            const float expectedY{(entryX - layout.SlopeStartX) * std::tan(sideSlope.AngleDegrees * 0.017453292F)};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, {entryX, 0.0F, sideZ - 0.60F}, 0.0F, 120U, false, 0.05F)};
            const bool entered{run.End.z > (sideZ + 0.40F)};
            const bool lifted{std::fabs(run.End.y - expectedY) < 0.03F};
            const bool walking{std::strstr(run.EndClip, "Walk") != nullptr};
            const bool pass{entered && lifted && walking};
            if (!pass)
            {
                ++failures;
            }
            std::printf("TERRAIN slopeSideLow name=%s endZ=%.3f endY=%.3f expectedY=%.3f wallZ=%.3f "
                        "entered=%u lifted=%u walking=%u %s\n",
                        sideSlope.Name,
                        static_cast<double>(run.End.z),
                        static_cast<double>(run.End.y),
                        static_cast<double>(expectedY),
                        static_cast<double>(sideZ),
                        entered ? 1U : 0U,
                        lifted ? 1U : 0U,
                        walking ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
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

        // 只由竖直三角形组成的墙：移动壳会 push-out，但预测器的障碍列表只有盒体、
        // 向下射线又只接受朝上的面，因此预测看起来仍然畅通。这正是“撞墙后动画还在走”
        // 的根因；实际位移 Blocked 必须把查询切成 Idle。
        {
            Scene::SceneCollision hiddenWall{};
            hiddenWall.AddGroundRegion(-20.0F, 20.0F, -20.0F, 20.0F, 0.0F, Scene::SurfaceMaterial::Asphalt);
            hiddenWall.AddTriangle(
                {10.0F, 0.0F, -2.0F}, {10.0F, 0.0F, 2.0F}, {10.0F, 2.4F, 2.0F}, Scene::SurfaceMaterial::Structure);
            hiddenWall.AddTriangle(
                {10.0F, 0.0F, -2.0F}, {10.0F, 2.4F, 2.0F}, {10.0F, 2.4F, -2.0F}, Scene::SurfaceMaterial::Structure);
            PlaceOnCourse(InOutApp, camera, {9.0F, 0.0F, 0.0F}, 1.5707963F, InOptions);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_W] = true;
            constexpr float FixedStep{1.0F / 60.0F};
            for (std::uint32_t tick{0U}; tick < 180U; ++tick)
            {
                TickLab(InOutApp, hiddenWall, camera, keys.data(), FixedStep, moveConfig, InOptions.MotionMatching);
                if (!(InOptions.MotionMatching && InOutApp.MotionMatchingReady))
                {
                    InOutApp.Player.Evaluate(InOutApp.JointMatrices);
                }
            }
            const Math::Vec3 end{InOutApp.Movement.Position};
            const bool stopped{(std::fabs(end.x - 9.70F) < 0.06F) && (std::fabs(end.z) < 0.05F)};
            const bool blocked{InOutApp.Movement.Blocked};
            const bool idle{std::strstr(CurrentClipName(InOutApp), "Idle") != nullptr};
            const bool pass{stopped && blocked && idle};
            if (!pass)
            {
                ++failures;
            }
            std::printf("TERRAIN blockedWall endX=%.3f endZ=%.3f blocked=%u idle=%u clip=%s %s\n",
                        static_cast<double>(end.x),
                        static_cast<double>(end.z),
                        blocked ? 1U : 0U,
                        idle ? 1U : 0U,
                        CurrentClipName(InOutApp),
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
            segment.LastHeadOnBlocked = prediction.HeadOnBlocked;
            // 连续层不搜索时查询数据按 10 Hz 刷新；位置量只能用本 tick 重建的预测，
            // 否则会拿几十毫秒前的局部轨迹配当前 yaw/位置，制造假“穿墙”。
            if (InOutApp.LastPredictionFresh)
            {
                segment.MinPredictedDistance =
                    std::min(segment.MinPredictedDistance, prediction.PredictedDistanceMeters);
                segment.LastPredictedDistance = prediction.PredictedDistanceMeters;
                segment.LastFreeDistance = prediction.FreeDistanceMeters;
                segment.LastExitSpeed = prediction.ExitSpeedMps;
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
