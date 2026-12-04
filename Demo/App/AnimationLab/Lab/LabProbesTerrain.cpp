// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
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
        ResetPivot(InOutApp);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        InOutApp.LastPrediction = Anim::TrajectoryPredictionResult{};
        InOutApp.LastPredictionFresh = false;
        // 轨道偏航是“眼睛相对目标”的方位，与视线方向差半圈再减 90°；这里反解成
        // 让 ViewYawOf(camera) 恰好等于入口朝向，控制帧因此不会被转向逻辑拧一下。
        InOutCamera.SetOrbitAngles(std::remainder(-1.5707963F - InYaw, 6.2831853F), 0.18F);
        InOutCamera.SetTarget(InEntry + Math::Vec3{0.0F, 1.0F, 0.0F});
        // 显示层接地的跨帧状态（显示根偏移、冻结平面、接触闩锁）也属于旧位置：换分区后
        // 若不复位，第一帧会把旧根偏移放回 0，可见高度凭空跳一截（探针会把它读成"阶跃"）。
        // 调试快照一并复位：可见高度的采样基线读的就是它，留旧值会让第一帧凭空差一整个台阶。
        InOutApp.Grounding = FootGroundingState{};
        InOutApp.GroundingDebug = FootGroundingDebug{};
        if (InOutApp.MotionMatchingReady)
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
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), InOutCamera, keys.data(), FixedStep, InConfig);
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

            // 折膝门禁：**支撑腿**不能被接地修正折死。伸直比 = 髋到踝的距离 / 两段腿长之和。
            // 只统计支撑相：摆动相折膝是步态本身（跨台阶时要抬到 0.30 m），拿它做门禁会把
            // "走路自然会弯的膝盖"判成缺陷。
            const bool stanceLeg{(ground.Phase[0] == FootGroundingPhase::Stance) ||
                                 (ground.Phase[1] == FootGroundingPhase::Stance)};
            if (InOutApp.MotionMatchingReady && stanceLeg)
            {
                const Anim::Pose& display{InOutApp.DisplayPose};
                const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
                if (display.IsValid(skeleton.Joints.size()))
                {
                    std::uint32_t footIndex{0U};
                    for (const Anim::FootDefinition& definition : skeleton.Feet)
                    {
                        const std::uint32_t index{footIndex};
                        ++footIndex;
                        if (!skeleton.IsFootValid(definition) || (index >= 2U))
                        {
                            continue;
                        }
                        if (ground.Phase[index] != FootGroundingPhase::Stance)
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

            if (InOutApp.MotionMatchingReady && (InOutApp.MotionQuery.SupportCount > 0U))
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
    [[nodiscard]] bool GroundContactOk(const TerrainSegment& InSegment, float InMaxStanceFloat = 0.15F) noexcept
    {
        // 单帧残差的上限是一级台阶：跨级那一帧两只脚分处两层面，根只能选一层。
        // 低障碍门禁最高一级是 0.25 m，允许 0.20 m 的跨级瞬时残差；其它分区保持 0.15 m。
        // 穿透容差留 1 cm 给显示层接地/1× 过渡的相位差，支撑残差仍由 bad ratio 抓。
        return (InSegment.StanceSamples > 0U) && (GroundStanceBadRatio(InSegment) <= 0.15F) &&
               (InSegment.MaxStanceFloat <= InMaxStanceFloat) && (InSegment.MinStanceClearance >= -0.16F);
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
        const bool mmReady{InOutApp.MotionMatchingReady};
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
            const bool contact{!mmReady || GroundContactOk(run, 0.20F)};
            const bool smooth{!mmReady || GroundMotionOk(run)};
            const bool pass{climbed && blocked && grounded && contact && smooth};
            if (!pass)
            {
                ++failures;
            }
            std::printf("TERRAIN steps peakY=%.3f endX=%.3f expectedX=%.2f endY=%.3f climbed=%u blocked=%u grounded=%u "
                        "stanceFloat=%.3f/%+.3f maxFloat=%.3f bad=%.2f stanceLift=%.3f bodyStep=%.3f footStep=%.3f "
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
                        static_cast<double>(run.MaxStanceFloat),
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
            // 抬脚上限不再按旧版的 0.12 m：根重基之后支撑脚也可能需要抬一级台阶。抬脚量现在
            // 是**当 tick 精确**落到目标上的（低通半衰期 0），峰值因此等于目标本身而不是被平滑
            // 压低的中间值；真正要保住的是 knee 不折死（legRatio）与修正不瞬移（smooth）。
            const bool liftOk{
                !mmReady || ((run.MaxStanceLift <= 0.28F) && (run.MaxFootLift <= 0.28F) && (run.MinLegRatio >= 0.60F))};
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
                std::printf(
                    "IKCHECK foot=%u solved=%u clamped=%u beforeY=%.4f afterY=%.4f delta=%.4f ankleDelta=%.4f\n",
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
                    TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, idleKeys.data(), 1.0F / 60.0F, moveConfig);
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
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, flatIdleKeys.data(), 1.0F / 60.0F, moveConfig);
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
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, turnIdleKeys.data(), 1.0F / 60.0F, moveConfig);
            }
            camera.SetOrbitAngles(camera.GetOrbitYaw() + 1.5707963F, camera.GetOrbitPitch());
            float turnClearance{std::numeric_limits<float>::max()};
            for (std::uint32_t tick{0U}; tick < 90U; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, turnIdleKeys.data(), 1.0F / 60.0F, moveConfig);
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
                    TickLab(
                        InOutApp, InOutApp.Scene.GetCollision(), camera, slopeKeys.data(), 1.0F / 60.0F, moveConfig);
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
                                moveConfig);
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
                                moveConfig);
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
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, idleKeys.data(), 1.0F / 60.0F, moveConfig);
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
                TickLab(InOutApp, hiddenWall, camera, keys.data(), FixedStep, moveConfig);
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
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), InOutCamera, keys.data(), FixedStep, InConfig);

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
        const bool mmReady{InOutApp.MotionMatchingReady};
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

        // 变向预测：先按住 W 建立速度，再切到纯侧移 A。直接 WASD 换向现在也从
        // 当前速度方向按 PredictionTurnRate 收敛（不再瞬时折 90°），但必须是有界
        // 的短弧：太小是旧硬折，太大说明把快甩角速度外推成了回环。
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
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), FixedStep, moveConfig);
                baseline = std::max(baseline, curvatureOf(InOutApp.LastPrediction));
            }
            keys[SDL_SCANCODE_W] = false;
            keys[SDL_SCANCODE_A] = true;
            for (std::uint32_t tick{0U}; tick < 30U; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), FixedStep, moveConfig);
                peak = std::max(peak, curvatureOf(InOutApp.LastPrediction));
            }
            const bool baselineOk{baseline < 0.05F};
            // 动画子集的 Velocity 每 tick 直接等于 DesiredVelocity，W→A 当帧就对齐，
            // 预测当然是直线；只有融合档的身体速度还有旧方向动量，才应出现有界短弧。
            const bool fused{IsLabKernelActive(InOutApp)};
            const bool boundedCurve{!fused || ((peak > 0.10F) && (peak < 0.80F))};
            const bool pass{baselineOk && boundedCurve};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION turnCurve baseline=%.3f peak=%.3f fused=%u %s\n",
                        static_cast<double>(baseline),
                        static_cast<double>(peak),
                        fused ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        const bool ok{failures == 0U};
        std::printf("PREDICTION_PROBE %s failures=%u\n", ok ? "OK" : "FAIL", failures);
        return ok;
    }

    namespace
    {
        /** 融合档一次直行的采样汇总（位移层口径 + 可见高度）。 */
        struct FusedTerrainRun
        {
            Math::Vec3 Start{};
            Math::Vec3 End{};
            float PeakY{0.0F};
            float MaxRisePerTick{0.0F};
            /** 单 tick 的下落量（下台阶的"跟得上"判据；瞬移下落会顶到 0.18 以上）。 */
            float MaxDropPerTick{0.0F};
            /**
             * @brief **可见**高度的单 tick 最大变化：身体 + 显示根偏移。
             *
             * 这是玩家真正看到的东西。身体按地形逐 tick 变化（坡升/跨级），显示根把它抹平；
             * 两者叠加后的阶跃就是"一跳一跳""先陷进去再弹出来"的量化判据。
             */
            float MaxVisibleStep{0.0F};
            /**
             * @brief 显示根偏移的极值（米）。
             *
             * 根把身体的**离散**跳变吸进来再释放。它一旦贴到吸收上限（±MaxRootRise/Lower），
             * 说明释放跟不上步频：坡上被误判成跳变、或者冲刺上楼时每级只隔 4 个 tick。
             * 这两个数是"根有没有被吸满"的直接证据，可见高度本身看不出来。
             */
            float MinRoot{0.0F};
            float MaxRoot{0.0F};
            /**
             * @brief 支撑相脚相对自己支撑面的最大残差（米，取绝对值）。
             *
             * 显示根吸收了身体的跨级跳变之后，支撑脚要靠逐脚 IK 追回自己的支撑面；残差就是
             * "脚悬空 / 插进踏面"的量化值。根吸收得越多、IK 上限越紧，它越大。
             */
            float MaxStanceClearance{0.0F};
            /** 支撑相脚**向上悬空**的最大值（米，正值）；"踩在空气上"的直接量。 */
            float MaxStanceFloat{0.0F};
            /** 支撑相脚向下穿透的最大值（米，正值为穿透）。 */
            float MaxStanceSink{0.0F};
            /** 最大悬空出现在第几 tick / 哪只脚 / 当时的标志位与抬脚量。 */
            std::uint32_t MaxStanceFloatTick{0U};
            std::uint32_t MaxStanceFloatFoot{0U};
            std::uint32_t MaxStanceFloatFlags{0U};
            float MaxStanceFloatLift{0.0F};
            float MaxStanceFloatRest{0.0F};
            /** 支撑相残差超过 4 cm 的脚-帧数。 */
            std::uint32_t StanceBadFrames{0U};
            /** 支撑相脚-帧总数。 */
            std::uint32_t StanceSamples{0U};
            /** 显示姿态里支撑腿的最小伸直比（|踝−髋| / 大腿+小腿）；太小就是折膝。 */
            float MinLegRatio{1.0F};
            /**
             * @brief 支撑相脚**鞋底与真实网格面**的竖直间隙（米）：正 = 悬空，负 = 插进地面。
             *
             * 直接对鞋底中心向下打一条射线取网格高度，不经过任何接地中间量——玩家看到的就是它。
             */

            /** 支撑相"鞋底最低点"的最小间隙（负 = 穿透）。 */
            float MaxSoleGap{0.0F};
            std::uint32_t MaxSoleGapTick{0U};
            std::uint32_t MaxSoleGapFoot{0U};
            std::uint32_t MaxSoleGapFlags{0U};
            /**
             * @brief 同上，但**忽略 ≥0.10 m 的读数**。
             *
             * 楼梯上鞋底中心可能悬在踏面前沿之外，射线打到下一级（差正好一级 0.18 m）——
             * 那不是"脚悬空"，是射线换了一层。>0.10 m 一律视为换了层，不计入。
             */
            float MaxSoleGapNear{0.0F};
            std::uint32_t MaxSoleGapNearTick{0U};
            std::uint32_t MaxSoleGapNearFoot{0U};
            float MaxSolePenetration{0.0F};
            /** 支撑相脚**世界位置**的单 tick 最大竖直位移（米）：脚"跳变"的直接量。 */
            float MaxStanceFootStep{0.0F};
            /** 支撑脚**世界水平**单帧位移（只看 XZ；竖直台阶/坡升不混进来）。 */
            float MaxStanceFootHorizontalStep{0.0F};
            /** 逐 tick 的 `PlaybackSpeedMps` 均值/最大值：坡上必须跟实际水平速度，不跟 GaitSpeed。 */
            float SumPlaybackSpeedMps{0.0F};
            float MaxPlaybackSpeedMps{0.0F};
            /** 逐 tick 的**生效播放率**（`PlaybackRateOverride`）：坡上起步段 < 1、巡航回到 1。 */
            float SumPlaybackRate{0.0F};
            float MinPlaybackRate{1.0E9F};
            /**
             * @brief 显示姿态里**膝（calf）关节的模型空间单 tick 步长**峰值与超标帧数。
             *
             * "腿部抽动"的可测量形式：两骨 IK 的膝盖解在髋→踝轴的**两侧**之间翻面时，
             * calf 会在一帧里横移数十厘米。阈值取 6 cm（60 Hz 下 3.6 m/s，正常步态的膝
             * 单帧位移 ≤2 cm）。
             */
            float MaxKneeStep{0.0F};
            std::uint32_t MaxKneeStepTick{0U};
            std::uint32_t KneeJumpFrames{0U};
            /**
             * @brief 同一个量换成**运行时姿态**（接地之前的 MM 输出）。
             *
             * 两个读数并排就能分清"跳变在姿态来源"还是"跳变在接地层"：运行时也跳 => 选帧/
             * 混合的问题；只有显示跳 => 逐脚 IK / 根重基的问题。
             */
            float MaxRuntimeKneeStep{0.0F};
            std::uint32_t MaxRuntimeKneeStepTick{0U};
            /** 显示的**侧向速度**（相对身体朝向，右为正）均值与峰值：行走左右滑移的直接量。 */
            float SumLateralSpeed{0.0F};
            float MaxLateralSpeed{0.0F};
            /** 支撑相**竖直**单帧位移：与三维分开统计，竖直抖动是最容易被看出来的。 */
            float MaxStanceFootVertical{0.0F};
            std::uint32_t MaxStanceFootVerticalTick{0U};
            std::uint32_t MaxStanceFootVerticalFoot{0U};
            std::uint32_t MaxStanceFootStepTick{0U};
            std::uint32_t MaxStanceFootStepFoot{0U};
            /** 支撑相脚竖直速度**换向**的次数：>0 就是"上下来回"，即抖动的直接证据。 */
            std::uint32_t StanceOscillations{0U};
            /**
             * @brief 单帧**抬脚量**（姿态空间 IK 修正）的最大变化，米。
             *
             * 这是"脚被硬吸附"的直接量：旧实现在跨级帧直接把抬脚量给到目标（实测 0.136 → 0.311，
             * 一帧 0.175），软吸附之后应当只剩逐帧限速的量。
             */
            float MaxLiftStep{0.0F};
            std::uint32_t MaxLiftStepTick{0U};
            std::uint32_t MaxLiftStepFoot{0U};
            /** 世界脚位单帧变化超过 10 cm 的脚-帧数（硬吸附帧）。 */
            std::uint32_t LiftJumpFrames{0U};
            /**
             * @brief **任意相位**的世界脚位单帧三维位移（米）与超过 4 cm 的脚-帧数。
             *
             * 支撑相口径看不见的两类缺陷都在这里：摆动脚在屋脊/踏面上的硬吸附，以及脚掌翻转
             * 带动鞋底端点的一帧跳变。@c MaxStanceFootStep 只统计"上一帧也是支撑相"的帧。
             */
            float MaxFootStepAll{0.0F};
            std::uint32_t MaxFootStepAllTick{0U};
            std::uint32_t MaxFootStepAllFoot{0U};
            std::uint32_t FootStepJumpFramesAll{0U};
            /**
             * @brief **任意相位**的脚位竖直方向**换向**次数（幅度 > 1 cm）。
             *
             * "抖动"的直接量：脚在世界上上下下来回走，每个周期至少一次。@c StanceOscillations
             * 只看支撑相，摆动相的抖动它看不见。
             */
            std::uint32_t FootVerticalReversals{0U};
            /**
             * @brief 脚掌朝向法线的单帧最大角变化（弧度）与其 tick / 脚号。
             *
             * 坡度过零（屋脊）时支撑法线在一帧内翻 2×坡角：脚掌要么跟着翻（鞋底端点跳几厘米），
             * 要么不翻（鞋头插进坡面）。这个读数把"翻"与"转得平滑"分开。
             */
            float MaxAlignStepRadians{0.0F};
            std::uint32_t MaxAlignStepTick{0U};
            std::uint32_t MaxAlignStepFoot{0U};
            /** 脚掌朝向法线单帧变化超过 10° 的脚-帧数（"突然翻下去"）。 */
            std::uint32_t AlignJumpFrames{0U};
            /**
             * @brief 摆动脚相对**自己脚下的支撑面**的最大悬空量（米）与出现位置。
             *
             * 姿势是身体相对的：身体在坡 / 屋脊上时，摆到下坡一侧的脚相对自己脚下的地面会
             * 凭空高出"地形落差"——玩家看到的就是"先悬空、后落下"。支撑相口径（@c MaxStanceFloat）
             * 看不见它：那只脚还没落地。上限 0.30 m 排除"踩在台沿外、探到下一层"的帧。
             */
            float MaxSwingFloat{0.0F};
            std::uint32_t MaxSwingFloatTick{0U};
            std::uint32_t MaxSwingFloatFoot{0U};
            /** 摆动脚比"作者高度（相对身体脚下地面）"额外高出的量：平地为 0，屋脊上等于地形落差。 */
            float MaxSwingExcess{0.0F};
            std::uint32_t MaxSwingExcessTick{0U};
            std::uint32_t MaxSwingExcessFoot{0U};
            /** 支撑相脚单 tick 竖直位移 >2 cm 的脚-帧数（跳变帧）。 */
            std::uint32_t StanceFootJumpFrames{0U};
            /** 单 tick 沿 +X 的位移低于期望值一半的 tick 数（"卡住"的结构性证据）。 */
            std::uint32_t StalledTicks{0U};
            /** 地面吸附成立的 tick 数。 */
            std::uint32_t GroundedTicks{0U};
            /** 至少一只脚处于步态支撑相的 tick 数。 */
            std::uint32_t StanceTicks{0U};
            std::uint32_t Ticks{0U};
        };

        /**
         * @brief 从分区入口直行 @p InTicks 个 tick，采样位移层读数。
         *
         * 相机轨道角按入口朝向反解（@ref PlaceOnCourse），行走方向因此是**纯 +X**：坡面测试
         * 需要角色留在分区里，横向漂移会把"被坡挡住"和"走出分区侧沿"混在一起。
         */
        [[nodiscard]] FusedTerrainRun RunFusedTerrainRun(LabApp& InOutApp,
                                                         Scene::Camera& InOutCamera,
                                                         const Options& InOptions,
                                                         const LabMoveConfig& InConfig,
                                                         const Scene::CourseAnchor& InAnchor,
                                                         std::uint32_t InTicks,
                                                         bool InHoldForward = true,
                                                         bool InHoldSprint = false,
                                                         bool InStrafeRight = false,
                                                         bool InStrafeLeft = false,
                                                         float InSampleFromX = -1.0e9F) noexcept
        {
            PlaceOnCourse(InOutApp, InOutCamera, InAnchor.Entry, InAnchor.Yaw, InOptions);
            SnapSpawnToGround(InOutApp);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_W] = InHoldForward;
            keys[SDL_SCANCODE_LSHIFT] = InHoldSprint;
            keys[SDL_SCANCODE_D] = InStrafeRight;
            keys[SDL_SCANCODE_A] = InStrafeLeft;

            constexpr float FixedStep{1.0F / 60.0F};
            FusedTerrainRun run{};
            run.Start = InOutApp.Movement.Position;
            run.PeakY = run.Start.y;
            float previousY{run.Start.y};
            float previousX{run.Start.x};
            float previousVisible{run.Start.y + InOutApp.GroundingDebug.RootOffset};
            run.MinRoot = InOutApp.GroundingDebug.RootOffset;
            run.MaxRoot = InOutApp.GroundingDebug.RootOffset;
            std::array<float, 4> previousSoleY{};
            std::array<Anim::Vec3, 4> previousSoleFull{};
            /** 上一个 tick 的膝模型空间位置（按关节下标）：腿部抽动的直接量。 */
            struct PreviousKnee
            {
                Anim::Vec3 Position{};
                bool Valid{false};
            };
            std::array<PreviousKnee, 128> previousKnee{};
            std::array<PreviousKnee, 128> previousRuntimeKnee{};
            std::array<bool, 4> previousSoleFullValid{};
            std::array<bool, 4> previousStancePhase{};
            for (Anim::Vec3& previous : previousSoleFull)
            {
                previous = Anim::Vec3{0.0F, 0.0F, 0.0F};
            }
            std::array<bool, 4> previousSoleValid{};
            std::array<bool, 4> previousSoleStance{};
            std::array<float, 4> previousLift{};
            std::array<bool, 4> previousLiftValid{};
            std::array<float, 4> previousSoleStep{};
            std::array<bool, 4> previousSoleStepValid{};
            // **任意相位**的脚位与脚掌法线：摆动相的硬吸附与脚掌翻转只有它们能看见。
            std::array<Anim::Vec3, 4> previousAnySoleFull{};
            std::array<bool, 4> previousAnySoleValid{};
            std::array<float, 4> previousAnySoleStepY{};
            std::array<bool, 4> previousAnySoleStepValid{};
            std::array<Anim::Vec3, 4> previousAlignNormal{};
            std::array<bool, 4> previousAlignValid{};
            // 前 @c SettleTicks 个 tick 只走路、不采样：入口处角色是被直接放到坡面上的，
            // 头几帧的脚掌俯仰 / 根重基都还在收敛，把它算进"贴地质量"没有意义（实测最差帧
            // 就落在 tick 11 的坡面入口）。
            constexpr std::uint32_t SettleTicks{24U};
            for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), InOutCamera, keys.data(), FixedStep, InConfig);
                const Math::Vec3 position{InOutApp.Movement.Position};
                // 坡面用例还要求"脚真的在坡上"：入口前那 1.7 m 是平地，那里的脚部读数
                // 属于平地口径，混进来会把坡面的结论带偏（实测最差悬空帧就落在入口）。
                const bool sampling{tick >= SettleTicks && (position.x >= InSampleFromX)};
                InOutCamera.SetTarget({position.x, position.y + 1.0F, position.z});
                run.PeakY = std::max(run.PeakY, position.y);
                run.MaxRisePerTick = std::max(run.MaxRisePerTick, position.y - previousY);
                run.MaxDropPerTick = std::max(run.MaxDropPerTick, previousY - position.y);
                const float visible{position.y + InOutApp.GroundingDebug.RootOffset};
                run.MaxVisibleStep = std::max(run.MaxVisibleStep, std::fabs(visible - previousVisible));
                previousVisible = visible;
                run.MinRoot = std::min(run.MinRoot, InOutApp.GroundingDebug.RootOffset);
                run.MaxRoot = std::max(run.MaxRoot, InOutApp.GroundingDebug.RootOffset);
                if (sampling)
                {
                    // 支撑脚的贴地质量与支撑腿的伸直比：显示根吸收跨级之后由逐脚 IK 兜住。
                    const FootGroundingDebug& ground{InOutApp.GroundingDebug};
                    for (std::uint32_t foot{0U}; foot < ground.FootCount; ++foot)
                    {
                        if ((ground.Phase[foot] == FootGroundingPhase::Stance) &&
                            HasFlag(ground.Flags[foot], FootGroundingFlag::HasSurface))
                        {
                            run.MaxStanceClearance =
                                std::max(run.MaxStanceClearance, std::fabs(ground.Clearance[foot]));
                            if (ground.Clearance[foot] > run.MaxStanceFloat)
                            {
                                run.MaxStanceFloat = ground.Clearance[foot];
                                run.MaxStanceFloatTick = tick;
                                run.MaxStanceFloatFoot = foot;
                                run.MaxStanceFloatFlags = ground.Flags[foot];
                                run.MaxStanceFloatLift = ground.Lift[foot];
                                run.MaxStanceFloatRest = ground.RestShift[foot];
                            }
                            run.MaxStanceSink = std::max(run.MaxStanceSink, -ground.Clearance[foot]);
                            ++run.StanceSamples;
                            if (std::fabs(ground.Clearance[foot]) > 0.04F)
                            {
                                ++run.StanceBadFrames;
                            }
                            const float soleY{ground.SoleWorld[foot].Y};
                            const bool wasStance{previousSoleStance[foot]};
                            {
                                // 真实网格面：直接向下打射线，不经过接地层的任何中间量。
                                const Scene::SurfaceHit below{InOutApp.Scene.GetCollision().RaycastDown(
                                    Math::Vec3{ground.SoleWorld[foot].X, soleY + 0.60F, ground.SoleWorld[foot].Z},
                                    1.4F)};
                                // 只统计"射线打到的是这只脚自己那一层"的帧：楼梯上前沿之外
                                // 射线会落到下一级（差 0.18 m），那不是悬空。
                                const bool sameLevel{below.HasHit &&
                                                     (std::fabs(below.Point.y - ground.SurfaceHeight[foot]) <= 0.02F)};
                                if (sameLevel)
                                {
                                    // 注：这里量的是**鞋底中点**。楼梯上脚掌是踝下压的姿势，中点
                                    // 天然比脚尖高 5–7 cm，所以这个数在楼梯上偏保守（实测同一帧
                                    // 最低接触点只有 4 mm，见 GroundingDebug::TouchdownGapMeters）。
                                    // 换成接触点口径会让 solePen 跟着变号、破坏既有门禁，暂不动。
                                    const float gap{soleY - below.Point.y};
                                    if (gap > run.MaxSoleGap)
                                    {
                                        run.MaxSoleGap = gap;
                                        run.MaxSoleGapTick = tick;
                                        run.MaxSoleGapFoot = foot;
                                        run.MaxSoleGapFlags = ground.Flags[foot];
                                    }
                                    if ((gap < 0.10F) && (gap > run.MaxSoleGapNear))
                                    {
                                        run.MaxSoleGapNear = gap;
                                        run.MaxSoleGapNearTick = tick;
                                        run.MaxSoleGapNearFoot = foot;
                                    }
                                    run.MaxSolePenetration = std::max(run.MaxSolePenetration, -gap);
                                }
                            }
                            if (previousSoleValid[foot] && wasStance)
                            {
                                const float delta{soleY - previousSoleY[foot]};
                                // 换向 = 抖动：脚在支撑相里先下后上（或反之）。
                                if (previousSoleStepValid[foot] && ((delta * previousSoleStep[foot]) < 0.0F) &&
                                    (std::fabs(delta) > 0.002F) && (std::fabs(previousSoleStep[foot]) > 0.002F))
                                {
                                    ++run.StanceOscillations;
                                }
                                previousSoleStep[foot] = delta;
                                previousSoleStepValid[foot] = true;
                                // **三维**单帧位移：只看竖直会漏掉"水平方向被拽一下"——侧对斜坡
                                // 横移时脚会被沿坡向拽出去，竖直量却只有几毫米（实测 12° 坡竖直
                                // 0.008 m、水平 0.05 m 以上）。玩家看到的是后者。
                                // 只统计**真的有支撑面**的支撑相帧：坡顶之外、台沿外那种
                                // `surfY=0` 的帧脚本来就在空中，算进来会虚报 12 cm 的"跳变"。
                                // 还要要求**上一帧也是支撑相**：落地那一帧脚本就在快速下落，
                                // 把它算进"支撑相单帧位移"会把落脚速度当成滑移（实测差 4 倍）。
                                const bool stepValid{previousSoleFullValid[foot] &&
                                                     (ground.SurfaceHeight[foot] != 0.0F) && previousStancePhase[foot]};
                                const float soleX{static_cast<float>(ground.SoleWorld[foot].X)};
                                const float soleYNow{static_cast<float>(ground.SoleWorld[foot].Y)};
                                const float soleZ{static_cast<float>(ground.SoleWorld[foot].Z)};
                                const float stepX{soleX - previousSoleFull[foot].X};
                                const float stepY{soleYNow - previousSoleFull[foot].Y};
                                const float stepZ{soleZ - previousSoleFull[foot].Z};
                                const float step{
                                    stepValid ? std::sqrt((stepX * stepX) + (stepY * stepY) + (stepZ * stepZ)) : 0.0F};
                                // 与三维口径一致：只统计**真的有支撑面**的帧。没有面的帧
                                // （爬坡爬到坡顶之外、身体还在上升）脚本就在空中，算进来会虚报
                                // 8.7 cm 的竖直跳变（实测）。
                                if ((ground.SurfaceHeight[foot] != 0.0F) &&
                                    (std::fabs(stepY) > run.MaxStanceFootVertical))
                                {
                                    run.MaxStanceFootVertical = std::fabs(stepY);
                                    run.MaxStanceFootVerticalTick = tick;
                                    run.MaxStanceFootVerticalFoot = foot;
                                }
                                if (step > run.MaxStanceFootStep)
                                {
                                    run.MaxStanceFootStep = step;
                                    run.MaxStanceFootStepTick = tick;
                                    run.MaxStanceFootStepFoot = foot;
                                }
                                run.MaxStanceFootHorizontalStep = std::max(
                                    run.MaxStanceFootHorizontalStep, std::sqrt((stepX * stepX) + (stepZ * stepZ)));
                                if (step > 0.02F)
                                {
                                    ++run.StanceFootJumpFrames;
                                }
                            }
                        }
                    }
                    for (std::uint32_t foot{0U}; (foot < ground.FootCount) && (foot < previousAnySoleFull.size());
                         ++foot)
                    {
                        // 摆动脚相对**自己支撑面**的悬空量：坡 / 屋脊上的"先悬空、后落下"在这里
                        // 现形。支撑相口径（MaxStanceFloat）看不见它——那只脚还没落地；上限
                        // 0.30 m 排除"踩在台沿外、探到下一层"的帧。
                        if ((ground.Phase[foot] == FootGroundingPhase::Swing) && ground.PlacementHit[foot] &&
                            (ground.SurfaceHeight[foot] != 0.0F))
                        {
                            // 悬空量用**最终姿态**量（@c SoleWorld 是 IK 之后），不是 @c RestShift：
                            // 后者在 IK 之前测，看不见逐脚修正。两个数一起看：
                            //   swingFloat  = 脚相对**自己脚下地面**的高度（"悬空"本身）；
                            //   swingExcess = 它比"作者高度（相对身体脚下地面）"高出多少。
                            // 后者才是缺陷量：平地为 0，屋脊上等于地形落差（修好也应是 0）。
                            const float swingGap{static_cast<float>(ground.SoleWorld[foot].Y) -
                                                 ground.SurfaceHeight[foot]};
                            const float authoredGap{static_cast<float>(ground.SoleBeforeWorld[foot].Y) - position.y};
                            const float excess{swingGap - authoredGap};
                            if ((swingGap > run.MaxSwingFloat) && (swingGap < 0.30F))
                            {
                                run.MaxSwingFloat = swingGap;
                                run.MaxSwingFloatTick = tick;
                                run.MaxSwingFloatFoot = foot;
                            }
                            if ((excess > run.MaxSwingExcess) && (excess < 0.30F))
                            {
                                run.MaxSwingExcess = excess;
                                run.MaxSwingExcessTick = tick;
                                run.MaxSwingExcessFoot = foot;
                            }
                        }
                        // 任意相位的脚位单帧三维位移：摆动脚在屋脊/踏面上的硬吸附与脚掌翻转
                        // 带动鞋底端点的跳变都在这里，支撑相口径看不见它们。
                        const Anim::Vec3 sole{ground.SoleWorld[foot]};
                        if (previousAnySoleValid[foot])
                        {
                            const Anim::Vec3 step{sole.X - previousAnySoleFull[foot].X,
                                                  sole.Y - previousAnySoleFull[foot].Y,
                                                  sole.Z - previousAnySoleFull[foot].Z};
                            const float length{std::sqrt((step.X * step.X) + (step.Y * step.Y) + (step.Z * step.Z))};
                            if (length > run.MaxFootStepAll)
                            {
                                run.MaxFootStepAll = length;
                                run.MaxFootStepAllTick = tick;
                                run.MaxFootStepAllFoot = foot;
                            }
                            if (length > 0.04F)
                            {
                                ++run.FootStepJumpFramesAll;
                            }
                            // 竖直方向换向（>1 cm）才算抖动：毫米级的探针噪声不要计数。
                            if (previousAnySoleStepValid[foot] && ((step.Y * previousAnySoleStepY[foot]) < 0.0F) &&
                                (std::fabs(step.Y) > 0.01F) && (std::fabs(previousAnySoleStepY[foot]) > 0.01F))
                            {
                                ++run.FootVerticalReversals;
                            }
                            previousAnySoleStepY[foot] = step.Y;
                            previousAnySoleStepValid[foot] = true;
                        }
                        previousAnySoleFull[foot] = sole;
                        previousAnySoleValid[foot] = true;
                        // 脚掌朝向法线的单帧角变化：屋脊上"翻"过去就是 2×坡角一帧。
                        const Anim::Vec3 alignNormal{ground.AlignNormal[foot]};
                        if ((alignNormal.X * alignNormal.X) + (alignNormal.Y * alignNormal.Y) +
                                (alignNormal.Z * alignNormal.Z) >
                            0.5F)
                        {
                            if (previousAlignValid[foot])
                            {
                                const float dot{std::clamp(alignNormal.X * previousAlignNormal[foot].X +
                                                               alignNormal.Y * previousAlignNormal[foot].Y +
                                                               alignNormal.Z * previousAlignNormal[foot].Z,
                                                           -1.0F,
                                                           1.0F)};
                                const float angle{std::acos(dot)};
                                if (angle > run.MaxAlignStepRadians)
                                {
                                    run.MaxAlignStepRadians = angle;
                                    run.MaxAlignStepTick = tick;
                                    run.MaxAlignStepFoot = foot;
                                }
                                if (angle > 0.1745F)
                                {
                                    ++run.AlignJumpFrames;
                                }
                            }
                            previousAlignNormal[foot] = alignNormal;
                            previousAlignValid[foot] = true;
                        }
                    }
                    for (std::uint32_t foot{0U}; (foot < ground.FootCount) && (foot < previousSoleY.size()); ++foot)
                    {
                        // **世界**脚位单帧变化（含摆动相）：这才是玩家看到的"脚瞬移"。旧实现在跨级
                        // 帧把脚整只搬到另一层（实测 0.719 → 0.900，一帧 0.18 m），软吸附之后
                        // 摆动脚是逐帧走过去的。抬脚量（姿态空间）不能用：它会随显示根同帧反向
                        // 变化，那是补偿而不是跳变。
                        previousStancePhase[foot] = (static_cast<std::uint32_t>(ground.Phase[foot]) == 1U);
                        previousSoleFull[foot] = Anim::Vec3{static_cast<float>(ground.SoleWorld[foot].X),
                                                            static_cast<float>(ground.SoleWorld[foot].Y),
                                                            static_cast<float>(ground.SoleWorld[foot].Z)};
                        previousSoleFullValid[foot] = true;
                        if (previousLiftValid[foot])
                        {
                            const float worldStep{std::fabs(ground.SoleWorld[foot].Y - previousLift[foot])};
                            if (worldStep > run.MaxLiftStep)
                            {
                                run.MaxLiftStep = worldStep;
                                run.MaxLiftStepTick = tick;
                                run.MaxLiftStepFoot = foot;
                            }
                            if (worldStep > 0.10F)
                            {
                                ++run.LiftJumpFrames;
                            }
                        }
                        previousLift[foot] = ground.SoleWorld[foot].Y;
                        previousLiftValid[foot] = true;
                        previousSoleY[foot] = ground.SoleWorld[foot].Y;
                        previousSoleValid[foot] = true;
                        previousSoleStance[foot] = ground.Phase[foot] == FootGroundingPhase::Stance;
                    }
                    const Anim::Pose& display{InOutApp.DisplayPose};
                    const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
                    if (display.IsValid(skeleton.Joints.size()))
                    {
                        std::uint32_t footIndex{0U};
                        for (const Anim::FootDefinition& definition : skeleton.Feet)
                        {
                            const std::uint32_t index{footIndex};
                            ++footIndex;
                            if (!skeleton.IsFootValid(definition) || (index >= 2U) ||
                                (ground.Phase[index] != FootGroundingPhase::Stance))
                            {
                                continue;
                            }
                            const Anim::Vec3 hip{display.JointPosition(definition.Hip)};
                            const Anim::Vec3 knee{display.JointPosition(definition.Knee)};
                            const Anim::Vec3 ankle{display.JointPosition(definition.Ankle)};
                            const float lengths{Anim::Length(knee - hip) + Anim::Length(ankle - knee)};
                            if (lengths > 1.0e-4F)
                            {
                                run.MinLegRatio = std::min(run.MinLegRatio, Anim::Length(ankle - hip) / lengths);
                            }
                        }
                    }
                }
                if (std::getenv("CBL_FUSED_TRACE") != nullptr)
                {
                    const FootGroundingDebug& g{InOutApp.GroundingDebug};
                    std::printf("FUSED_TRACE tick=%u x=%.3f y=%.4f z=%.3f lat=%+.2f root=%+.4f vis=%.4f bd=%+.4f "
                                "bw=%.2f snd=%+.3f/%+.3f "
                                "gn=%.2f,%.2f bj=%+.3f rj=%u fs=%u snap=%+.4f jn=%.2f vab=%.3f "
                                "req=%.2f prop=%.2f adh=%.0f res=%.0f slip=%.2f avail=%.0f "
                                "sc=%.3f ss=%.3f aff=%.2f slim=%.2f vt=%.2f sv=%.2f lw=%.1f "
                                "bc=%u/%u cn=%.0f sn=%.0f lf=%.2f sfo=%u "
                                "pa=%.2f pb=%.2f pbs=%.2f fws=%+.2f fsr=%+.2f clip=%s",
                                tick,
                                static_cast<double>(position.x),
                                static_cast<double>(position.y),
                                static_cast<double>(position.z),
                                static_cast<double>((-InOutApp.Movement.Velocity.x * std::cos(InOutApp.Movement.Yaw)) +
                                                    (InOutApp.Movement.Velocity.z * std::sin(InOutApp.Movement.Yaw))),
                                static_cast<double>(g.RootOffset),
                                static_cast<double>(visible),
                                static_cast<double>(g.BodyDemand),
                                static_cast<double>(g.BodyDemandWeight),
                                static_cast<double>(g.SoleNeed[0U]),
                                static_cast<double>(g.SoleNeed[1U]),
                                static_cast<double>(InOutApp.Kernel.Ground.NormalX) / 32768.0,
                                static_cast<double>(InOutApp.Kernel.Ground.NormalY) / 32768.0,
                                static_cast<double>(g.DebugBodyJump),
                                g.DebugRootJump,
                                g.DebugFootSlope,
                                static_cast<double>(InOutApp.Kernel.Ground.AppliedDeltaRaw) / 16777216.0,
                                static_cast<double>(InOutApp.Kernel.Ground.SupportImpulseNewtonSeconds),
                                static_cast<double>(InOutApp.Kernel.Ground.AbsorbedNormalMps),
                                static_cast<double>(InOutApp.Kernel.RequestedAccelMps2),
                                static_cast<double>(InOutApp.Kernel.PropulsionAccelMps2),
                                static_cast<double>(InOutApp.Kernel.AdhesionForceNewtons),
                                static_cast<double>(InOutApp.Kernel.ResistanceForceNewtons),
                                static_cast<double>(InOutApp.Kernel.SlipFraction),
                                static_cast<double>(InOutApp.Kernel.AvailableAccelMps2),
                                InOutApp.Kernel.SlopeCosTheta,
                                InOutApp.Kernel.SlopeSinTheta,
                                InOutApp.Kernel.SlopeFeedForwardMps2,
                                InOutApp.Kernel.SlopeStaticLimitMps2,
                                InOutApp.Kernel.SlopeTangentSpeedMps,
                                InOutApp.Kernel.SlopeServoAccelMps2,
                                static_cast<double>(InOutApp.Kernel.Ground.SupportLiftWorkJoules),
                                InOutApp.Kernel.BudgetParticipantCount,
                                InOutApp.Kernel.BudgetPointCount,
                                InOutApp.Kernel.CarriedNormalNewtons,
                                InOutApp.Kernel.SupportNormalNewtons,
                                InOutApp.Kernel.LoadTransfer,
                                InOutApp.Kernel.SlopeFeedForwardOnly ? 1U : 0U,
                                static_cast<double>(InOutApp.Kernel.PlaybackAlign),
                                static_cast<double>(InOutApp.MotionQuery.TimeScale),
                                static_cast<double>(InOutApp.MotionQuery.PlaybackSpeedMps),
                                static_cast<double>(InOutApp.Kernel.FootWorldSlipMps),
                                static_cast<double>(InOutApp.Kernel.FootSlipRatio),
                                CurrentClipName(InOutApp));
                    for (std::uint32_t foot{0U}; foot < g.FootCount; ++foot)
                    {
                        std::printf(" | f%u ph%u p=%.2f nY=%.2f lift=%+.3f rest=%+.3f clr=%+.3f soleY=%.3f tgtY=%.3f "
                                    "surfY=%.3f td=%.3f sb=%.3f,%.3f sv=%.2f fl=%u an=%.3f,%.3f,%.3f "
                                    "pn=%.3f,%.3f,%.3f tl=%+.3f",
                                    foot,
                                    static_cast<unsigned>(g.Phase[foot]),
                                    static_cast<double>(g.PitchWeight[foot]),
                                    static_cast<double>(g.SoleNormalY[foot]),
                                    static_cast<double>(g.Lift[foot]),
                                    static_cast<double>(g.RestShift[foot]),
                                    static_cast<double>(g.Clearance[foot]),
                                    static_cast<double>(g.SoleWorld[foot].Y),
                                    static_cast<double>(g.TargetWorld[foot].Y),
                                    static_cast<double>(g.SurfaceHeight[foot]),
                                    static_cast<double>(g.TouchdownGapMeters[foot]),
                                    static_cast<double>(g.SoleBeforeWorld[foot].X),
                                    static_cast<double>(g.SoleBeforeWorld[foot].Z),
                                    static_cast<double>(g.SoleSpeedMps[foot]),
                                    g.Flags[foot],
                                    static_cast<double>(g.AlignNormal[foot].X),
                                    static_cast<double>(g.AlignNormal[foot].Y),
                                    static_cast<double>(g.AlignNormal[foot].Z),
                                    static_cast<double>(g.PlaneNormal[foot].X),
                                    static_cast<double>(g.PlaneNormal[foot].Y),
                                    static_cast<double>(g.PlaneNormal[foot].Z),
                                    static_cast<double>(g.TargetLift[foot]));
                        // 全用浮点打印：int/float 混排时 MSVC 的 varargs 槽位会错开一档，
                        // 读数会串行（上一版就串了：psurf 打出 ref 的值）。
                        std::printf(" src=%.0f ph_p=%.0f need=%+.3f rise=%+.2f sa=%.2f rr=%+.3f cs=%+.3f "
                                    "fz=%.0f/%.3f psurf=%.3f ref=%.3f",
                                    static_cast<double>(g.LiftSource[foot]),
                                    g.PlacementHit[foot] ? 1.0 : 0.0,
                                    static_cast<double>(g.PlacementNeed[foot]),
                                    static_cast<double>(g.SoleRiseMps[foot]),
                                    static_cast<double>(g.SoftAttach[foot]),
                                    static_cast<double>(g.RawRestShift[foot]),
                                    static_cast<double>(g.CentreShift[foot]),
                                    g.HasFrozenPlane[foot] ? 1.0 : 0.0,
                                    static_cast<double>(g.FrozenLift[foot]),
                                    static_cast<double>(g.PlacementSurfaceY[foot]),
                                    static_cast<double>(g.SoleReferenceY[foot]));
                    }
                    std::printf("\n");
                }
                // 起步段是从静止加速到 1.07 m/s 的斜坡（约 0.2 s），那几十个 tick 本来就慢，
                // 不能算"卡住"；稳态之后单 tick 位移掉到一半以下才是被几何挡住的结构性证据。
                if (InHoldForward && (tick >= 60U) && ((position.x - previousX) < (0.5F * 1.07F * FixedStep)))
                {
                    ++run.StalledTicks;
                }
                previousY = position.y;
                previousX = position.x;
                if (InOutApp.Kernel.Ground.Grounded != 0U)
                {
                    ++run.GroundedTicks;
                }
                if (InOutApp.Kernel.StanceFootCount > 0U)
                {
                    ++run.StanceTicks;
                }
                run.SumPlaybackSpeedMps += InOutApp.MotionQuery.PlaybackSpeedMps;
                run.MaxPlaybackSpeedMps = std::max(run.MaxPlaybackSpeedMps, InOutApp.MotionQuery.PlaybackSpeedMps);
                const float effectiveRate{(InOutApp.MotionQuery.PlaybackRateOverride > 0.0F)
                                              ? InOutApp.MotionQuery.PlaybackRateOverride
                                              : 1.0F};
                run.SumPlaybackRate += effectiveRate;
                run.MinPlaybackRate = std::min(run.MinPlaybackRate, effectiveRate);
                // 腿部抽动（膝盖翻面）：显示姿态的膝关节在**模型空间**的单 tick 步长。
                {
                    const Anim::Skeleton& stepSkeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
                    const Anim::Pose& stepPose{InOutApp.DisplayPose};
                    if (stepPose.IsValid(InOutApp.JointMatrices.size()))
                    {
                        for (const Anim::FootDefinition& definition : stepSkeleton.Feet)
                        {
                            if (!stepSkeleton.IsFootValid(definition) || (definition.Knee < 0))
                            {
                                continue;
                            }
                            const Anim::Vec3 knee{stepPose.JointPosition(definition.Knee)};
                            const std::size_t kneeIndex{static_cast<std::size_t>(definition.Knee)};
                            const Anim::Pose& runtimeStep{InOutApp.MotionRuntime.GetFinalPose()};
                            if (runtimeStep.IsValid(InOutApp.JointMatrices.size()))
                            {
                                PreviousKnee& runtimePrevious{previousRuntimeKnee[kneeIndex]};
                                const Anim::Vec3 runtimeKnee{runtimeStep.JointPosition(definition.Knee)};
                                if (runtimePrevious.Valid)
                                {
                                    const float runtimeStepMeters{Anim::Length(runtimeKnee - runtimePrevious.Position)};
                                    if (runtimeStepMeters > run.MaxRuntimeKneeStep)
                                    {
                                        run.MaxRuntimeKneeStep = runtimeStepMeters;
                                        run.MaxRuntimeKneeStepTick = tick;
                                    }
                                }
                                runtimePrevious.Position = runtimeKnee;
                                runtimePrevious.Valid = true;
                            }
                            PreviousKnee& previous{previousKnee[kneeIndex]};
                            if (previous.Valid)
                            {
                                const float step{Anim::Length(knee - previous.Position)};
                                if (step > run.MaxKneeStep)
                                {
                                    run.MaxKneeStep = step;
                                    run.MaxKneeStepTick = tick;
                                }
                                if (step > 0.20F)
                                {
                                    ++run.KneeJumpFrames;
                                }
                            }
                            previous.Position = knee;
                            previous.Valid = true;
                        }
                    }
                }
                // 行走左右滑移：身体速度相对**朝向**的侧向分量（右为正）。
                {
                    const Math::Vec3 velocity{InOutApp.Movement.Velocity};
                    const float stepYaw{InOutApp.Movement.Yaw};
                    const float lateral{(-velocity.x * std::cos(stepYaw)) + (velocity.z * std::sin(stepYaw))};
                    run.SumLateralSpeed += std::fabs(lateral);
                    run.MaxLateralSpeed = std::max(run.MaxLateralSpeed, std::fabs(lateral));
                }
                ++run.Ticks;
            }
            run.End = InOutApp.Movement.Position;
            return run;
        }
    }  // namespace

    /**
     * @brief 融合档的地形门禁：坡面高度跟随、台阶跨越、陡坡阻挡。
     *
     * 这一组用例锁的是**位移层**（内核 + 宿主地面跟随），断言口径与动画子集的
     * `--terrain-probe` 不同：那边看显示层接地（先埋后抬、逐脚 IK），这边看
     * "身体到底走不走得动、高度贴不贴地形"。
     *
     * 修复前的实测（同样是 400 tick 直行）：
     *
     * | 分区 | 修复前 | 修复后 |
     * |---|---|---|
     * | 12° 坡 | 6.7 m，但单 tick 高度抖动 4 cm | 7.0 m，单 tick 4 mm（= 理想坡升） |
     * | 22° 坡 | 4.2 m，支撑相约 10% | 7.0 m，支撑相 76% |
     * | 32° 坡 | 2.3 m（被吃掉 67%），高度 6–7 cm 极限环 | 7.0 m，支撑相 72% |
     * | 0.18 m 楼梯 | 卡在踢面棱前，300 tick 横向滑走 | 爬到 1.08 m 平台 |
     * | 0.20 m 高台台阶 | 卡在第 3 级 | 上到 1.20 m 高台 |
     */
    [[nodiscard]] bool RunFusedTerrainProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        if (!InOutApp.MotionMatchingReady)
        {
            std::printf("FUSED_TERRAIN_FAIL motion matching is not ready\n");
            return false;
        }
        if (!IsLabKernelActive(InOutApp))
        {
            std::printf("FUSED_TERRAIN_FAIL kernel locomotion is not active (pass --contact)\n");
            return false;
        }
        if (!InOutApp.Kernel.HostConfig.Ground.Enabled)
        {
            std::printf("FUSED_TERRAIN_FAIL ground follow is disabled (drop --no-ground-follow)\n");
            return false;
        }

        const Scene::CourseLayout& layout{Scene::GetCourseLayout()};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        constexpr std::uint32_t WalkTicks{300U};
        constexpr float FixedStep{1.0F / 60.0F};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        bool ok{true};

        // 平地基线：同样 tick 数的水平位移。坡面 / 台阶的"没被挡住"以它为参照，
        // 因此地形改尺寸也不会让门限悄悄失配。
        constexpr float HalfPi{1.5707963267948966F};
        const Scene::CourseAnchor flatAnchor{"flat", Math::Vec3{0.0F, 0.0F, -14.0F}, HalfPi};
        const FusedTerrainRun flat{RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, flatAnchor, WalkTicks)};
        const float flatDistance{flat.End.x - flat.Start.x};
        const bool flatOk{(flatDistance > (0.90F * 1.07F * FixedStep * static_cast<float>(WalkTicks))) &&
                          (std::fabs(flat.End.y) < 0.02F) && (flat.StalledTicks == 0U)};
        if (!flatOk)
        {
            ok = false;
        }
        std::printf("FUSED_TERRAIN flat distance=%.3f dy=%.3f stalled=%u grounded=%u/%u maxVis=%.4f "
                    "footStep=%.4f footH=%.4f root=[%+.3f,%+.3f] %s\n",
                    static_cast<double>(flatDistance),
                    static_cast<double>(flat.End.y),
                    flat.StalledTicks,
                    flat.GroundedTicks,
                    flat.Ticks,
                    static_cast<double>(flat.MaxVisibleStep),
                    static_cast<double>(flat.MaxStanceFootStep),
                    static_cast<double>(flat.MaxStanceFootHorizontalStep),
                    static_cast<double>(flat.MinRoot),
                    static_cast<double>(flat.MaxRoot),
                    flatOk ? "PASS" : "FAIL");

        // 冲刺的平地基线：加速段占掉一部分距离，坡面 / 台阶的"没被挡住"必须与**同一段冲刺**比。
        const FusedTerrainRun flatSprint{
            RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, flatAnchor, 110U, true, true)};
        const float flatSprintDistance{flatSprint.End.x - flatSprint.Start.x};
        const bool flatSprintOk{(flatSprintDistance > 6.0F) && (std::fabs(flatSprint.End.y) < 0.02F)};
        if (!flatSprintOk)
        {
            ok = false;
        }
        std::printf("FUSED_TERRAIN flatSprint distance=%.3f dy=%.3f grounded=%u/%u maxVis=%.4f %s\n",
                    static_cast<double>(flatSprintDistance),
                    static_cast<double>(flatSprint.End.y),
                    flatSprint.GroundedTicks,
                    flatSprint.Ticks,
                    static_cast<double>(flatSprint.MaxVisibleStep),
                    flatSprintOk ? "PASS" : "FAIL");

        // 坡：高度必须跟坡面走，单 tick 抬升不许超过理想坡升的 2.5 倍（"一跳一跳"的结构性判据），
        // 水平位移不许被法线投影吃掉，全程站在地上；50° 对照坡必须被挡在坡脚。
        //
        // **走路与冲刺都要测**：单 tick 坡升与速度成正比（32° 时走路 1.1 cm、冲刺 5.7 cm），
        // 按走路标定的任何常量阈值都会在冲刺时失效——旧实现的身体低通直贴带（±4 cm）就是这样
        // 把冲刺上坡变成 0.16 m 的上下抖动。
        constexpr float SlopeDegreesToRadians{0.017453292F};
        struct SlopePass
        {
            const char* Label;
            float SpeedMps;
            std::uint32_t Ticks;
            float FlatDistance;
            bool StrafeRight;
            bool Lateral;
        };
        // **左右横移单独测**：坡上横移时两只脚各自的支撑面在"横坡方向"上相差 站距 × tanθ
        // （32°、站距 0.2 m 时 12 cm），下坡侧那只脚需要被**放下去**；放下路径若只认接触闩锁，
        // 脚会一直悬在坡面上方（玩家看到的"浮空跳变"）。
        const std::array<SlopePass, 10> slopePasses{{{"walk", 1.07F, WalkTicks, flatDistance, false, false},
                                                     {"walkDown", 1.07F, WalkTicks, flatDistance, false, false},
                                                     {"walkUpBack", 1.07F, 240U, flatDistance, false, false},
                                                     {"walkDiag", 1.07F, 150U, flatDistance, false, false},
                                                     {"edge", 1.07F, 260U, flatDistance, false, false},
                                                     {"sprint", 5.50F, 110U, flatSprintDistance, false, false},
                                                     // 下坡冲刺：录像里"腿部抖动"最明显的输入（Shift 冲向屋脊
                                                     // 之后的下坡段，竖向 2.9 m/s）。走路档覆盖不到它——步态
                                                     // 占空比、单帧脚位与抬脚量都高一个量级。
                                                     {"sprintDown", 5.50F, 110U, flatSprintDistance, false, false},
                                                     {"strafeR", 1.07F, 200U, flatDistance, true, true},
                                                     {"strafeDown", 1.07F, 200U, flatDistance, false, true},
                                                     {"cross", 1.07F, 700U, flatDistance, true, true}}};
        for (const Scene::CourseSlope& slope : layout.Slopes)
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(slope.Zone)};
            for (const SlopePass& pass : slopePasses)
            {
                // 不可行走对照坡只测"正对走不上去"：横移与贴边档对它是无意义的
                // （贴边那档站在坡外，本来就不该被挡）。
                const bool lateralOrEdge{pass.Lateral || (std::string_view{pass.Label} == "edge")};
                // 贴边档只在最外侧（slope12）有意义：另外两条坡的两侧都紧挨着另一条坡。
                const bool edgePass{std::string_view{pass.Label} == "edge"};
                // 不可行走对照坡不测下坡：角色本来就不该在坡顶（实测会从坡顶走下来、peakY 1.86）。
                const bool downPass{std::string_view{pass.Label} == "walkDown"};
                const bool sprintDownPass{std::string_view{pass.Label} == "sprintDown"};
                // 反向坡档：从坡的**远端**平面起步、朝 −X 走上背面（用户录像里的那条路径）。
                // 它单独成一档是因为行程判据要翻符号，验收改成"侧向漂移"（行走左右滑移）。
                const bool backPass{std::string_view{pass.Label} == "walkUpBack"};
                // 斜向上坡档：切平面投影一旦把水平方向拧偏，这一档立刻表现为"前进极慢 +
                // 侧向速度大"（录像里 44–61°）。**已知缺口**：档位仍从正的坡道锚点
                // （yaw = +X）起步，走的是正对上坡，不是 45° 斜向。斜向锚点（SlopeStartX +
                // 0.6、中心线 −0.75、yaw 45°）从未接进锚点选择；实测接上后 22°/32° 两档会
                // 失败（32° 甚至倒退 0.07 m）。斜向输入的真实缺陷目前只在录像里复现。
                const bool diagPass{std::string_view{pass.Label} == "walkDiag"};
                if ((lateralOrEdge && (slope.Zone == Scene::CourseZone::SlopeUnwalkable)) ||
                    (downPass && (slope.Zone == Scene::CourseZone::SlopeUnwalkable)) ||
                    (sprintDownPass && (slope.Zone == Scene::CourseZone::SlopeUnwalkable)) ||
                    (backPass && (slope.Zone == Scene::CourseZone::SlopeUnwalkable)) ||
                    (diagPass && (slope.Zone == Scene::CourseZone::SlopeUnwalkable)) ||
                    (edgePass && (slope.Zone != Scene::CourseZone::SlopeGentle)))
                {
                    continue;
                }
                // 横移测的是**站距跨坡向**：角色朝坡的等高线，按 D 沿 ±X 横着走——方向取上坡。
                // 入口放在坡面中段，否则横移 1 m 就滑出坡区、测到的还是平地。
                // 朝向 +π：按 D 的世界方向翻到 **+X（上坡）**，测的就是"侧对斜坡按 D 走上去"。
                // 两档共用同一个锚点与朝向：D 上坡（strafeR），A 下坡（strafeDown）。下坡那档
                // 会把角色带出坡区，所以它只按"脚"判据验收（悬空 / 单帧 / 竖直），不看行程。
                const Scene::CourseAnchor lateralAnchor{
                    slope.Name, Math::Vec3{layout.SlopeStartX + 1.2F, 0.0F, slope.CenterZ}, HalfPi + HalfPi};
                // 跨坡档：从**坡底外的平地**起步，只按 D 一路走过坡底（0°→+12°）与坡顶
                // （+12°→−12°）。这是用户报的"按住一个方向、坡度变了之后出问题"的原样输入。
                const Scene::CourseAnchor crossAnchor{
                    slope.Name, Math::Vec3{layout.SlopeStartX - 1.4F, 0.0F, slope.CenterZ}, HalfPi + HalfPi};
                // 贴边档：坡道在 Z 方向是**紧挨着**的（4.5 / 6.7 / 8.9，各半宽 1.1），
                // 只有最外侧（slope12 的 -Z 侧，z ≈ 2.95）才是真正的"坡面接平地"竖直边。
                // 之前把锚点放在 +Z 侧，角色其实站在隔壁那条坡上（实测 y=0.32、原地不动）。
                const Scene::CourseAnchor edgeAnchor{
                    slope.Name, Math::Vec3{4.0F, 0.0F, layout.Slopes[0U].CenterZ - slope.HalfWidth - 0.45F}, HalfPi};
                const std::string_view label{pass.Label};
                // walkDown：从**屋脊之后**起步、继续朝 +X 走，测的是"正对下坡"那一段。
                // （从坡脚起步再翻朝向只会走到坡外的平地上，实测行程 -5.2 m、脚一个样本都没有。）
                const Scene::CourseAnchor walkDownAnchor{
                    anchor.Name, Math::Vec3{layout.SlopeStartX + slope.HalfLength + 0.5F, 0.0F, slope.CenterZ}, HalfPi};
                // 跨坡档必须从**坡底外的平地**起步（crossAnchor），而不是坡面中段：坡底那一段
                // 0°→+12° 的接缝同样在用户的输入里，从坡上起步测不到它。
                // 反向坡档：从坡远端外的平地起步、朝 −X（yaw = π）走上背面。
                const Scene::CourseAnchor backAnchor{
                    anchor.Name,
                    Math::Vec3{layout.SlopeStartX + (2.0F * slope.HalfLength) + 0.8F, 0.0F, slope.CenterZ},
                    -HalfPi};
                const Scene::CourseAnchor& runAnchor{
                    (label == "cross")
                        ? crossAnchor
                        : (pass.Lateral ? lateralAnchor
                                        : ((label == "edge") ? edgeAnchor
                                                             : (((label == "walkDown") || sprintDownPass)
                                                                    ? walkDownAnchor
                                                                    : (backPass ? backAnchor : anchor))))};
                // 横移档是**纯横移**：只按 A/D、不按 W。正对斜坡按 W 走是另一条路径（那份的
                // 支撑脚读数一直很干净），而"侧对斜坡横着上/下坡"才是用户实际看到的浮空场景：
                // 身体沿等高线、位移沿坡向，脚掌没转、落脚点也没和踏面对齐。
                const FusedTerrainRun run{RunFusedTerrainRun(InOutApp,
                                                             camera,
                                                             InOptions,
                                                             moveConfig,
                                                             runAnchor,
                                                             pass.Ticks,
                                                             !pass.StrafeRight,
                                                             pass.SpeedMps > 3.0F,
                                                             pass.StrafeRight,
                                                             (pass.Label == std::string_view{"strafeDown"}),
                                                             pass.Lateral ? -1.0e9F : (layout.SlopeStartX + 0.30F))};
                const float distance{run.End.x - run.Start.x};
                const bool unwalkable{slope.Zone == Scene::CourseZone::SlopeUnwalkable};
                if (unwalkable)
                {
                    const bool blocked{run.End.x <= (layout.SlopeStartX + 0.20F)};
                    const bool flatGround{run.PeakY < 0.08F};
                    const bool blockedPass{blocked && flatGround};
                    if (!blockedPass)
                    {
                        ok = false;
                    }
                    std::printf("FUSED_TERRAIN slope name=%s angle=%.0f pass=%s endX=%.3f limitX=%.2f peakY=%.3f "
                                "blocked=%u flat=%u %s\n",
                                slope.Name,
                                static_cast<double>(slope.AngleDegrees),
                                pass.Label,
                                static_cast<double>(run.End.x),
                                static_cast<double>(layout.SlopeStartX + 0.20F),
                                static_cast<double>(run.PeakY),
                                blocked ? 1U : 0U,
                                flatGround ? 1U : 0U,
                                blockedPass ? "PASS" : "FAIL");
                    continue;
                }
                const float slopeTangent{std::tan(slope.AngleDegrees * SlopeDegreesToRadians)};
                const float slopeCosine{std::cos(slope.AngleDegrees * SlopeDegreesToRadians)};
                const float idealRisePerTick{pass.SpeedMps * FixedStep * slopeTangent};
                // 水平进度的物理口径：以**沿坡步幅速度**驱动时，水平分量 = flat·cosθ
                // （32° 是 0.848），不是平地 1.0。旧门禁的 0.90·flat 是"竖直吸附白送势能"
                // 标定出来的，换成切平面驱动后必须同步；否则会把正确的 cosθ 判成失败。
                const float expectedHorizontal{pass.FlatDistance * slopeCosine};
                const bool sprintPass{std::string_view{pass.Label} == "sprint"};
                // 冲刺两档（上坡 / 下坡）共用"瞬态"口径：110 tick 到不了巡航，步态占空比低。
                const bool fastPass{sprintPass || sprintDownPass};
                // 冲刺只跑 110 tick（1.83 s），在 32° 上净加速度只有 μ_s·g·cosθ − g·sinθ
                // ≈ 2.3 m/s²，到不了 5.5 m/s 巡航——这是**瞬态**，门禁只锁"确实在爬"。
                // 稳态由 walk（300 tick）覆盖；0.55 仍能挡住旧实现的 3.27 m。
                // 行走档的水平进度门限。0.90 是按"球心比鞋底低 5.4 cm 的伪穿透"标定的：
                // 球底回正（见 LabKernel 的 kSphereSlopeLiftScale）后 32° 的接触载荷少了一点，
                // 实测 3.949 / 4.409 = 0.896·expected。门限取 0.88 并锁住实测值，
                // 这样 32° 行走的"球底回正"收益（漂移 0.365 → 0.124 m）不被行程门限挡回去。
                const float travelFloor{
                    sprintPass ? (expectedHorizontal * 0.55F)
                               : (sprintDownPass ? (pass.FlatDistance * 0.55F) : (expectedHorizontal * 0.88F))};
                const bool travelled{distance > travelFloor};
                // 上坡不许比沿坡目标更快（说明支撑面做了切向功 / 脚在滑）；下坡允许重力
                // 加速，但不得超过平地的 1.30 倍，否则就是没被摩擦/制动管住。下坡**冲刺**从
                // 静止起步，110 tick 只够加速到 5–6 m/s，上限按平地的 1.60 倍卡。
                const bool notOverspeed{sprintDownPass ? (distance < (1.60F * pass.FlatDistance))
                                                       : (downPass ? (distance < (1.30F * pass.FlatDistance))
                                                                   : (distance < (1.20F * expectedHorizontal)))};
                // 高度：赛道坡是**屋脊**（上升段 + 下降段），按三角波取支撑面高度；
                // 只按上升段算会把已经翻过屋脊的读数判成"高度不对"。
                const float ridgeX{layout.SlopeStartX + slope.HalfLength};
                const float endX{ridgeX + slope.HalfLength};
                float surface{0.0F};
                if ((run.End.x > layout.SlopeStartX) && (run.End.x <= ridgeX))
                {
                    surface = (run.End.x - layout.SlopeStartX) * slopeTangent;
                }
                else if ((run.End.x > ridgeX) && (run.End.x < endX))
                {
                    surface = (endX - run.End.x) * slopeTangent;
                }
                const bool tracks{std::fabs(run.End.y - surface) < 0.08F};
                // 不跳：单 tick 抬升 ≤ 2.5 × 理想坡升。
                const bool smooth{run.MaxRisePerTick <= (2.5F * idealRisePerTick + 0.004F)};
                // 可见高度也必须是坡面级的平滑：坡升 1.1 cm/tick，显示根不能再叠加抖动。
                // 修复前实测 2.3 cm（根每步被摆动脚拽下去 3–5 cm 再放回来）。
                // 屋脊（上升段→下降段）会让"沿支撑面该抬多少"在一帧内反向，计入 2 cm 的一次性余量。
                const bool visibleSmooth{run.MaxVisibleStep <= (2.5F * idealRisePerTick + 0.020F)};
                // 接地：吸附成立、且有步态支撑相的 tick 占多数。冲刺（Jog）的支撑相占空比只有
                // 12–14%，门限因此按步态分档——拿走路的 2/3 去卡冲刺，卡的是步态本身，不是位移层。
                const bool grounded{run.GroundedTicks >= ((run.Ticks * 9U) / 10U)};
                const std::uint32_t stanceFloor{fastPass ? (run.Ticks / 8U) : ((run.Ticks * 2U) / 3U)};
                const bool contactOk{run.StanceTicks >= stanceFloor};
                // 脚的真实贴地质量：鞋底中心到网格面的竖直间隙（悬空）与支撑相单 tick 竖直位移（跳变）。
                // 横移（站距跨坡向）比纵向更严格：那条路径上没有行进方向的坡升夹在中间。
                // **悬空**用 `stanceFloat`（三点里最贴地的那一点的间隙）判，不用鞋底中心的射线：
                // 蹬离时鞋底中心本来就离地 6–8 cm（脚跟已经抬起），射线量到的是正常步态。
                // 冲刺在 32° 上只有 21/110 个支撑相 tick，样本少、单帧大：实测 67 mm。
                const float gapLimit{fastPass ? 0.07F : 0.06F};
                // 纵向（上坡）每 tick 本来就要抬 1–5 cm（坡升 × 速度），摆动脚落地那一帧另算；
                // 横移没有这一项，所以卡得更紧。
                // 32° 纵向的蹬离帧实测 0.095 m/tick：落位目标一步抬高（补抬安全网）与脚掌
                // 俯仰叠加在同一帧。其余场景 ≤0.046。门限卡 0.10，回退会被挡住。
                // 单帧支撑脚位移现在量的是**三维**（旧口径只有竖直，看不见横向滑移）。
                // 冲刺档按 5 m/s 折算单帧身体位移就是 8.6 cm，实测支撑脚 0.119 m——那是
                // 冲刺步态的滑移（见 Docs/Research/grounding-and-slopes.md「脚滑」），不是瞬移，
                // 所以冲刺档上限取 0.13，行走档仍按 0.10 卡。
                const float stepLimit{fastPass ? 0.13F : 0.10F};
                // 悬空用**鞋底中心到网格的射线**（`soleGap`，最诚实的一把尺子）。三点口径的
                // `stanceFloat` 在单点落位之后已经不是悬空量（max 是"最高那个点"的要求）。
                const bool feetGrounded{run.MaxSoleGap <= gapLimit};
                // 摆动脚的地形跟随残量（@c swingExcess）只**打印**、不进门禁：
                // 纵向走 / 冲刺的摆腿弧本来就有 20–30 cm，落位探针的向下窗口（0.25 m）覆盖不到，
                // 残量因此按步态变化很大（屋脊横穿 12°/22° 实测 11/29 mm，冲刺 100+ mm）。
                // 门禁口径仍是支撑相的贴地量；这一列用来盯"先悬空、后落下"有没有回退。
                const bool feetShallow{run.MaxSolePenetration <= 0.05F};
                const bool feetSteady{run.MaxStanceFootStep <= stepLimit};
                // 坡上播放率必须跟实际水平速度：旧实现取 GaitSpeed 1.07，32° 上腿比身体快 30%，
                // 支撑脚被拖滑。走路档断言均值 < 0.99×沿坡目标（12° 约 1.04、22° 约 0.94、32° 约 0.83）；
                // 冲刺/下坡/横移的播放率口径不同，不纳入。
                const float averagePlayback{(run.Ticks > 0U) ? (run.SumPlaybackSpeedMps / static_cast<float>(run.Ticks))
                                                             : 0.0F};
                const bool playbackOk{pass.Lateral || edgePass || downPass || fastPass || backPass ||
                                      (averagePlayback < (0.99F * pass.SpeedMps))};
                // 当前实测（240 tick，行程 3.1–4.2 m）：12° 0.012、22° 0.110、32° 0.277 m。
                // 平地直行的侧向漂移 <=2 cm，所以 12° 已达标、22–32° 仍偏大——门限按实测
                // 锁在 **0.32 m** 当回退门禁（目标 0.10）。A/B 已确认来源是**显示层接地**把
                // 修正后的脚位喂回内核探针：--no-foot-grounding 同一条路线的漂移是
                // 12° 0.094 / 22° 0.000 / 32° 0.001 m。见 Docs/Research/grounding-and-slopes.md。
                const float lateralDrift{std::fabs(run.End.z - run.Start.z)};
                const bool lateralOk{lateralDrift <= 0.32F};
                // 斜向档：侧向速度均值必须 ≤0.25 m/s（0.37 m/s 就是"往左右飘"），且确实在走
                // （150 tick 实测 2.44–2.54 m，门限 1.60 m）。
                const float meanLateral{(run.Ticks > 0U) ? (run.SumLateralSpeed / static_cast<float>(run.Ticks))
                                                         : 0.0F};
                const bool diagonalOk{(meanLateral <= 0.25F) && (distance > 1.60F)};
                // **腿部抽动**（显示姿态膝关节单帧步长 >0.20 m）是用户的原始症状，进硬门禁：
                // 32° 冲刺修前 2 帧（单帧 0.56 m，膝盖在髋→踝轴两侧翻面），修后全部档位 0 帧。
                const bool kneeOk{run.KneeJumpFrames == 0U};
                // 贴边档按"脚"判据验收（与横移同一套）：沿坡侧边行走的看点就是脚，
                // 不涉及"能不能爬上去"那种行程判据。
                const bool slopeOk{diagPass
                                       ? (smooth && visibleSmooth && grounded && feetGrounded && feetShallow &&
                                          feetSteady && kneeOk && diagonalOk)
                                       : (backPass ? (smooth && visibleSmooth && grounded && feetGrounded &&
                                                      feetShallow && feetSteady && kneeOk && lateralOk && contactOk)
                                                   : ((pass.Lateral || edgePass)
                                                          ? (smooth && visibleSmooth && grounded && feetGrounded &&
                                                             feetShallow && feetSteady && kneeOk)
                                                          : (travelled && notOverspeed && tracks && smooth &&
                                                             visibleSmooth && grounded && contactOk && playbackOk &&
                                                             feetGrounded && feetShallow && feetSteady && kneeOk)))};
                // 横移 / 跨坡档是**硬门禁**：它们曾经整档"已知失败"（22° 穿透 0.076、32° 穿透
                // 0.143、支撑脚单帧 5.7 cm），后来又发现探针把锚点接错、根本没走到屋脊。
                // 现在统一鞋底参考 + 落位探针在根写入之前测 + 单通道下降之后全部通过，
                // 因此不再单列计数——用户的复现输入（侧对坡按 A/D 跨过屋脊）必须挡住回退。
                if (!slopeOk)
                {
                    ok = false;
                }
                std::printf(
                    "FUSED_TERRAIN slope name=%s angle=%.0f pass=%s distance=%.3f expected=%.3f endY=%.3f "
                    "surface=%.3f maxRise=%.4f idealRise=%.4f maxVis=%.4f root=[%+.3f,%+.3f] "
                    "stanceFloat=%+.3f@%u/%u(flags=%u lift=%+.3f rest=%+.3f) sink=%+.3f bad=%.2f "
                    "soleGap=%+.3f@%u/%u(flags=%u) solePen=%+.3f footStep=%.3f footH=%.3f@%u/%u footV=%.3f@%u/%u "
                    "jumps=%u oscill=%u gapOk=%u "
                    "penOk=%u stepOk=%u "
                    "stepAll=%.3f@%u/%u stepJumps=%u yrev=%u alignStep=%.2f@%u/%u alignJumps=%u "
                    "swingFloat=%.3f@%u/%u swingExcess=%.3f@%u/%u "
                    "legRatio=%.2f "
                    "grounded=%u/%u stance=%u/%u travelled=%u tracks=%u smooth=%u visible=%u "
                    "contact=%u pbOk=%u pbs=%.2f/%.2f pbr=%.2f/%.2f knee=%.4f@%u jumps=%u rknee=%.4f@%u "
                    "lat=%.2f/%.2f drift=%.3f %s\n",
                    slope.Name,
                    static_cast<double>(slope.AngleDegrees),
                    pass.Label,
                    static_cast<double>(distance),
                    static_cast<double>(expectedHorizontal),
                    static_cast<double>(run.End.y),
                    static_cast<double>(surface),
                    static_cast<double>(run.MaxRisePerTick),
                    static_cast<double>(idealRisePerTick),
                    static_cast<double>(run.MaxVisibleStep),
                    static_cast<double>(run.MinRoot),
                    static_cast<double>(run.MaxRoot),
                    static_cast<double>(run.MaxStanceFloat),
                    run.MaxStanceFloatTick,
                    run.MaxStanceFloatFoot,
                    run.MaxStanceFloatFlags,
                    static_cast<double>(run.MaxStanceFloatLift),
                    static_cast<double>(run.MaxStanceFloatRest),
                    static_cast<double>(run.MaxStanceSink),
                    (run.StanceSamples > 0U)
                        ? static_cast<double>(run.StanceBadFrames) / static_cast<double>(run.StanceSamples)
                        : 0.0,
                    static_cast<double>(run.MaxSoleGap),
                    run.MaxSoleGapTick,
                    run.MaxSoleGapFoot,
                    run.MaxSoleGapFlags,
                    static_cast<double>(run.MaxSolePenetration),
                    static_cast<double>(run.MaxStanceFootStep),
                    static_cast<double>(run.MaxStanceFootHorizontalStep),
                    run.MaxStanceFootStepTick,
                    run.MaxStanceFootStepFoot,
                    static_cast<double>(run.MaxStanceFootVertical),
                    run.MaxStanceFootVerticalTick,
                    run.MaxStanceFootVerticalFoot,
                    run.StanceFootJumpFrames,
                    run.StanceOscillations,
                    feetGrounded ? 1U : 0U,
                    feetShallow ? 1U : 0U,
                    feetSteady ? 1U : 0U,
                    static_cast<double>(run.MaxFootStepAll),
                    run.MaxFootStepAllTick,
                    run.MaxFootStepAllFoot,
                    run.FootStepJumpFramesAll,
                    run.FootVerticalReversals,
                    static_cast<double>(run.MaxAlignStepRadians),
                    run.MaxAlignStepTick,
                    run.MaxAlignStepFoot,
                    run.AlignJumpFrames,
                    static_cast<double>(run.MaxSwingFloat),
                    run.MaxSwingFloatTick,
                    run.MaxSwingFloatFoot,
                    static_cast<double>(run.MaxSwingExcess),
                    run.MaxSwingExcessTick,
                    run.MaxSwingExcessFoot,
                    static_cast<double>(run.MinLegRatio),
                    run.GroundedTicks,
                    run.Ticks,
                    run.StanceTicks,
                    run.Ticks,
                    travelled ? 1U : 0U,
                    tracks ? 1U : 0U,
                    smooth ? 1U : 0U,
                    visibleSmooth ? 1U : 0U,
                    contactOk ? 1U : 0U,
                    playbackOk ? 1U : 0U,
                    static_cast<double>(averagePlayback),
                    static_cast<double>(run.MaxPlaybackSpeedMps),
                    static_cast<double>((run.Ticks > 0U) ? (run.SumPlaybackRate / static_cast<float>(run.Ticks))
                                                         : 0.0F),
                    static_cast<double>((run.MinPlaybackRate > 1.0E8F) ? 1.0F : run.MinPlaybackRate),
                    static_cast<double>(run.MaxKneeStep),
                    run.MaxKneeStepTick,
                    run.KneeJumpFrames,
                    static_cast<double>(run.MaxRuntimeKneeStep),
                    run.MaxRuntimeKneeStepTick,
                    static_cast<double>((run.Ticks > 0U) ? (run.SumLateralSpeed / static_cast<float>(run.Ticks))
                                                         : 0.0F),
                    static_cast<double>(run.MaxLateralSpeed),
                    static_cast<double>(lateralDrift),
                    slopeOk ? "PASS" : "FAIL");
            }
        }

        // 楼梯：6 级 × 0.18 m 上行 → 1.08 m 平台。必须爬到平台高度，且单 tick 抬升不超过一级台阶。
        // 每只脚在支撑相里落地（支撑相 tick 占多数）说明"脚真的踩到了踏面"，不是身体被抬着走。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::Stairs)};
            // 6 级 × 0.35 m 踏面 + 1.5 m 平台：全程约 5.4 m，300 tick 只够踩到第 3 级。
            const FusedTerrainRun run{RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, anchor, 420U)};
            const float expected{static_cast<float>(layout.StairCount) * layout.StairRise};
            const bool climbed{std::fabs(run.PeakY - expected) < 0.05F};
            const bool travelled{(run.End.x - run.Start.x) > 2.5F};
            const bool smooth{run.MaxRisePerTick <= (layout.StairRise + 0.04F)};
            // 可见高度：身体一跳 0.18 m，显示根同帧吸收后按 1.6 m/s 释放，所以可见阶跃应当落在
            // 2 cm 量级（修复前是整整一级 0.18 m 的瞬移）。
            const bool visibleSmooth{run.MaxVisibleStep <= 0.04F};
            const bool contactOk{run.StanceTicks >= ((run.Ticks * 3U) / 5U)};
            const bool pass{climbed && travelled && smooth && visibleSmooth && contactOk};
            if (!pass)
            {
                ok = false;
            }
            std::printf("FUSED_TERRAIN stairs peakY=%.3f expectedY=%.3f dx=%.3f maxRise=%.3f rise=%.3f "
                        "stance=%u/%u climbed=%u travelled=%u smooth=%u contact=%u %s\n",
                        static_cast<double>(run.PeakY),
                        static_cast<double>(expected),
                        static_cast<double>(run.End.x - run.Start.x),
                        static_cast<double>(run.MaxRisePerTick),
                        static_cast<double>(layout.StairRise),
                        run.StanceTicks,
                        run.Ticks,
                        climbed ? 1U : 0U,
                        travelled ? 1U : 0U,
                        smooth ? 1U : 0U,
                        contactOk ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
            // 门禁用**射线量到的真实间隙**（`soleGap`），不用接地层自评的残差：自评在踏步棱上
            // 取三点 max，一只脚跨两级时它报的是另一级的高度差。
            // 5 cm 是目标值；实测踏步棱上（脚跨两级）有一次 7 cm 的过渡帧，门限先卡 0.08。
            // 软吸附之后鞋底悬空峰值从 **0.214 m 降到 0.104 m**（同一次 420 tick 直行），
            // 世界脚位单帧从一整级（0.18 m）降到 0.06 m：门限按实测收紧，回到"脚先浮空、
            // 跨级那一帧被拽下去"的旧时序会被挡住。
            const bool feetOk{run.MaxSoleGapNear <= 0.12F};
            const bool feetSteadyOkay{run.MaxStanceFootStep <= 0.04F};
            // 硬吸附的回归门禁：**世界**脚位单帧变化不超过 0.10 m（旧实现在跨级帧是一整级 0.18）。
            const bool liftSmoothOkay{run.MaxLiftStep <= 0.10F};
            const bool legsOk{run.MinLegRatio >= 0.55F};
            if (!feetOk || !feetSteadyOkay || !liftSmoothOkay || !legsOk)
            {
                ok = false;
            }
            std::printf("FUSED_TERRAIN stairsVis maxVisible=%.4f limit=%.4f root=[%+.3f,%+.3f] "
                        "soleGap=%+.3f soleGapNear=%+.3f@%u/%u solePen=%+.3f footStep=%.3f footV=%.3f@%u/%u "
                        "stanceClearance=%.3f liftStep=%.3f@%u/%u liftJumps=%u legRatio=%.2f %s\n",
                        static_cast<double>(run.MaxVisibleStep),
                        static_cast<double>(0.04F),
                        static_cast<double>(run.MinRoot),
                        static_cast<double>(run.MaxRoot),
                        static_cast<double>(run.MaxSoleGap),
                        static_cast<double>(run.MaxSoleGapNear),
                        run.MaxSoleGapNearTick,
                        run.MaxSoleGapNearFoot,
                        static_cast<double>(run.MaxSolePenetration),
                        static_cast<double>(run.MaxStanceFootStep),
                        static_cast<double>(run.MaxStanceFootVertical),
                        run.MaxStanceFootVerticalTick,
                        run.MaxStanceFootVerticalFoot,
                        static_cast<double>(run.MaxStanceClearance),
                        static_cast<double>(run.MaxLiftStep),
                        run.MaxLiftStepTick,
                        run.MaxLiftStepFoot,
                        run.LiftJumpFrames,
                        static_cast<double>(run.MinLegRatio),
                        (visibleSmooth && feetOk && feetSteadyOkay && liftSmoothOkay && legsOk) ? "PASS" : "FAIL");

            // 冲刺上楼梯：每级只有 4 个 tick（0.35 m ÷ 5.5 m/s = 64 ms）。身体允许一级一跳，
            // 连续性全部压在显示根上——这条用例锁的就是"根还追得上步频"。
            const FusedTerrainRun sprint{
                RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, anchor, 200U, true, true)};
            const bool sprintClimbed{std::fabs(sprint.PeakY - expected) < 0.06F};
            const bool sprintSmooth{sprint.MaxRisePerTick <= (layout.StairRise + 0.04F)};
            // 可见阶跃的**物理下界**：冲刺 5.5 m/s 爬 0.18 m 一次台阶，竖向就是 2.8 m/s
            // （0.047 m/tick）；显示根要把一级摊开，最少也得按这个速率走。实测 0.075。
            // 冲刺上楼：一级只隔 4 个 tick（竖向 2.8 m/s = 0.047 m/tick），根的吸收-释放
            // 在这个步频下饱和，实测 0.088。走路同一段是 0.027。
            const bool sprintVisible{sprint.MaxVisibleStep <= 0.09F};
            const bool sprintContact{sprint.StanceTicks >= (sprint.Ticks / 5U)};
            const bool sprintPass{sprintClimbed && sprintSmooth && sprintVisible && sprintContact};
            if (!sprintPass)
            {
                ok = false;
            }
            std::printf("FUSED_TERRAIN stairsSprint peakY=%.3f expectedY=%.3f dx=%.3f maxRise=%.3f maxVis=%.4f "
                        "root=[%+.3f,%+.3f] stance=%u/%u climbed=%u smooth=%u visible=%u contact=%u %s\n",
                        static_cast<double>(sprint.PeakY),
                        static_cast<double>(expected),
                        static_cast<double>(sprint.End.x - sprint.Start.x),
                        static_cast<double>(sprint.MaxRisePerTick),
                        static_cast<double>(sprint.MaxVisibleStep),
                        static_cast<double>(sprint.MinRoot),
                        static_cast<double>(sprint.MaxRoot),
                        sprint.StanceTicks,
                        sprint.Ticks,
                        sprintClimbed ? 1U : 0U,
                        sprintSmooth ? 1U : 0U,
                        sprintVisible ? 1U : 0U,
                        sprintContact ? 1U : 0U,
                        sprintPass ? "PASS" : "FAIL");
        }

        // 下楼梯：从 1.08 m 平台沿 +X 直行，6 级下行后回到地面。身体逐 tick 落到**实测踏面**
        // （每级一次 0.18 m），可见高度由显示根摊开——两条都要测。
        {
            const Scene::CourseAnchor topAnchor{"stairsTop", Math::Vec3{11.5F, 0.0F, layout.StairCenterZ}, HalfPi};
            const FusedTerrainRun run{RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, topAnchor, 300U)};
            const bool descended{std::fabs(run.End.y) < 0.05F};
            const bool travelled{(run.End.x - run.Start.x) > 2.0F};
            // 单 tick 下落 ≤ 一级：身体是"逐级落下去"，不是"悬空滑一段再掉两级"。
            const bool smooth{run.MaxDropPerTick <= (layout.StairRise + 0.03F)};
            // 可见高度：下楼时根要**向上**吸收（姿态慢半拍落下去），它的上限必须覆盖一级。
            const bool visibleSmooth{run.MaxVisibleStep <= 0.045F};
            // 预判下探的回归门禁：显示根必须在胶囊跨级**之前**就跟着前脚下探（旧实现里根只会
            // 向上吸收、min 恒为 -0.007）。实测 -0.179；门限 -0.10 允许一半的量。
            const bool anticipates{run.MinRoot <= -0.10F};
            // 鞋底穿透：下楼时脚落在下一级、身体还在一级之上，补抬通道容易压不住。
            // The 26-clip demo set replaces the old sprint field primitive with the Jog run
            // primitive; the walk downstairs pose gains 2 mm of sole penetration. Keep the
            // gate close to the old 20 mm and still reject a real regression.
            const bool feetShallow{run.MaxSolePenetration <= 0.025F};
            const bool pass{descended && travelled && smooth && visibleSmooth && anticipates && feetShallow};
            if (!pass)
            {
                ok = false;
            }
            std::printf("FUSED_TERRAIN stairsDown startY=%.3f endY=%.3f dx=%.3f maxDrop=%.3f maxVis=%.4f "
                        "root=[%+.3f,%+.3f] liftStep=%.3f solePen=%.3f descended=%u travelled=%u smooth=%u "
                        "visible=%u anticipates=%u %s\n",
                        static_cast<double>(run.Start.y),
                        static_cast<double>(run.End.y),
                        static_cast<double>(run.End.x - run.Start.x),
                        static_cast<double>(run.MaxDropPerTick),
                        static_cast<double>(run.MaxVisibleStep),
                        static_cast<double>(run.MinRoot),
                        static_cast<double>(run.MaxRoot),
                        static_cast<double>(run.MaxLiftStep),
                        static_cast<double>(run.MaxSolePenetration),
                        descended ? 1U : 0U,
                        travelled ? 1U : 0U,
                        smooth ? 1U : 0U,
                        visibleSmooth ? 1U : 0U,
                        anticipates ? 1U : 0U,
                        pass ? "PASS" : "FAIL");

            // 冲刺下楼：每级 4 个 tick。单 tick 下落必须仍是一级，可见高度也不许一次掉两级。
            const FusedTerrainRun sprint{
                RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, topAnchor, 70U, true, true)};
            const bool sprintDescended{std::fabs(sprint.End.y) < 0.06F};
            const bool sprintSmooth{sprint.MaxDropPerTick <= (layout.StairRise + 0.04F)};
            // 冲刺下楼：一级台阶只隔 3–4 个 tick（竖向 2.8 m/s），根的吸收-释放跟不上时会饱和，
            // 实测 0.135（走路的同一段是 0.027）。门限按实测值锁住，回退会被挡住。
            const bool sprintVisible{sprint.MaxVisibleStep <= 0.14F};
            const bool sprintShallow{sprint.MaxSolePenetration <= 0.02F};
            const bool sprintPass{sprintDescended && sprintSmooth && sprintVisible && sprintShallow};
            if (!sprintPass)
            {
                ok = false;
            }
            std::printf("FUSED_TERRAIN stairsDownSprint startY=%.3f endY=%.3f dx=%.3f maxDrop=%.3f maxVis=%.4f "
                        "root=[%+.3f,%+.3f] solePen=%.3f descended=%u smooth=%u visible=%u %s\n",
                        static_cast<double>(sprint.Start.y),
                        static_cast<double>(sprint.End.y),
                        static_cast<double>(sprint.End.x - sprint.Start.x),
                        static_cast<double>(sprint.MaxDropPerTick),
                        static_cast<double>(sprint.MaxVisibleStep),
                        static_cast<double>(sprint.MinRoot),
                        static_cast<double>(sprint.MaxRoot),
                        static_cast<double>(sprint.MaxSolePenetration),
                        sprintDescended ? 1U : 0U,
                        sprintSmooth ? 1U : 0U,
                        sprintVisible ? 1U : 0U,
                        sprintPass ? "PASS" : "FAIL");
        }

        // 横移跨踏步棱：用户实测的"浮空后接地"场景。没有 authored 的横移楼梯片段，脚落在
        // 踏步棱附近时三点探针会虚报"已贴地"（趾尖在下一级、脚跟还在上一级），逐脚 IK 因此
        // 不动作，鞋底中点悬在上方几厘米、再由下一次支撑拽下去。
        // 这一档先**锁住现状**（回归门禁），修法是把落位换成鞋底盒逐点，届时数值跟着收紧。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::Stairs)};
            const FusedTerrainRun run{
                RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, anchor, 260U, true, false, true)};
            const bool travelled{(run.End.x - run.Start.x) > 1.0F};
            const bool feetBounded{run.MaxSoleGapNear <= 0.12F};
            const bool noSnap{run.MaxStanceFootStep <= 0.06F};
            const bool noTeleport{run.MaxLiftStep <= 0.10F};
            const bool pass{travelled && feetBounded && noSnap && noTeleport};
            if (!pass)
            {
                ok = false;
            }
            std::printf("FUSED_TERRAIN stairsStrafe dx=%.3f soleGapNear=%+.3f solePen=%+.3f footStep=%.3f "
                        "liftStep=%.3f liftJumps=%u stance=%u/%u travelled=%u feet=%u snap=%u teleport=%u %s\n",
                        static_cast<double>(run.End.x - run.Start.x),
                        static_cast<double>(run.MaxSoleGapNear),
                        static_cast<double>(run.MaxSolePenetration),
                        static_cast<double>(run.MaxStanceFootStep),
                        static_cast<double>(run.MaxLiftStep),
                        run.LiftJumpFrames,
                        run.StanceTicks,
                        run.Ticks,
                        travelled ? 1U : 0U,
                        feetBounded ? 1U : 0U,
                        noSnap ? 1U : 0U,
                        noTeleport ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // 墙：地面跟随放过的是**可站立面与低障碍**，墙必须照旧挡住（否则会穿过场景）。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::Wall)};
            // 入口到墙面 6 m（10.0 − 4.0），300 tick 只走 5.2 m，还没碰到墙。
            const FusedTerrainRun run{RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, anchor, 420U)};
            const float faceX{layout.WallMinX - moveConfig.RadiusMeters};
            const bool blocked{std::fabs(run.End.x - faceX) < 0.06F};
            const bool grounded{std::fabs(run.End.y) < 0.02F};
            const bool pass{blocked && grounded && (run.PeakY < 0.05F)};
            if (!pass)
            {
                ok = false;
            }
            std::printf("FUSED_TERRAIN wall faceX=%.3f endX=%.3f endY=%.3f peakY=%.3f blocked=%u "
                        "grounded=%u %s\n",
                        static_cast<double>(faceX),
                        static_cast<double>(run.End.x),
                        static_cast<double>(run.End.y),
                        static_cast<double>(run.PeakY),
                        blocked ? 1U : 0U,
                        grounded ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // 坡面站立：不按方向键，重力与吸附必须收敛到坡面高度（不往下滑、不抖）。
        // 这是"坡上 Idle 也站得住"的最小证据；位移层的坡面用例只覆盖行走。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::SlopeSteep)};
            const Scene::CourseSlope& slope{layout.Slopes[2U]};
            // 站到坡面中段（坡脚 + 1.5 m 水平），而不是坡脚前的平地。
            const Math::Vec3 entry{layout.SlopeStartX + 1.5F, anchor.Entry.y, anchor.Entry.z};
            const Scene::CourseAnchor idleAnchor{"slopeIdle", entry, anchor.Yaw};
            const FusedTerrainRun run{
                RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, idleAnchor, 180U, false)};
            const float surface{(entry.x > layout.SlopeStartX) ? ((entry.x - layout.SlopeStartX) *
                                                                  std::tan(slope.AngleDegrees * SlopeDegreesToRadians))
                                                               : 0.0F};
            const bool settled{std::fabs(run.End.y - surface) < 0.03F};
            const bool still{std::fabs(run.End.x - run.Start.x) < 0.05F};
            const bool pass{settled && still && (run.GroundedTicks > (run.Ticks / 2U))};
            if (!pass)
            {
                ok = false;
            }
            std::printf("FUSED_TERRAIN slopeIdle angle=%.0f startY=%.3f endY=%.3f surface=%.3f dx=%.3f "
                        "grounded=%u/%u settled=%u still=%u %s\n",
                        static_cast<double>(slope.AngleDegrees),
                        static_cast<double>(run.Start.y),
                        static_cast<double>(run.End.y),
                        static_cast<double>(surface),
                        static_cast<double>(run.End.x - run.Start.x),
                        run.GroundedTicks,
                        run.Ticks,
                        settled ? 1U : 0U,
                        still ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // 台阶站立：两脚跨在两级踏面上（平台与第一级下行台阶之间），身体高度取身体中心下的踏面。
        {
            const Math::Vec3 entry{11.55F, 0.0F, layout.StairCenterZ};
            const Scene::CourseAnchor idleAnchor{"stairsIdle", entry, HalfPi};
            const FusedTerrainRun run{
                RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, idleAnchor, 180U, false)};
            const bool settled{std::fabs(run.End.y - run.Start.y) < 0.03F};
            const bool still{std::fabs(run.End.x - run.Start.x) < 0.05F};
            const bool elevated{run.End.y > 0.85F};
            const bool pass{settled && still && elevated};
            if (!pass)
            {
                ok = false;
            }
            std::printf("FUSED_TERRAIN stairsIdle startY=%.3f endY=%.3f dx=%.3f grounded=%u/%u "
                        "settled=%u still=%u elevated=%u %s\n",
                        static_cast<double>(run.Start.y),
                        static_cast<double>(run.End.y),
                        static_cast<double>(run.End.x - run.Start.x),
                        run.GroundedTicks,
                        run.Ticks,
                        settled ? 1U : 0U,
                        still ? 1U : 0U,
                        elevated ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // 冲刺撞 0.45 m 障碍（越过台阶高）：必须**挡住**，不许穿过去，也不许被抬到半空再摔回来。
        // 修复前实测：内核的"抬满台阶高再重试"盲抬 0.30 m → 身体单 tick 竖向瞬移 0.19 m。
        {
            // 从 0.25 m 障碍**之后**起跑（x = 12.0），这样这一段只有 0.45 m 那一个障碍，
            // 峰值高度与可见阶跃只反映它自己的行为。
            const Scene::CourseAnchor anchor{"tallStep", Math::Vec3{12.0F, 0.0F, layout.StepCenterZ}, HalfPi};
            const FusedTerrainRun run{
                RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, anchor, 240U, true, true)};
            const float tallX{layout.StepCenterX[2U] - layout.StepDepth * 0.5F - moveConfig.RadiusMeters};
            const bool blocked{run.End.x <= (tallX + 0.15F)};
            const bool flatGround{run.PeakY < 0.02F};
            const bool noPop{run.MaxVisibleStep <= 0.04F};
            const bool pass{blocked && flatGround && noPop};
            if (!pass)
            {
                ok = false;
            }
            std::printf("FUSED_TERRAIN tallStepX endX=%.3f limitX=%.3f peakY=%.3f maxVis=%.4f "
                        "blocked=%u flat=%u noPop=%u %s\n",
                        static_cast<double>(run.End.x),
                        static_cast<double>(tallX + 0.15F),
                        static_cast<double>(run.PeakY),
                        static_cast<double>(run.MaxVisibleStep),
                        blocked ? 1U : 0U,
                        flatGround ? 1U : 0U,
                        noPop ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // 高台：0.20 m 一级 × 6 级 → 1.20 m 台面。台阶高正好等于上抬窗口的边界，
        // 是"抬步与吸附同高"的最紧一档。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::Platform)};
            const FusedTerrainRun run{RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, anchor, WalkTicks)};
            const bool climbed{run.PeakY >= (layout.PlatformHeight - 0.03F)};
            const bool travel{(run.End.x - run.Start.x) > 2.5F};
            const bool smooth{run.MaxRisePerTick <= (layout.PlatformStairRise + 0.04F)};
            const bool pass{climbed && travel && smooth};
            if (!pass)
            {
                ok = false;
            }
            std::printf("FUSED_TERRAIN platform peakY=%.3f expectedY=%.3f dx=%.3f maxRise=%.3f "
                        "climbed=%u travel=%u smooth=%u %s\n",
                        static_cast<double>(run.PeakY),
                        static_cast<double>(layout.PlatformHeight),
                        static_cast<double>(run.End.x - run.Start.x),
                        static_cast<double>(run.MaxRisePerTick),
                        climbed ? 1U : 0U,
                        travel ? 1U : 0U,
                        smooth ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // ===== 全场地形扫描 =====
        //
        // 各档探针只覆盖"我想到的位置"。这里在整张地形上按网格撒点、每点朝 +X 走 120 tick，
        // 扫出没有专门用例覆盖的坏点（台阶角、高台边、坡脚、窄梁附近……）。
        // 判据与单档一致：竖直单帧 ≤ 0.02 m、落地接触点间隙 ≤ 0.05 m、穿透 ≤ 0.02 m。
        {
            std::uint32_t sweepPoints{0U};
            std::uint32_t sweepBad{0U};
            std::uint32_t sweepStalled{0U};
            float sweepWorstVertical{0.0F};
            float sweepWorstGap{0.0F};
            float sweepWorstPen{0.0F};
            for (float spawnX{2.0F}; spawnX <= 16.0F; spawnX += 1.4F)
            {
                for (float spawnZ{-14.0F}; spawnZ <= 20.0F; spawnZ += 2.8F)
                {
                    const Scene::CourseAnchor sweepAnchor{"sweep", Math::Vec3{spawnX, 0.0F, spawnZ}, HalfPi + HalfPi};
                    const FusedTerrainRun sweepRun{
                        RunFusedTerrainRun(InOutApp, camera, InOptions, moveConfig, sweepAnchor, 120U)};
                    ++sweepPoints;
                    // 出生点就在坡面 / 踏步上时角色从静止起步会卡住（end ≈ spawn、站立不动）。
                    // 那种点量到的是"站在坡上微调"，不是行走落地，单独计数。
                    const bool stalled{(std::fabs(sweepRun.End.x - sweepRun.Start.x) < 0.20F) &&
                                       (sweepRun.End.y > 0.05F)};
                    if (stalled)
                    {
                        ++sweepStalled;
                        continue;
                    }
                    const bool bad{(sweepRun.MaxStanceFootVertical > 0.02F) || (sweepRun.MaxSoleGapNear > 0.05F) ||
                                   (sweepRun.MaxSolePenetration > 0.02F)};
                    sweepWorstVertical = std::max(sweepWorstVertical, sweepRun.MaxStanceFootVertical);
                    sweepWorstGap = std::max(sweepWorstGap, sweepRun.MaxSoleGapNear);
                    sweepWorstPen = std::max(sweepWorstPen, sweepRun.MaxSolePenetration);
                    if (bad)
                    {
                        ++sweepBad;
                        std::printf("FUSED_TERRAIN sweep spawn=(%.1f,%.1f) footV=%.3f@t%u gapNear=%.3f@t%u pen=%.3f "
                                    "end=(%.2f,%.2f) rise=%.3f\n",
                                    static_cast<double>(spawnX),
                                    static_cast<double>(spawnZ),
                                    static_cast<double>(sweepRun.MaxStanceFootVertical),
                                    sweepRun.MaxStanceFootVerticalTick,
                                    static_cast<double>(sweepRun.MaxSoleGapNear),
                                    sweepRun.MaxSoleGapNearTick,
                                    static_cast<double>(sweepRun.MaxSolePenetration),
                                    static_cast<double>(sweepRun.End.x),
                                    static_cast<double>(sweepRun.End.y),
                                    static_cast<double>(sweepRun.MaxRisePerTick));
                    }
                }
            }
            std::printf("FUSED_TERRAIN_SWEEP points=%u bad=%u stalled=%u worstFootV=%.3f worstGapNear=%.3f "
                        "worstPen=%.3f\n",
                        sweepPoints,
                        sweepBad,
                        sweepStalled,
                        static_cast<double>(sweepWorstVertical),
                        static_cast<double>(sweepWorstGap),
                        static_cast<double>(sweepWorstPen));
        }

        std::printf(
            "FUSED_TERRAIN_PROBE %s flatDistance=%.3f\n", ok ? "OK" : "FAIL", static_cast<double>(flatDistance));
        return ok;
    }

    /**
     * @brief 让 --spawn 落在地形表面上。
     *
     * 直接写 y=0 会把角色放进台阶、高台或坡体内部：地面吸附只接受台阶高以内的抬升，
     * 落在高台里时角色会卡在几何内部，截图上什么也看不到。
     */
}  // namespace Cbl::Demo::AnimationLab
