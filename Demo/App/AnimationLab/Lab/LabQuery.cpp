// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabQuery.cpp
 * @brief Motion Matching 的宿主接线：查询组装、轨迹预测与逐 tick 运行时推进。
 *
 * 查询只把移动壳的真实状态与场景查询结果交给 Animation 运行时；搜索策略、
 * 过渡与脚部相位都在运行时内部，本文件不复制它们。
 */

#include <AnimationLab/Lab/LabInternal.h>

#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

namespace Cbl::Demo::AnimationLab
{
    [[nodiscard]] Anim::TrajectoryGroundSample ProbeTrajectoryGround(const Anim::Vec3& InPosition,
                                                                     const void* InUserData) noexcept
    {
        const auto* collision{static_cast<const Scene::SceneCollision*>(InUserData)};
        if (collision == nullptr)
        {
            return Anim::TrajectoryGroundSample{};
        }
        const Scene::SurfaceHit hit{
            collision->RaycastDown(Math::Vec3{InPosition.X, InPosition.Y + 1.5F, InPosition.Z}, 4.0F)};
        Anim::TrajectoryGroundSample sample{};
        if (hit.HasHit)
        {
            sample.HasHit = true;
            sample.Height = hit.Point.y;
            sample.Normal = Anim::Vec3{hit.Normal.x, hit.Normal.y, hit.Normal.z};
            switch (hit.Kind)
            {
                case Scene::SurfaceHitKind::Ground:
                    sample.Kind = Anim::TrajectoryGroundKind::Ground;
                    break;
                case Scene::SurfaceHitKind::Box:
                    sample.Kind = Anim::TrajectoryGroundKind::Box;
                    break;
                case Scene::SurfaceHitKind::Triangle:
                    sample.Kind = Anim::TrajectoryGroundKind::Triangle;
                    break;
                case Scene::SurfaceHitKind::None:
                    break;
            }
        }
        return sample;
    }

    void BuildMotionQuery(LabApp& InApp,
                          const Scene::SceneCollision& InCollision,
                          float InDeltaSeconds,
                          const LabMoveConfig& InConfig,
                          Anim::MotionQuery& OutQuery) noexcept
    {
        OutQuery = Anim::MotionQuery{};
        OutQuery.Tick = InApp.Tick;
        OutQuery.DeltaSeconds = InDeltaSeconds;
        OutQuery.Position = Anim::Vec3{InApp.Movement.Position.x, InApp.Movement.Position.y, InApp.Movement.Position.z};
        OutQuery.Velocity = Anim::Vec3{InApp.Movement.Velocity.x, InApp.Movement.Velocity.y, InApp.Movement.Velocity.z};
        OutQuery.Yaw = InApp.Movement.Yaw;
        OutQuery.YawRate = InApp.Movement.YawRate;
        OutQuery.Mode = Anim::AuthorityMode::Blended;
        OutQuery.Grounded = 1U;
        OutQuery.Gravity = 9.81F;
        OutQuery.TimeScale = 1.0F;

        const float horizontalSpeed{
            glm::length(Math::Vec3{InApp.Movement.Velocity.x, 0.0F, InApp.Movement.Velocity.z})};
        const LabSprintState& sprint{InApp.Movement.Sprint};
        const bool sprintActive{sprint.Active()};
        // 快速移动转身时加快步频：同样的身体角速度下支撑相更短，脚被身体拖着扫过的
        // 距离更小。只调播放率，位移仍由输入速度积分；RM 路径不调（根位移由片段给出，
        // 加速播放会连带改变实际位移）。Run 的播放率必须严格由速度/authoring speed
        // 决定，否则 Enter/Exit 的时长和位移会脱节。
        const float turnDemand{std::min(
            1.0F, std::fabs(InApp.Movement.YawRate) / std::max(InConfig.FastMovingTurnRateRadPerSec, 1.0e-3F))};
        if (!InConfig.RootMotionDriven && !sprintActive && !sprint.Intent && (horizontalSpeed > 0.20F) &&
            (turnDemand > 0.05F))
        {
            OutQuery.TimeScale = 1.0F + (InConfig.MovingTurnCadenceGain * turnDemand);
        }
        const bool stopping{!sprintActive && !InApp.Movement.HasMoveInput && !InApp.Movement.TurnActive &&
                            (InApp.Movement.TurnRequestTimer <= 0.0F) && (horizontalSpeed < 0.75F)};
        if (stopping || (!sprintActive && !InApp.Movement.TurnActive && (InApp.Movement.TurnCooldown > 0.0F) &&
                         (horizontalSpeed < 0.20F) && !InApp.Movement.HasMoveInput))
        {
            // 停止/转向收尾只允许 Idle。松键后如果不强制切 Idle，Walk 会按 bodySpeed
            // 继续减速播放（播放率下限 0.2×），看起来就是慢放；在 0.75 m/s 就切 Idle，
            // Walk 最低只到 ~0.68×，剩下的减速交给 200 ms crossfade。
            OutQuery.Flags |= Anim::MotionQueryFlagIdle;
        }
        // 移动中只允许 locomotion 片段：对角输入（W+A/W+D）在 4 cardinal 数据库里没有
        // 精确匹配，Idle 的零位移特征有时更便宜，会把搜索钉在 Idle（脚滑）。该 flag
        // 让当前不是 Walk/Jog 时强制切到移动片段，已是 Walk/Jog 时仍按改进阈值换向。
        if (InApp.Movement.HasMoveInput || (horizontalSpeed >= 0.75F) || sprintActive)
        {
            OutQuery.Flags |= Anim::MotionQueryFlagLocomotion;
        }
        // 冲刺的候选标签、one-shot 起点窗口与选择锁全部由宿主给出；运行时不再
        // 内置 Sprint 阶段规则。
        ApplySprintQueryTags(InApp.Sprint, sprint, OutQuery);
        // Turn-in-place 片段只适合站立/慢速。移动中播放 90/180 原地转身片段会把
        // 宽站姿/交叉步混进 Walk，正是快速点按 WASD 时罗圈腿的主要来源。
        // 移动转向改用限速面向跟随（默认 2.5 rad/s）+ locomotion 片段。
        if (!sprintActive && (InApp.Movement.TurnRequestTimer > 0.0F) && (horizontalSpeed < 0.20F) &&
            !InApp.Movement.HasMoveInput)
        {
            // 目标角会随相机重定向；片段分类仍用本次请求的峰值角，避免 180° 被
            // 已经转过一部分后的剩余角误判成 90° 片段。
            const float turnYaw{(std::fabs(InApp.Movement.TurnRequestPeakYaw) > 1.0e-4F)
                                    ? InApp.Movement.TurnRequestPeakYaw
                                    : InApp.Movement.TurnRequestYaw};
            OutQuery.Flags |= (turnYaw > 0.0F) ? Anim::MotionQueryFlagTurnLeft : Anim::MotionQueryFlagTurnRight;
            if (std::fabs(turnYaw) > 1.75F)
            {
                OutQuery.Flags |= Anim::MotionQueryFlagTurn180;
            }
            else
            {
                OutQuery.Flags |= Anim::MotionQueryFlagTurn90;
            }
        }

        // 支撑面与环境代理都在模型空间与角色空间之间转换。每 tick 只算一次 sin/cos，
        // 避免每个脚/每个盒体各调一次 RotateY（内部各含一次 sin/cos）。
        const float yawCosine{std::cos(InApp.Movement.Yaw)};
        const float yawSine{std::sin(InApp.Movement.Yaw)};
        const auto toLocal = [yawCosine, yawSine](const Math::Vec3& InDelta) noexcept
        {
            return Math::Vec3{(InDelta.x * yawCosine) - (InDelta.z * yawSine),
                              InDelta.y,
                              (InDelta.x * yawSine) + (InDelta.z * yawCosine)};
        };

        const Anim::Pose& pose{InApp.MotionRuntime.GetFinalPose()};
        const Anim::Skeleton& skeleton{InApp.MotionRuntime.GetDatabase().SkeletonData};
        if (pose.IsValid(skeleton.Joints.size()))
        {
            for (std::size_t index{0U}; (index < skeleton.Feet.size()) && (OutQuery.SupportCount < Anim::MaxSupports);
                 ++index)
            {
                const Anim::FootDefinition& foot{skeleton.Feet[index]};
                if (!skeleton.IsFootValid(foot))
                {
                    continue;
                }
                Anim::Vec3 reference{pose.JointPosition(foot.Ankle) + foot.SoleOffset};
                if ((foot.Toe >= 0) && (foot.Heel >= 0))
                {
                    reference =
                        ((pose.JointPosition(foot.Toe) + pose.JointPosition(foot.Heel)) * 0.5F) + foot.SoleOffset;
                }
                else if (foot.Toe >= 0)
                {
                    reference = pose.JointPosition(foot.Toe) + foot.SoleOffset;
                }
                else if (foot.Heel >= 0)
                {
                    reference = pose.JointPosition(foot.Heel) + foot.SoleOffset;
                }

                // 支撑面来自脚下实际 trace，而不是写死 y=0/+Y：台阶/斜坡/高台才能给出
                // 正确的平面点与法线。查询契约要求支撑面在模型空间。
                const Math::Vec3 worldFoot{
                    InApp.Movement.Position.x + (reference.X * yawCosine) + (reference.Z * yawSine),
                    InApp.Movement.Position.y,
                    InApp.Movement.Position.z - (reference.X * yawSine) + (reference.Z * yawCosine)};
                const Scene::SurfaceHit ground{InCollision.RaycastDown(
                    Math::Vec3{worldFoot.x, InApp.Movement.Position.y + 2.0F, worldFoot.z}, 4.0F)};
                Anim::SupportPlane& plane{OutQuery.Supports[OutQuery.SupportCount++]};
                if (ground.HasHit)
                {
                    const Math::Vec3 localPoint{toLocal(ground.Point - InApp.Movement.Position)};
                    const Math::Vec3 localNormal{toLocal(ground.Normal)};
                    plane.Point = Anim::Vec3{localPoint.x, localPoint.y, localPoint.z};
                    plane.Normal = Anim::Vec3{localNormal.x, localNormal.y, localNormal.z};
                    plane.Friction = Scene::SceneCollision::FrictionOf(ground.Material);
                }
                else
                {
                    plane.Point = Anim::Vec3{reference.X, -InApp.Movement.Position.y, reference.Z};
                    plane.Normal = Anim::Vec3{0.0F, 1.0F, 0.0F};
                    plane.Friction = 0.9F;
                }
                plane.FootIndex = static_cast<std::uint32_t>(index);
                plane.Flags = static_cast<std::uint32_t>(Anim::SupportPlaneFlag::Confirmed);
            }
        }

        // 一次遍历同时收集环境代理与预测障碍：两者都是“离角色足够近的盒体”，
        // 分开遍历会把同一组盒子扫两遍。
        const Anim::MotionDatabase& database{InApp.MotionRuntime.GetDatabase()};
        constexpr std::uint32_t MaxPredictionObstacles{64U};
        std::array<Anim::TrajectoryObstacle, MaxPredictionObstacles> obstacles{};
        std::uint32_t obstacleCount{0U};
        // 冲刺查询的可达距离更长；预测必须用当前档位速度，否则贴墙/障碍会在
        // 1.2 s 轨迹的后半段漏报。Enter/Loop 用冲刺档；Exit 的目标速度为 0，
        // 但当前速度仍高，reach 取 max(target, current) 避免漏掉制动滑行距离。
        const bool sprintDemand{sprintActive || sprint.Intent};
        const float sprintSpeed{std::max(InConfig.Sprint.LoopSpeedMps, InConfig.MaxSpeedMps)};
        const float targetMaxSpeed{sprintDemand ? sprintSpeed : InConfig.MaxSpeedMps};
        const float reach{
            (database.TrajectoryTimes[Anim::TrajectorySampleCount - 1U] * std::max(targetMaxSpeed, horizontalSpeed)) +
            2.0F};
        InCollision.ForEachBox(
            [&](const Math::Vec3& InMin, const Math::Vec3& InMax, Scene::SurfaceMaterial InMaterial)
            {
                if (OutQuery.EnvironmentCount < Anim::MaxEnvironmentProxies)
                {
                    const Math::Vec3 center{
                        (InMin.x + InMax.x) * 0.5F, (InMin.y + InMax.y) * 0.5F, (InMin.z + InMax.z) * 0.5F};
                    const Math::Vec3 relative{toLocal(center - InApp.Movement.Position)};
                    if (((relative.x * relative.x) + (relative.z * relative.z)) <= 36.0F)
                    {
                        Anim::EnvironmentProxy& proxy{OutQuery.Environment[OutQuery.EnvironmentCount++]};
                        proxy.Center = Anim::Vec3{relative.x, relative.y, relative.z};
                        proxy.Radii = Anim::Vec2{std::max(0.05F, (InMax.x - InMin.x) * 0.5F),
                                                 std::max(0.05F, (InMax.z - InMin.z) * 0.5F)};
                        proxy.HeightMin = InMin.y - InApp.Movement.Position.y;
                        proxy.HeightMax = InMax.y - InApp.Movement.Position.y;
                        proxy.Type = static_cast<std::uint32_t>(InMaterial);
                        proxy.Confidence = 1.0F;
                    }
                }
                if (obstacleCount < MaxPredictionObstacles)
                {
                    const float closestX{std::clamp(InApp.Movement.Position.x, InMin.x, InMax.x)};
                    const float closestZ{std::clamp(InApp.Movement.Position.z, InMin.z, InMax.z)};
                    const float dx{InApp.Movement.Position.x - closestX};
                    const float dz{InApp.Movement.Position.z - closestZ};
                    if (((dx * dx) + (dz * dz)) <= (reach * reach))
                    {
                        obstacles[obstacleCount++] = Anim::TrajectoryObstacle{Anim::Vec3{InMin.x, InMin.y, InMin.z},
                                                                              Anim::Vec3{InMax.x, InMax.y, InMax.z}};
                    }
                }
            });

        // 前向预测：从当前速度出发，按与移动壳相同的加减速/转向限速预测 0.2–1.2 s，
        // 再用同一条圆-盒规则截断/贴墙滑动。环境盒体只参与预测，不改变移动壳本身。
        // 预测器在 Animation/Trajectory.h；这里只负责把状态、限速与场景盒体接进去。

        Anim::TrajectoryPredictionInput prediction{};
        prediction.Position =
            Anim::Vec3{InApp.Movement.Position.x, InApp.Movement.Position.y, InApp.Movement.Position.z};
        prediction.Velocity =
            Anim::Vec3{InApp.Movement.Velocity.x, InApp.Movement.Velocity.y, InApp.Movement.Velocity.z};
        prediction.DesiredVelocity = Anim::Vec3{
            InApp.Movement.DesiredVelocity.x, InApp.Movement.DesiredVelocity.y, InApp.Movement.DesiredVelocity.z};
        prediction.Yaw = InApp.Movement.Yaw;
        prediction.ControlYaw = InApp.Movement.ControlYaw;
        prediction.Times = database.TrajectoryTimes;
        prediction.MaxSpeedMps = targetMaxSpeed;
        float sprintAccel{InConfig.SprintAccelerationMps2};
        if (sprintActive && (sprint.Phase == LabSprintPhase::Exit))
        {
            const float stopSeconds{std::max(InConfig.Sprint.StopSeconds, 0.10F)};
            sprintAccel = std::clamp(std::max(sprint.ExitSpeedMps, horizontalSpeed) / stopSeconds, 1.0F, 30.0F);
        }
        else if (sprintActive && (sprint.Phase == LabSprintPhase::Enter))
        {
            const float enterSeconds{std::max(InConfig.Sprint.EnterSeconds, 0.10F)};
            sprintAccel = std::clamp(std::fabs(sprintSpeed - sprint.EntrySpeedMps) / enterSeconds, 1.0F, 24.0F);
        }
        prediction.AccelerationMps2 = sprintDemand ? sprintAccel : InConfig.AccelerationMps2;
        prediction.DecelerationMps2 = sprintDemand ? sprintAccel : InConfig.DecelerationMps2;
        // 关闭 steering 时查询与控制器一样瞬间跟意图；冲刺与开启 steering 的移动
        // 使用各自的角速度，让轨迹弯曲与身体/速度转向一致。
        prediction.TurnRateRadPerSec =
            sprintActive ? EvaluateRunTurnRate(InConfig, horizontalSpeed)
                         : (InConfig.EnableVelocitySteering ? InConfig.MovingTurnRateRadPerSec : 1.0e6F);
        prediction.CharacterRadiusMeters = InConfig.RadiusMeters;
        prediction.CharacterHeightMeters = InConfig.HeightMeters;
        prediction.StepHeightMeters = InConfig.StepHeightMeters;
        // 目标驱动曲线：与 O3DE TrajectoryQuery 同思路，0.2–1.2 s 的位置弯向 wish；
        // 90°/135° 以内的转向弯，接近 180° 的 S 后撤保持直线。
        prediction.PositionBias = 2.0F;
        // Run 的速度方向由 EvaluateRunTurnRate 实际积分；预测也用同一角速度，而不是
        // 把 90° 转向摊到 1.2 s 的平滑曲线上。否则 0.2 s 的首个特征采样点已经在
        // 转弯之后，轨迹会变成一条绕角色旋转的直线。
        prediction.MaxCurveAngleRadians = sprintActive ? 0.0F : 2.0943951F;
        prediction.GroundProbe = ProbeTrajectoryGround;
        prediction.GroundUserData = &InCollision;
        prediction.MaxWalkableSlopeCos = InConfig.MaxWalkableSlopeCos;
        prediction.MaxFallSpeedMps = InConfig.MaxFallSpeedMps;
        prediction.SlopeStandoffMeters = InConfig.RadiusMeters;
        Anim::PredictTrajectory(prediction,
                                std::span<const Anim::TrajectoryObstacle>(obstacles.data(), obstacleCount),
                                InApp.LastPrediction);
        OutQuery.Trajectory = InApp.LastPrediction.Samples;

        // 台阶/楼梯：逐脚支撑高度差超过 5 cm 时关闭连续 8 向混合并排除 Diagonal。
        // SupportCount 在台阶边缘可能只剩一只脚有支撑面，因此同时参考上一 tick 的
        // 逐脚脚底探针（FootGroundingDebug.SurfaceHeight）。
        {
            float minimumHeight{std::numeric_limits<float>::max()};
            float maximumHeight{std::numeric_limits<float>::lowest()};
            bool hasHeight{false};
            for (std::uint32_t index{0U}; index < OutQuery.SupportCount; ++index)
            {
                const float height{InApp.Movement.Position.y + OutQuery.Supports[index].Point.Y};
                minimumHeight = std::min(minimumHeight, height);
                maximumHeight = std::max(maximumHeight, height);
                hasHeight = true;
            }
            for (std::uint32_t foot{0U}; foot < InApp.GroundingDebug.FootCount; ++foot)
            {
                if (HasFlag(InApp.GroundingDebug.Flags[foot], FootGroundingFlag::HasSurface))
                {
                    const float height{InApp.GroundingDebug.SurfaceHeight[foot]};
                    minimumHeight = std::min(minimumHeight, height);
                    maximumHeight = std::max(maximumHeight, height);
                    hasHeight = true;
                }
            }
            InApp.SupportHeightSpreadMeters = hasHeight ? (maximumHeight - minimumHeight) : 0.0F;
        }

        // 迎面上墙/障碍：预测不再前进、末速度也归零，但输入仍按着。locomotion 查询会把
        // 候选钉在 Walk 上，表现成贴墙原地踏步；这里改成 Idle-only，等预测重新畅通
        // （转向或离开）后自然恢复移动。
        if (InApp.LastPrediction.HeadOnBlocked && (InApp.LastPrediction.PredictedDistanceMeters < 0.10F))
        {
            // 被墙/高台迎面挡死：撤销冲刺候选标签和选择锁，让 Idle-only 搜索生效。
            // 否则 RequiredClipTags 仍指向 Sprint，Idle flag 与冲刺标签会互相打架。
            OutQuery.Flags &= ~(Anim::MotionQueryFlagLocomotion | Anim::MotionQueryFlagLockSelection);
            OutQuery.Flags |= Anim::MotionQueryFlagIdle;
            OutQuery.RequiredClipTags = 0U;
            OutQuery.ExcludedClipTags = 0U;
            OutQuery.MaxCandidateFrameOffset = 0xFFFFFFFFU;
        }
    }

    void TickMotionMatching(LabApp& InOutApp,
                            const Scene::SceneCollision& InCollision,
                            const Scene::Camera& InCamera,
                            float InDeltaSeconds,
                            const LabMoveConfig& InConfig) noexcept
    {
        if (!InOutApp.MotionMatchingReady)
        {
            return;
        }
        InOutApp.Tick += 1U;
        LabSprintState& sprint{InOutApp.Movement.Sprint};
        if (sprint.Phase != sprint.PreviousPhase)
        {
            // Enter/Loop/Exit 每次切换都取消当前过渡并立即搜索，避免 10 Hz 搜索与
            // 350 ms 过渡把一次性片段推迟到阶段结束之后。RequestSearch 会设置
            // ForceSwitch，越过查询里的选择锁。
            InOutApp.MotionRuntime.CancelTransition();
            InOutApp.Movement.DirectionSearchCooldown = 0.0F;
            sprint.PreviousPhase = sprint.Phase;
        }
        const bool sprintActive{sprint.Active()};
        const LabClipMeta& currentMeta{ClipMetaAt(InOutApp, InOutApp.Player.GetClipIndex())};
        float turnRateRadPerSec{currentMeta.TurnRateRadPerSec};
        bool inTurnClip{currentMeta.TurnClip};
        bool rootMotionTurn{false};
        bool reportedTurn{false};
        if (InOutApp.MotionMatchingReady &&
            (InOutApp.MotionReport.SelectedClip < InOutApp.MotionRuntime.GetDatabase().Clips.size()))
        {
            const Anim::ClipInfo& currentClipInfo{
                InOutApp.MotionRuntime.GetDatabase().Clips[InOutApp.MotionReport.SelectedClip]};
            reportedTurn = Anim::HasTag(currentClipInfo.Tags, Anim::ClipTag::TurnLeft) ||
                           Anim::HasTag(currentClipInfo.Tags, Anim::ClipTag::TurnRight);
            rootMotionTurn = reportedTurn && (currentClipInfo.RootPolicy == Anim::RootMotionPolicy::Extract);
        }
        const float movingSpeed{
            glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
        if (InOutApp.Movement.HasMoveInput && !InOutApp.Movement.PreviousMoveInput)
        {
            // 起步沿：取消当前过渡并立即搜索。Idle 阶段 10 Hz 搜索可能正在做一次
            // Idle→Idle 帧切换（BlendActive=true），它会挡住起步搜索，角色先加速
            // 0.1–0.3 s 而动画还停在 Idle，看起来就是起步平移。
            InOutApp.MotionRuntime.CancelTransition();
            InOutApp.Movement.DirectionSearchCooldown = 0.0F;
        }
        InOutApp.Movement.PreviousMoveInput = InOutApp.Movement.HasMoveInput;
        if (InOutApp.Movement.HasMoveInput)
        {
            // 普通移动输入优先：站立转身片段不能继续播；立即取消过渡并请求下一次搜索。
            InOutApp.Movement.TurnRequestTimer = 0.0F;
            InOutApp.Movement.TurnRequestYaw = 0.0F;
            InOutApp.Movement.TurnRequestPeakYaw = 0.0F;
            InOutApp.Movement.TurnActive = false;
            if (inTurnClip || reportedTurn)
            {
                // 取消 Turn 片段后不再受片段速率约束；具体用慢档还是快档由下面的误差分档决定。
                InOutApp.MotionRuntime.CancelTransition();
                inTurnClip = false;
                turnRateRadPerSec = InConfig.FastMovingTurnRateRadPerSec;
            }
        }
        if (sprintActive)
        {
            // 身体与速度共用 Run 的半径换算角速度，保持轨迹弯曲与身体一致。
            turnRateRadPerSec = std::min(turnRateRadPerSec, EvaluateRunTurnRate(InConfig, movingSpeed));
        }
        else if (InOutApp.Movement.HasMoveInput || (movingSpeed >= 0.20F))
        {
            // 移动/滑行时按朝向误差选档：小误差走慢档（相机微动不晃），大误差走快档
            // （甩视角 180° 不再等 1.26 s）。Turn 片段自身的 0.79/1.88 rad/s 更低，
            // min 会保留它，快档不会把片段转身顶掉。
            //
            // 档位用“视角到身体”的剩余角，而不是“控制帧到身体”的瞬时差：身体追的是
            // 控制帧，而控制帧本身也在追视角；只看后者时身体刚开始只落后一点点，会一直
            // 落在慢档，控制帧跑远后才被动提速，两段串联的滞后让甩视角仍然要 1 s 以上。
            const float controlError{std::remainder(InOutApp.Movement.ControlYaw - InOutApp.Movement.Yaw, 6.2831853F)};
            const float viewError{std::remainder(ViewYawOf(InCamera) - InOutApp.Movement.Yaw, 6.2831853F)};
            const float rateError{std::max(std::fabs(viewError), std::fabs(controlError))};
            turnRateRadPerSec = std::min(turnRateRadPerSec, EvaluateMovingTurnRate(InConfig, rateError));
        }
        InOutApp.Movement.DirectionSearchCooldown =
            std::max(0.0F, InOutApp.Movement.DirectionSearchCooldown - InDeltaSeconds);
        if (!sprintActive && InOutApp.Movement.HasMoveInput && (movingSpeed > 0.40F) &&
            (InOutApp.Movement.DirectionSearchCooldown <= 0.0F))
        {
            // 距离匹配的 18% 改进阈值会压住“前向 Walk → 侧向/后退 Walk”的方向切换：
            // 方向片段只便宜约 4%，普通搜索不会切。默认数据库只有 4 个 cardinal Walk，
            // 对角输入（W+A/W+D = 45°）正好落在两片之间；阈值若仍是 >45°，强制搜索不会
            // 触发，搜索会一直停在 Idle（脚下滑动）。改为 >30° 就强制搜索一次，让脚切到
            // 最近的 cardinal 片段；0.2 s 冷却避免每 tick 重开过渡。
            const float velocityYaw{std::atan2(InOutApp.Movement.Velocity.x, InOutApp.Movement.Velocity.z)};
            const float localDelta{std::remainder(velocityYaw - InOutApp.Movement.Yaw, 6.2831853F)};
            if (std::fabs(localDelta) > 0.52F)
            {
                InOutApp.MotionRuntime.RequestSearch();
                InOutApp.Movement.DirectionSearchCooldown = 0.20F;
            }
        }
        // 停止输入：walk 只按 bodySpeed 减速播放，播放率最低 0.2×，松键后看起来就是
        // 慢放。速度降到 0.75 m/s 时立刻取消过渡并请求一次 Idle-only 搜索，把减速交给
        // 200 ms crossfade，而不是让 Walk 原地慢放。
        const bool stopping{!sprintActive && !InOutApp.Movement.HasMoveInput && !InOutApp.Movement.TurnActive &&
                            (InOutApp.Movement.TurnRequestTimer <= 0.0F) && (movingSpeed < 0.75F)};
        if (stopping)
        {
            if (!InOutApp.Movement.StopRequested)
            {
                InOutApp.MotionRuntime.CancelTransition();
                InOutApp.Movement.StopRequested = true;
            }
        }
        else
        {
            InOutApp.Movement.StopRequested = false;
        }
        const bool wasTurnActive{InOutApp.Movement.TurnActive};
        StepFacing(InOutApp.Movement,
                   InCamera,
                   InDeltaSeconds,
                   turnRateRadPerSec,
                   inTurnClip,
                   rootMotionTurn,
                   InConfig.MovingTurnUpperBodyLeadRad);
        if (wasTurnActive != InOutApp.Movement.TurnActive)
        {
            // 新请求立即强制搜索，避免“先停 0.25 s 再突然开始转”；重定向取消时
            // 也立即搜索，尽快切回 Idle/Walk。
            InOutApp.MotionRuntime.RequestSearch();
        }
        BuildMotionQuery(InOutApp, InCollision, InDeltaSeconds, InConfig, InOutApp.MotionQuery);
        InOutApp.MotionRuntime.Tick(InOutApp.MotionQuery, InDeltaSeconds);
        InOutApp.MotionReport = InOutApp.MotionRuntime.GetReport();
        const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
        if (InConfig.RootMotionDriven && !sprint.Active() &&
            (InOutApp.MotionReport.SelectedClip < database.Clips.size()) &&
            (database.Clips[InOutApp.MotionReport.SelectedClip].RootPolicy == Anim::RootMotionPolicy::Extract))
        {
            // 姿势里的水平根位移已在 MotionRuntime::SampleFrame 剥离；这里消费同一 tick 的
            // RootDelta，让角色位置由动画驱动，避免“输入积分 + 动画根位移”双倍移动。
            const Math::Vec3 previousPosition{InOutApp.Movement.Position};
            InOutApp.Movement.Position.x += InOutApp.MotionReport.RootDelta.X;
            InOutApp.Movement.Position.z += InOutApp.MotionReport.RootDelta.Z;
            ResolveHorizontalCollisions(InOutApp.Movement, InCollision, InConfig);
            StickToGround(InOutApp.Movement, InCollision, InConfig, previousPosition, InDeltaSeconds);
        }
        bool selectedTurnClip{false};
        if (InOutApp.MotionReport.SelectedClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
        {
            const Anim::ClipInfo& selected{
                InOutApp.MotionRuntime.GetDatabase().Clips[InOutApp.MotionReport.SelectedClip]};
            selectedTurnClip = Anim::HasTag(selected.Tags, Anim::ClipTag::TurnLeft) ||
                               Anim::HasTag(selected.Tags, Anim::ClipTag::TurnRight);
            if ((selected.RootPolicy == Anim::RootMotionPolicy::Extract) &&
                (Anim::HasTag(selected.Tags, Anim::ClipTag::TurnLeft) ||
                 Anim::HasTag(selected.Tags, Anim::ClipTag::TurnRight)))
            {
                // RM Turn：pose 已剥离 root yaw，这里把 root yaw 加回角色。
                // 直接应用是为了让模型和 Turn 片段的步态保持同一节奏；
                // 之前按 crossfade 权重延迟应用会让腿先进入 Turn、身体还没转，反而更明显。
                InOutApp.Movement.Yaw =
                    std::remainder(InOutApp.Movement.Yaw + InOutApp.MotionReport.RootDeltaYaw, 6.2831853F);
                InOutApp.Movement.YawRate = 0.0F;
                if (InOutApp.Movement.TurnActive)
                {
                    const float targetYaw{
                        std::remainder(InOutApp.Movement.TurnStartYaw + InOutApp.Movement.TurnRequestYaw, 6.2831853F)};
                    const float remaining{std::remainder(targetYaw - InOutApp.Movement.Yaw, 6.2831853F)};
                    const bool reached{(std::fabs(remaining) <= 0.035F)};
                    const bool clipEnded{InOutApp.MotionReport.FrameTime >= (selected.Duration - 1.0e-3F)};
                    if (reached || clipEnded)
                    {
                        const Math::Vec3 view{InCamera.GetForwardDirection()};
                        const float viewYaw{std::atan2(view.x, view.z)};
                        const float remainingCamera{std::remainder(viewYaw - InOutApp.Movement.Yaw, 6.2831853F)};
                        if (reached && !clipEnded && (std::fabs(remainingCamera) > 0.35F))
                        {
                            // 120°/140°/160° 的第一段 Turn90 到 90° 后立即接下一段，
                            // 不回到 Idle、也不吃 0.2 s cooldown；否则身体会停一下再转，
                            // 看起来像轻微踉跄。
                            const float segment{
                                std::copysign(std::min(std::fabs(remainingCamera), 1.5707963F), remainingCamera)};
                            InOutApp.Movement.TurnStartYaw = InOutApp.Movement.Yaw;
                            InOutApp.Movement.TurnRequestYaw = segment;
                            InOutApp.Movement.TurnRequestPeakYaw = segment;
                            InOutApp.Movement.TurnRequestTimer = 0.25F;
                            InOutApp.Movement.TurnCooldown = 0.0F;
                            InOutApp.MotionRuntime.RequestSearch();
                        }
                        else
                        {
                            // 到达最终目标角，或者片段自然结束：清请求并强制下一次搜索。
                            InOutApp.Movement.TurnActive = false;
                            InOutApp.Movement.TurnRequestTimer = 0.0F;
                            InOutApp.Movement.TurnRequestYaw = 0.0F;
                            InOutApp.Movement.TurnRequestPeakYaw = 0.0F;
                            InOutApp.Movement.TurnCooldown = 0.20F;
                            InOutApp.MotionRuntime.RequestSearch();
                        }
                    }
                }
            }
        }

        const int32_t assetClip{HostAnim::GetAssetClipIndex(InOutApp.MotionAssets, InOutApp.MotionReport.SelectedClip)};
        if (assetClip >= 0)
        {
            const bool looping{(InOutApp.MotionReport.SelectedClip < database.Clips.size()) &&
                               database.Clips[InOutApp.MotionReport.SelectedClip].Looping};
            InOutApp.Player.SetClip(assetClip, looping);
            InOutApp.Player.SetTime(InOutApp.MotionReport.FrameTime);
        }
        // 复用 LabApp 的显示姿态缓冲：局部/全局两个 vector 只在首帧分配，之后靠赋值
        // 命中已有容量，避免每 tick 一次堆分配。
        Anim::Pose& displayPose{InOutApp.DisplayPose};
        displayPose = InOutApp.MotionRuntime.GetFinalPose();
        ApplyUpperBodyTwist(displayPose, InOutApp.UpperBodyJoints, InOutApp.Movement.UpperBodyYaw);
        UpdatePivotLock(InOutApp, displayPose, selectedTurnClip, InDeltaSeconds);
        if (InConfig.EnableFootGrounding)
        {
            FootGroundingInput groundingInput{};
            groundingInput.Collision = &InCollision;
            groundingInput.Report = &InOutApp.MotionReport;
            groundingInput.Position =
                Anim::Vec3{InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z};
            groundingInput.Yaw = InOutApp.Movement.Yaw;
            groundingInput.Velocity =
                Anim::Vec3{InOutApp.Movement.Velocity.x, InOutApp.Movement.Velocity.y, InOutApp.Movement.Velocity.z};
            groundingInput.HasMoveInput = InOutApp.Movement.HasMoveInput;
            groundingInput.SupportHeightSpreadMeters = InOutApp.SupportHeightSpreadMeters;
            groundingInput.DeltaSeconds = InDeltaSeconds;
            UpdateFootGrounding(InOutApp.Grounding,
                                MakeFootGroundingConfig(InConfig),
                                groundingInput,
                                database.SkeletonData,
                                displayPose,
                                InOutApp.GroundingDebug);
        }
        if (!HostAnim::ApplyMotionPose(
                InOutApp.Player, InOutApp.Asset, InOutApp.MotionAssets, displayPose, InOutApp.JointMatrices))
        {
            InOutApp.MotionMatchingReady = false;
            std::fprintf(stderr, "motion matching pose apply failed; falling back to state machine\n");
        }
        // 阶段以实际播放的片段进度推进；这里 Player 已写入本 tick 的 clip/time。
        AdvanceSprintPhaseFromAnimation(InOutApp, InDeltaSeconds);
    }

    /** 脚部修正调试：脚底 -> 目标、目标 -> 支撑面、支撑法线。 */
}  // namespace Cbl::Demo::AnimationLab
