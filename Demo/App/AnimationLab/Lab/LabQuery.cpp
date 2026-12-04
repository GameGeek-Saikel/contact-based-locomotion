// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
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
#include <AnimationLab/Lab/LabTuning.h>

#include <Animation/RootMotion.h>

#include <Bridge/MotionCoupling.h>

#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

namespace Cbl::Demo::AnimationLab
{
    namespace Contacts = Cbl::Kernel::Contacts;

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

    namespace
    {
        [[nodiscard]] Math::Vec3 ToLocalYaw(float InCosine, float InSine, const Math::Vec3& InDelta) noexcept
        {
            return Math::Vec3{(InDelta.x * InCosine) - (InDelta.z * InSine),
                              InDelta.y,
                              (InDelta.x * InSine) + (InDelta.z * InCosine)};
        }

        /** @brief 逐脚向下 trace，把支撑面从世界空间转到模型空间；查询契约要求模型空间。 */
        void BuildSupportPlanes(const LabApp& InApp,
                                const Scene::SceneCollision& InCollision,
                                Anim::MotionQuery& OutQuery) noexcept
        {
            OutQuery.SupportCount = 0U;
            // 融合档：支撑平面来自内核逐子体接触——脚真的踩到了什么，而不是脚附近有什么。
            // 纯动画档仍用脚下射线，保持既有读数。
            if (IsLabKernelActive(InApp))
            {
                BuildLabKernelSupportPlanes(InApp, OutQuery);
                return;
            }
            const Anim::Pose& pose{InApp.MotionRuntime.GetFinalPose()};
            const Anim::Skeleton& skeleton{InApp.MotionRuntime.GetDatabase().SkeletonData};
            if (!pose.IsValid(skeleton.Joints.size()))
            {
                return;
            }
            const float yawCosine{std::cos(InApp.Movement.Yaw)};
            const float yawSine{std::sin(InApp.Movement.Yaw)};
            for (std::size_t index{0U}; (index < skeleton.Feet.size()) && (OutQuery.SupportCount < Anim::MaxSupports);
                 ++index)
            {
                const Anim::FootDefinition& foot{skeleton.Feet[index]};
                if (!skeleton.IsFootValid(foot))
                {
                    continue;
                }
                const Anim::Vec3 reference{FootContactPoint(pose, foot)};
                // 支撑面来自脚下实际 trace，而不是写死 y=0/+Y：台阶/斜坡/高台才能给出
                // 正确的平面点与法线。
                const Math::Vec3 worldFoot{
                    InApp.Movement.Position.x + (reference.X * yawCosine) + (reference.Z * yawSine),
                    InApp.Movement.Position.y,
                    InApp.Movement.Position.z - (reference.X * yawSine) + (reference.Z * yawCosine)};
                const Scene::SurfaceHit ground{InCollision.RaycastDown(
                    Math::Vec3{worldFoot.x, InApp.Movement.Position.y + 2.0F, worldFoot.z}, 4.0F)};
                Anim::SupportPlane& plane{OutQuery.Supports[OutQuery.SupportCount++]};
                if (ground.HasHit)
                {
                    const Math::Vec3 localPoint{ToLocalYaw(yawCosine, yawSine, ground.Point - InApp.Movement.Position)};
                    const Math::Vec3 localNormal{ToLocalYaw(yawCosine, yawSine, ground.Normal)};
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

        /**
         * @brief 构建搜索专用的环境代理与 6 段轨迹预测。
         *
         * 只有 MaySearchThisTick / 10 Hz 刷新 / 转身时调用；连续层不搜索时由调用方
         * 复用 @c LastPrediction，避免每 tick 重复几百次地形射线。
         */
        void BuildSearchPayload(LabApp& InApp,
                                const Scene::SceneCollision& InCollision,
                                const LabMoveConfig& InConfig,
                                Anim::MotionQuery& OutQuery) noexcept
        {
            OutQuery.EnvironmentCount = 0U;
            const Anim::MotionDatabase& database{InApp.MotionRuntime.GetDatabase()};
            const LabSprintState& sprint{InApp.Movement.Sprint};
            const bool sprintActive{sprint.Active()};
            const float horizontalSpeed{
                glm::length(Math::Vec3{InApp.Movement.Velocity.x, 0.0F, InApp.Movement.Velocity.z})};
            const float yawCosine{std::cos(InApp.Movement.Yaw)};
            const float yawSine{std::sin(InApp.Movement.Yaw)};

            // 一次遍历同时收集环境代理与预测障碍：两者都是“离角色足够近的盒体”，
            // 分开遍历会把同一组盒子扫两遍。
            constexpr std::uint32_t MaxPredictionObstacles{64U};
            std::array<Anim::TrajectoryObstacle, MaxPredictionObstacles> obstacles{};
            std::uint32_t obstacleCount{0U};
            // 冲刺查询的可达距离更长；预测必须用当前档位速度，否则贴墙/障碍会在
            // 1.2 s 轨迹的后半段漏报。Enter/Loop 用冲刺档；Exit 的目标速度为 0，
            // 但当前速度仍高，reach 取 max(target, current) 避免漏掉制动滑行距离。
            const bool sprintDemand{sprintActive || sprint.Intent};
            const float sprintSpeed{std::max(InConfig.Sprint.LoopSpeedMps, InConfig.MaxSpeedMps)};
            // 目标速度已按当前动作/方向选定（侧移 0.58、正向 1.07、Jog 2.8）；预测用
            // GaitTarget 而不是全局 MaxSpeed，否则侧移轨迹会按 1.1 m/s 外推而过冲。
            const float targetMaxSpeed{std::max(InApp.Movement.GaitTarget, 0.10F)};
            const float reach{(database.TrajectoryTimes[Anim::TrajectorySampleCount - 1U] *
                               std::max(targetMaxSpeed, horizontalSpeed)) +
                              2.0F};
            InCollision.ForEachBox(
                [&](const Math::Vec3& InMin, const Math::Vec3& InMax, Scene::SurfaceMaterial InMaterial)
                {
                    if (OutQuery.EnvironmentCount < Anim::MaxEnvironmentProxies)
                    {
                        const Math::Vec3 center{
                            (InMin.x + InMax.x) * 0.5F, (InMin.y + InMax.y) * 0.5F, (InMin.z + InMax.z) * 0.5F};
                        const Math::Vec3 relative{ToLocalYaw(yawCosine, yawSine, center - InApp.Movement.Position)};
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
                            obstacles[obstacleCount++] = Anim::TrajectoryObstacle{
                                Anim::Vec3{InMin.x, InMin.y, InMin.z}, Anim::Vec3{InMax.x, InMax.y, InMax.z}};
                        }
                    }
                });

            // 前向预测：从当前速度出发，按与移动壳相同的加减速/转向限速预测 0.2–1.2 s，
            // 再用同一条圆-盒规则截断/贴墙滑动。环境盒体只参与预测，不改变移动壳本身。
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
            // The per-animation drive accelerates at the rate the delivered propulsion supports,
            // not at the input-driven design rate. Feed the measured body acceleration into the
            // prediction; the design rate remains the fallback when the kernel is not active.
            if (InApp.Kernel.Active && (InApp.Kernel.PropulsionAccelMps2 > 0.05))
            {
                const float deliveredAccel{
                    std::clamp(static_cast<float>(InApp.Kernel.PropulsionAccelMps2), 0.5F, 30.0F)};
                prediction.AccelerationMps2 = deliveredAccel;
                prediction.DecelerationMps2 = deliveredAccel;
            }
            // 预测的职责是“接下来会走的路”，不是把当前转速外推到整段 1.2 s：玩家把
            // 视角转 45° 后停手，角色转完 45° 就一直走直线，不会继续绕圈。目标方向
            // 直接取**状态意图** `Movement.Steering`（输入已在移动层解析成世界方向），
            // 速度方向按**可达转速**收敛，到达目标后沿它直行。
            //  * WASD 直接换向：Steering 已换向，按 PredictionTurnRate 收敛（对齐时直线）；
            //  * 转视角：Steering 是输入在视角坐标系下的方向，按可达转速收敛；
            //  * 无输入：Steering 无效，沿当前速度滑行减速。
            // 查询不再自己解析 `ViewYaw + 输入角`：那份解析只存在于移动层的状态里，
            // 避免“移动按一份意图转、动画按另一份算”的分叉。
            const bool viewTurning{InApp.Movement.HasMoveInput &&
                                   (InApp.Movement.Steering.Valid &&
                                    (InApp.Movement.Steering.FastTurn || (std::fabs(InApp.Movement.YawRate) > 0.25F)))};
            prediction.MaxCurveAngleRadians = 0.0F;
            prediction.DesiredYawRateRadPerSec = 0.0F;
            prediction.TurnRateRadPerSec = InConfig.PredictionTurnRateRadPerSec;
            if (viewTurning && (horizontalSpeed > 0.10F))
            {
                // 可达转速：Jog 的支撑相只占 12–14%，速度方向平均只转身体转速的 1/3，
                // 取速度方向自己的 0.20 s 低通 + 身体领先差角前瞻；Walk/低速大角度时
                // 接触占空比 55–70%，速度跟得住身体，直接取身体转速。
                const float velocityYaw{std::atan2(InApp.Movement.Velocity.x, InApp.Movement.Velocity.z)};
                const float bodyLead{std::remainder(InApp.Movement.Yaw - velocityYaw, 6.2831853F)};
                const float leadRate{InConfig.PredictionLeadRatePerRadian * std::fabs(bodyLead)};
                float turnRate{std::max(std::fabs(InApp.Movement.VelocityYawRate), leadRate)};
                const Anim::MotionDatabase& predictDatabase{InApp.MotionRuntime.GetDatabase()};
                const std::uint32_t predictClip{InApp.MotionReport.SelectedClip};
                const bool walkGait{(predictClip < predictDatabase.Clips.size()) &&
                                    Anim::HasTag(predictDatabase.Clips[predictClip].Tags, Anim::ClipTag::Walk) &&
                                    !Anim::HasTag(predictDatabase.Clips[predictClip].Tags, Anim::ClipTag::Jog)};
                const bool lowSpeedTurn{(horizontalSpeed < 3.50F) && (std::fabs(InApp.Movement.YawRate) > 0.50F)};
                if (walkGait || lowSpeedTurn)
                {
                    turnRate = std::max(turnRate, std::fabs(InApp.Movement.YawRate));
                }
                prediction.TurnRateRadPerSec = std::clamp(turnRate, 0.05F, InConfig.PredictionTurnRateRadPerSec);
                // 目标方向直接读状态意图（输入已在移动层解析，含 >120° 掉头回退），
                // 查询不再重新解析输入。
                const float targetYaw{InApp.Movement.Steering.Valid ? InApp.Movement.Steering.Yaw : velocityYaw};
                prediction.DesiredVelocity =
                    Anim::Vec3{std::sin(targetYaw), InApp.Movement.DesiredVelocity.y, std::cos(targetYaw)};
            }
            prediction.CharacterRadiusMeters = InConfig.RadiusMeters;
            prediction.CharacterHeightMeters = InConfig.HeightMeters;
            prediction.StepHeightMeters = InConfig.StepHeightMeters;
            prediction.GroundProbe = ProbeTrajectoryGround;
            prediction.GroundUserData = &InCollision;
            prediction.MaxWalkableSlopeCos = InConfig.MaxWalkableSlopeCos;
            prediction.MaxFallSpeedMps = InConfig.MaxFallSpeedMps;
            prediction.SlopeStandoffMeters = InConfig.RadiusMeters;
            Anim::PredictTrajectory(prediction,
                                    std::span<const Anim::TrajectoryObstacle>(obstacles.data(), obstacleCount),
                                    InApp.LastPrediction);
            OutQuery.Trajectory = InApp.LastPrediction.Samples;
        }

    }  // namespace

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
        // 查询速度用**真实身体速度**：冲刺、转身、反向探针都依赖它做距离匹配与片段选择；
        // 用意图速度会让 Jog/转身在身体没跟上时选到 Idle，腿部动画直接崩。
        const Math::Vec3 queryVelocity{InApp.Movement.Velocity};
        OutQuery.Velocity = Anim::Vec3{queryVelocity.x, queryVelocity.y, queryVelocity.z};
        OutQuery.Yaw = InApp.Movement.Yaw;
        OutQuery.YawRate = InApp.Movement.YawRate;
        OutQuery.Mode = Anim::AuthorityMode::Blended;
        // 融合档的接地判定来自内核接触：没有已确认的脚支撑就是空中，运行时据此关闭脚锁。
        OutQuery.Grounded = IsLabKernelActive(InApp) ? ((InApp.Kernel.SupportedFootCount > 0U) ? 1U : 0U) : 1U;
        OutQuery.Gravity = 9.81F;
        OutQuery.TimeScale = 1.0F;
        // 播放率走独立的步幅参考，而不是内核逐 tick 有接触纹波的身体速度：融合档
        // 侧移实测身体速度在 0.54–0.63 m/s 之间跳，直接拿它算播放率会让腿的步频
        // 跟着接触抖。搜索/方向混合仍用 Velocity。
        //
        // 例外：起步/急停后的重新加速阶段，身体被接触与发力前摇压得比 GaitSpeed
        // 慢；若仍按 GaitSpeed 播，腿在身体前面扫，支撑脚必滑。此时播放率跟**实际
        // 身体速度**，等身体追上目标（≥85%）再平滑切回 GaitSpeed，避免接触纹波。
        float playbackSpeed{InApp.Movement.GaitSpeed};
        const float actualSpeed{glm::length(Math::Vec3{queryVelocity.x, 0.0F, queryVelocity.z})};
        /**
         * @brief 制动段（反向急停保持段）：Walk 按**身体实际速度**播放。
         *
         * 保持段里身体带着旧动量，播放率跟实际速度收放：速度降到 0，动画按同一比例
         * 线性收住；不再用固定 0.65× 地板让腿在刹停后继续走，也不切 Idle。
         */
        const bool brakeGait{InApp.Movement.Intent.Braking && (actualSpeed > 0.20F)};

        /**
         * @brief 收油减速：Walk 按身体速度重定时。
         *
         * Walk 的 authored 只有 1.07 m/s，1.5× 上限只能到 1.6 m/s，奔跑减速到
         * 5.5 m/s 时支撑脚被拖滑 3–4 m/s。这里把播放率交给身体速度，让鞋底行程
         * 等于身体位移（“刹车快速踱两步”）；上限 3.2× 受单帧关节步长门禁约束。
         */
        const bool transitionGait{InApp.Movement.GaitTransition && (actualSpeed > 0.20F)};
        /**
         * @brief 切向急停（90°–135° 切向，非掉头）：Jog 按身体速度重定时。
         *
         * 保持段请求为 0（只制动），但动画若仍按 1× 播 Jog，腿以 5.5 m/s 迈步而身体
         * 在减速——支撑脚被拖着滑，直到速度掉到 2 m/s 左右才“看起来刹住”。这里让
         * 播放率跟身体速度（1→0.2×）：腿随身体一起收住，支撑脚与地面同速，观感是
         * 刹车而不是继续跑。掉头（BrakeWalk）仍走 brakeGait 的 4× 路径。
         */
        // 只覆盖奔跑档（>2.0 m/s）的切向急停：走路反向/急停的播放规则由 brakeGait
        // 与 1× 过渡负责，不能被这里的重定时改写。
        const bool cutBrake{InApp.Movement.Intent.Braking && !InApp.Movement.Sprint.BrakeWalk && (actualSpeed > 2.00F)};
        // 上下坡：身体被静摩擦锥与重力前馈压成"发力慢"的加速曲线，水平速度长期低于
        // GaitSpeed。距离匹配必须跟**实际水平速度**，否则腿按 1.07 的 authored 步频走、
        // 身体每 tick 只前进 cosθ 那么多——脚在支撑相里被拖着滑。平地的 85% 迟滞保留，
        // 它挡的是接触纹波；坡上直接用实际速度，动画随发力自然变慢。
        const bool slopePlayback{InApp.Kernel.Active && InApp.Kernel.SlopeDrive};
        if (slopePlayback)
        {
            playbackSpeed = actualSpeed;
        }
        else if (transitionGait || cutBrake)
        {
            playbackSpeed = actualSpeed;
        }
        else if (brakeGait)
        {
            playbackSpeed = actualSpeed;
        }
        else if (InApp.Movement.Sprint.Active() && (InApp.Movement.GaitSpeed > 0.30F) &&
                 (InApp.Movement.Sprint.PhaseSeconds < 0.80F) && (actualSpeed < (InApp.Movement.GaitSpeed * 0.85F)))
        {
            // 起步阶段身体被接触力压在 0.5–2.3 m/s，但 GaitSpeed 已到 2.8；
            // 这里先按 GaitSpeed 维持步态，等实际速度追到 85% 再交给距离匹配。
            // 旧逻辑在 actual≥0.60 就硬切，播放率会从 ~2.8× 一帧掉到 0.67×，
            // 动画看起来突然被抽慢。限制在起步 0.8 s 内，避免影响正常 Run/换向。
            playbackSpeed = InApp.Movement.GaitSpeed;
        }
        else if (InApp.Movement.HasMoveInput && (InApp.Movement.GaitTarget > 0.20F) &&
                 (actualSpeed < (playbackSpeed * 0.85F)))
        {
            playbackSpeed = actualSpeed;
        }
        OutQuery.PlaybackSpeedMps = playbackSpeed;
        // 制动段放宽距离匹配上限：Walk 才能按身体速度播（默认 1.5× 只能到 1.6 m/s，
        // 5 m/s 的制动段脚必滑）。下限放到 0 让刹停时动画真正停住。
        if (transitionGait)
        {
            OutQuery.DistanceMatchingMaxScale = InConfig.TransitionWalkMaxPlayback;
            OutQuery.DistanceMatchingMinScale = 0.0F;
        }
        else
        {
            OutQuery.DistanceMatchingMaxScale = brakeGait ? 4.0F : -1.0F;
            if (brakeGait)
            {
                OutQuery.DistanceMatchingMinScale = 0.0F;
            }
        }
        // 连续方向层跟**输入意图**而不是身体动量：WASD 反向/侧移时姿态立即转向，
        // 身体仍由内核按物理加速。没有输入时留零，退回身体速度/轨迹方向。
        // 制动段 DesiredVelocity 被清零（契约是“请求 0、只制动”），但**动画方向仍要跟
        // 输入**：否则急停期间姿态还停在旧方向，脚被旧动量和旧步幅横拖（--run-steer 的
        // wa_to_d 滑移 5.97）。用输入意图（内核 MotionIntent 的方向）做方向层目标：腿
        // 在制动的同时，新方向的步幅从第一帧就在（Shift+D 的腿部发力与腿部制动叠加）。
        // 只对**冲刺**的急停生效：走路的 A→D 急停契约是“先停住再转”（--quick-stop
        // 的 brake=1 门禁），那里动画跟着意图提前转向会把速度提前带走。
        Math::Vec3 wishVelocity{InApp.Movement.DesiredVelocity};
        if (InApp.Movement.Intent.WantsMove && InApp.Movement.Sprint.Active())
        {
            const Math::Vec3 intentWish{InApp.Movement.Intent.WishDirection()};
            if (glm::length(intentWish) > 0.10F)
            {
                wishVelocity = intentWish;
            }
        }
        const float wishSpeed{glm::length(Math::Vec3{wishVelocity.x, 0.0F, wishVelocity.z})};
        // 冲刺制动段（BrakeWalk）**强制**只选 Walk：Jog 的支撑占空比只有 ~14%，0.30 s
        // 制动窗口里几乎不产生接触冲量——把候选限制到 Walk，踩地的支撑相才能真正
        // 把旧动量吃掉（腿部制动），配合方向层按输入意图给新方向的腿发力。
        if (InApp.Movement.Sprint.BrakeWalk)
        {
            OutQuery.RequiredClipTags = Anim::ToMask(Anim::ClipTag::Walk);
        }
        if ((wishSpeed > 1.0e-3F) && InApp.Movement.HasMoveInput)
        {
            OutQuery.SteeringDirection = Anim::Vec3{wishVelocity.x / wishSpeed, 0.0F, wishVelocity.z / wishSpeed};
        }
        // 方向层每秒能转多少：ω ≤ a_turn / v。步幅方向必须跟得上身体速度，否则
        // 转向时脚会在世界里横拖（键位 90° 换向实测脚滑 3.6 m/s）。速度越高转得
        // 越慢，这就是“边跑边转”的物理上限；低速时退回配置的固定速率。
        {
            const float planarSpeed{glm::length(Math::Vec3{queryVelocity.x, 0.0F, queryVelocity.z})};
            // 只约束奔跑：走路的支撑相占空比高，身体跟得上 45° 键位跳变；加速度
            // 受限的是跑步的短支撑相，那里才需要按 a_turn/v 限制方向层速率。
            const bool running{(InApp.Movement.GaitTarget > 1.5F) || InApp.Movement.Sprint.Active() ||
                               InApp.Movement.Sprint.Intent};
            if (running && InApp.Settings.ContactLocomotion && (planarSpeed > 0.60F) &&
                (InConfig.TurnDirectionTractionMps2 > 0.2F))
            {
                // 键位换向按接触预算 a_turn / v 扫过 8 向。相机转向时控制帧本身已经
                // 按腿部牵引限速，方向层至少要一样快：否则步幅方向落后身体与速度，
                // 支撑脚被身体拖着横移（“滑步”），而 Lean/pivot 还在按身体转速工作。
                // 方向层跟状态意图走：相机转向与冲刺键位换向都按 Lean 快速档，
                // 步幅方向才追得上身体/速度，支撑脚不再被横拖。
                const bool fastTurn{InApp.Movement.Steering.Valid && InApp.Movement.Steering.FastTurn};
                float directionRate{InConfig.TurnDirectionTractionMps2 / planarSpeed};
                if (fastTurn || (std::fabs(InApp.Movement.ControlYawRate) > 0.10F))
                {
                    directionRate = std::max(directionRate, LegTurnRateLimit(InConfig, planarSpeed, fastTurn));
                }
                OutQuery.DirectionRateOverrideRadPerSec = std::clamp(directionRate, 0.50F, 6.5F);
            }
        }
        const float horizontalSpeed{glm::length(Math::Vec3{queryVelocity.x, 0.0F, queryVelocity.z})};
        const LabSprintState& sprint{InApp.Movement.Sprint};
        const bool sprintActive{sprint.Active()};
        // Turn-in-Place：只认“镜头在转”（相机转向）。仅用 WASD 换向时视角不变，
        // 身体偏航速率为 0，8 向步态已经覆盖方向变化，不能再叠 Lean。
        //
        // 权重有两个来源，取大者：
        // 1. 已经转起来的身体角速度（平滑、反应慢）；
        // 2. **转向需求**：镜头角速度/视角差角换算出的需求角速度乘以速度，就是
        //    这一转需要的向心加速度；除以腿部横向牵引 a_turn 得到“用掉多少抓地力”。
        //    大速度下身体角速度被限住时，Lean 已经按需求压下去——否则玩家先看到
        //    “镜头转了、人还在直着滑”，Lean 要等半秒才出现。
        {
            const float viewError{std::remainder(InApp.Movement.ViewYaw - InApp.Movement.Yaw, 6.2831853F)};
            // 冲刺键位换向（W→WA/WD）没有相机转动，需求来自**状态意图与速度的夹角**：
            // 45° 的换向按 0.35 s 收敛，需求角速度 2.24 rad/s × 速度 = 需要的向心加速度。
            // 不把这段算进 Lean，玩家看到的是“人已经斜着走、身体还是直的”。
            const float velocityYaw{std::atan2(InApp.Movement.Velocity.x, InApp.Movement.Velocity.z)};
            const float travelError{
                (InApp.Movement.Steering.Valid && (horizontalSpeed > 0.20F))
                    ? std::fabs(std::remainder(InApp.Movement.Steering.Yaw - velocityYaw, 6.2831853F))
                    : 0.0F};
            const float travelDemandRate{travelError / 0.35F};
            const float demandRate{std::max(
                std::max(std::fabs(InApp.Movement.ViewYawRate), std::fabs(viewError) / 0.35F), travelDemandRate)};
            const float requiredAccel{demandRate * horizontalSpeed};
            const float demandLean{(InConfig.TurnTractionMps2 > 0.5F)
                                       ? std::clamp(requiredAccel / InConfig.TurnTractionMps2, 0.0F, 1.0F)
                                       : 0.0F};
            const float yawRateMagnitude{std::fabs(InApp.Movement.YawRate)};
            const float span{
                std::max(InConfig.TurnBlendFullRateRadPerSec - InConfig.TurnBlendStartRateRadPerSec, 0.10F)};
            const float rateLean{
                std::clamp((yawRateMagnitude - InConfig.TurnBlendStartRateRadPerSec) / span, 0.0F, 1.0F)};
            const float weight{std::max(rateLean, demandLean * 0.90F)};
            const float forwardInput{InApp.Movement.CleanInput.y};
            const bool eligible{InApp.Movement.HasMoveInput && (horizontalSpeed > InConfig.TurnBlendMinSpeedMps) &&
                                (forwardInput > InConfig.TurnBlendMinForwardInput) && (weight > 0.05F)};
            if (eligible)
            {
                OutQuery.TurnInPlaceWeight = weight;
                // 方向取视角差角（意图）的符号；没有相机转动时取**状态意图与速度的
                // 夹角**（键位换向的左右），最后退回偏航速率。只看 viewError/YawRate
                // 会让 W+A 与 W+D 都用同一个 Lean 片段（方向源恒为 0）。
                const float travelDelta{(InApp.Movement.Steering.Valid)
                                            ? std::remainder(InApp.Movement.Steering.Yaw - velocityYaw, 6.2831853F)
                                            : 0.0F};
                const float directionSource{
                    (std::fabs(viewError) > 0.05F)
                        ? viewError
                        : ((std::fabs(travelDelta) > 0.05F) ? travelDelta : InApp.Movement.YawRate)};
                OutQuery.TurnInPlaceDirection = (directionSource > 0.0F) ? 1 : -1;
            }
        }
        // 快速移动转身时加快步频：同样的身体角速度下支撑相更短，脚被身体拖着扫过的
        // 距离更小。只调播放率，位移仍由输入速度积分；RM 路径不调（根位移由片段给出，
        // 加速播放会连带改变实际位移）。Run/Jog 走 PlaybackRateOverride 固定 1×，
        // 身体速度只影响位移，不再改变动作节拍。
        {
            const float turnDemand{std::min(
                1.0F, std::fabs(InApp.Movement.YawRate) / std::max(InConfig.FastMovingTurnRateRadPerSec, 1.0e-3F))};
            const bool turning{(horizontalSpeed > 0.20F) && (turnDemand > 0.05F)};
            const float cadence{turning ? (1.0F + (InConfig.MovingTurnCadenceGain * turnDemand)) : 1.0F};

            // 播放率 = 距离匹配（BasePlayback = bodySpeed / authored）× 转向步频。
            // 意图播放率/承重脚对齐会在冲刺、转身、反向时选到 Idle 或让身体冲过头、停不下，
            // 已撤回；脚滑留待 5.4b 的逐接触点锚点解决，不再用播放率补丁。
            // 支撑表面已伺服到输入意图，播放率只影响脚的视觉行程，不再带偏身体。
            // 高牵引（s < 0.15）、非冲刺时按承重脚把动画行程对齐到身体；冰/泥不补。
            if (!InConfig.RootMotionDriven)
            {
                // 支撑脚行程对齐对所有步态都成立：authored 速度按“2 × 足部峰峰值 / 周期”
                // 标定，支撑占空比大于 50% 的片段会被高估（前向实测 1.075 vs 0.94，
                // 侧移 0.583 vs 0.52）。只在 >0.8 m/s 启用时，侧移与斜向永远拿不到修正，
                // 身体相对脚必然前滑——这就是“只有前进正常”的直接来源。
                // Run/Jog **不**做支撑脚行程对齐：它们走 PlaybackRateOverride = 1×（见下），
                // 坡上也不例外。让奔跑按身体速度重定时会把坡上动画压成慢动作，
                // 而"坡上跑不快"是接触预算问题，不是动画节拍问题。
                const bool alignAllowed{!sprintActive && !sprint.Intent && (InApp.Movement.GaitTarget > 0.20F) &&
                                        (InApp.Kernel.SlipFraction < 0.15F)};
                // 上下界覆盖高估与低估两侧；正常收敛后应接近 1×。
                const float playbackAlign{alignAllowed ? std::clamp(InApp.Kernel.PlaybackAlign, 0.80F, 1.35F) : 1.0F};
                // 连续方向层保持主片段的相位，但播放率仍按**主片段**的 authoring speed 算。
                // 侧移时主片段可能是 Walk_Fwd（1.07），而目标速度是 Walk_L 的 0.58，
                // body/authored 会把动画压到 0.54×。用“主片段 authoring / 本动作目标速度”
                // 抵消掉这层差异，让播放率回到 bodySpeed / GaitTarget。
                float authoredScale{1.0F};
                const std::uint32_t selected{InApp.MotionReport.SelectedClip};
                const Anim::MotionDatabase& database{InApp.MotionRuntime.GetDatabase()};
                if (!brakeGait && !transitionGait && !cutBrake && (InApp.Movement.GaitTarget > 0.20F) &&
                    (selected < database.Clips.size()))
                {
                    const float primaryAuthored{database.Clips[selected].AuthoredSpeedMps};
                    if (primaryAuthored > 0.05F)
                    {
                        authoredScale = primaryAuthored / InApp.Movement.GaitTarget;
                    }
                }
                OutQuery.TimeScale = (turning ? cadence : 1.0F) * playbackAlign * authoredScale;
            }
            // Run/Jog 固定 1× 播放：身体加速/减速/制动只改变位移，不改变动作节拍。
            // 用片段标签而不只是 Sprint 状态，保证收跑/制动期间仍在播 Jog 的帧也是 1×。
            const Anim::MotionDatabase& playbackDatabase{InApp.MotionRuntime.GetDatabase()};
            const std::uint32_t playbackClip{InApp.MotionReport.SelectedClip};
            const bool walkClip{(playbackClip < playbackDatabase.Clips.size()) &&
                                Anim::HasTag(playbackDatabase.Clips[playbackClip].Tags, Anim::ClipTag::Walk) &&
                                !Anim::HasTag(playbackDatabase.Clips[playbackClip].Tags, Anim::ClipTag::Jog) &&
                                !Anim::HasTag(playbackDatabase.Clips[playbackClip].Tags, Anim::ClipTag::Run)};
            const bool walkForward{(std::fabs(InApp.Movement.CleanInput.y) > 0.80F) &&
                                   (std::fabs(InApp.Movement.CleanInput.x) < 0.20F)};
            InApp.Movement.WalkOneX = walkClip && walkForward && InApp.Movement.RootDistanceValid;
            const bool runClip{(playbackClip < playbackDatabase.Clips.size()) &&
                               (Anim::HasTag(playbackDatabase.Clips[playbackClip].Tags, Anim::ClipTag::Jog) ||
                                Anim::HasTag(playbackDatabase.Clips[playbackClip].Tags, Anim::ClipTag::Run) ||
                                Anim::HasTag(playbackDatabase.Clips[playbackClip].Tags, Anim::ClipTag::RunEnter) ||
                                Anim::HasTag(playbackDatabase.Clips[playbackClip].Tags, Anim::ClipTag::RunExit) ||
                                Anim::HasTag(playbackDatabase.Clips[playbackClip].Tags, Anim::ClipTag::SprintEnter) ||
                                Anim::HasTag(playbackDatabase.Clips[playbackClip].Tags, Anim::ClipTag::SprintExit))};
            // 入弯刹车（相机转向把速度收住）是 Run 固定 1× 的唯一例外：身体从
            // 5.5 m/s 刹到 2.4 m/s 时腿仍按 authored 全速迈步，支撑脚会相对地面
            // 往后扫，看起来就是“腿没刹、人在滑”。这里交给距离匹配按实际速度
            // 收放；转完、速度回来后又回到 authored 1×。
            const bool turnBraking{InApp.Movement.TurnBrakeSeconds > 0.0F};
            // Run/Jog 固定 1× …巡航段。**起步段例外**（只在坡上）：
            // 上坡时接触预算只允许 μ·g·cosθ − g·sinθ（32° 约 2–3.6 m/s²）的切向加速度，
            // 身体从静止到 5.5 m/s 要 1.5–2.6 s。这段时间若仍按 authored 1× 播，腿在
            // 全速迈步而身体几乎没动——玩家看到的就是"原地蹬腿"。起步段因此交给距离
            // 匹配（下限 0.55×，避免真变成慢动作），身体到速后平滑回到 1×：
            // 权重按 速度/目标速度 的 smoothstep 在 0.75→1.00 之间过渡，边界处两侧相等，
            // 不会在阈值上跳节拍。平地没有这一段（没有切平面限速），保持逐位 1×。
            float slopeStartPlayback{1.0F};
            bool slopeStartActive{false};
            if (InApp.Kernel.SlopeDrive && (sprintActive || sprint.Intent) && (InApp.Movement.GaitTarget > 0.20F))
            {
                const float ratio{horizontalSpeed / InApp.Movement.GaitTarget};
                const float blend{std::clamp((ratio - 0.75F) / 0.25F, 0.0F, 1.0F)};
                const float smooth{blend * blend * (3.0F - (2.0F * blend))};
                const float matched{std::clamp(ratio, 0.55F, 1.0F)};
                slopeStartPlayback = (matched * (1.0F - smooth)) + (1.0F * smooth);
                slopeStartActive = smooth < 0.999F;
            }
            if ((InApp.Movement.WalkOneX || runClip || sprintActive || sprint.Intent) && !transitionGait && !cutBrake)
            {
                OutQuery.PlaybackRateOverride = turnBraking ? 0.0F : (slopeStartActive ? slopeStartPlayback : 1.0F);
                OutQuery.TimeScale = 1.0F;
            }
            if (turnBraking)
            {
                OutQuery.PlaybackSpeedMps = horizontalSpeed;
                OutQuery.PlaybackRateOverride = 0.0F;
                OutQuery.TimeScale = 1.0F;
                OutQuery.DistanceMatchingMinScale = 0.0F;
            }
            // MM 方向过渡也必须 1×：旧实现用“旧主片段 authored / 新 GaitTarget”
            // 补偿方向混合，W→S 时旧片段 1.07、新目标 0.58，TimeScale 会瞬间升到
            // 1.84，过渡反而被加速。过渡期间固定 1×，让 0.2–0.35 s 的混合按
            // authored 速率播完；clip 变化也覆盖首个尚未标记 TransitionActive 的帧。
            const std::uint32_t previousFrame{InApp.MotionReport.PreviousFrame};
            const std::uint32_t previousClip{(previousFrame < playbackDatabase.Frames.size())
                                                 ? playbackDatabase.Frames[previousFrame].ClipIndex
                                                 : playbackClip};
            const bool clipChanged{previousClip != playbackClip};
            const bool transitioning{InApp.MotionReport.TransitionActive ||
                                     (InApp.MotionReport.TransitionWeight > 0.01F)};
            // 反向/大角度换向的第一个 tick 还没产生 TransitionActive，但 BrakeHold
            // 已经建立；同样按 1× 过渡，避免旧主片段比率抢先加速一帧。
            const bool reversing{InApp.Movement.Intent.Braking && InApp.Movement.HasMoveInput};
            if ((clipChanged || transitioning || reversing) && !turnBraking && !transitionGait && !cutBrake)
            {
                OutQuery.PlaybackRateOverride = 1.0F;
                OutQuery.TimeScale = 1.0F;
            }
        }
        const bool stopping{!sprintActive && !InApp.Movement.HasMoveInput && !InApp.Movement.TurnActive &&
                            (InApp.Movement.TurnRequestTimer <= 0.0F) && (horizontalSpeed < 0.20F)};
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
        // 制动步态：奔跑减速期间临时改播 Walk 家族。Jog 的支撑相只占 12–14%，
        // 腾空段没有任何接触点能按 μ_b·N 制动；Walk 的 55–70% 才有足够的接触预算，
        // 配合按身体速度的距离匹配（见 brakeGait），支撑脚滑移从 3.5–3.8 m/s 降下来。
        // 放在 ApplySprintQueryTags 之后：冲刺标签会写 RequiredClipTags，覆盖必须最后生效。
        if (InApp.Movement.Sprint.BrakeWalk)
        {
            OutQuery.Flags &=
                ~(Anim::MotionQueryFlagRun | Anim::MotionQueryFlagLockSelection | Anim::MotionQueryFlagIdle);
            OutQuery.Flags |= Anim::MotionQueryFlagLocomotion;
            OutQuery.RequiredClipTags = 0U;
            OutQuery.ExcludedClipTags = 0U;
            OutQuery.MaxCandidateFrameOffset = 0xFFFFFFFFU;
        }
        // W/S 反向时把候选锁到 Backward 循环：连续层在同一相位把 Fwd 插到 Bwd
        // 会让两只脚对穿；锁 Backward 后搜索会选一帧真正的 Bwd 姿态，再由
        // inertialization 过渡，避免先过渡到 Walk_L 再二次切到 Walk_Bwd。
        const Math::Vec3 desiredVelocity{InApp.Movement.DesiredVelocity};
        const float desiredVelocityLength{
            std::sqrt((desiredVelocity.x * desiredVelocity.x) + (desiredVelocity.z * desiredVelocity.z))};
        const float desiredForward{(std::sin(InApp.Movement.Yaw) * desiredVelocity.x) +
                                   (std::cos(InApp.Movement.Yaw) * desiredVelocity.z)};
        // Enter 阶段不参与这条覆盖：后退起跑没有 authored Enter，但一旦进入 Enter
        // （例如转身后的斜后起步），把候选改成 Jog|Loop|Backward 会让起跑片段在
        // 第一个过渡结束时被循环片段顶掉，阶段却还停在 Enter —— 身体被按住、
        // 原地跑完剩下的一整段。
        if ((sprint.Phase != LabSprintPhase::Enter) && (desiredVelocityLength > 0.10F) &&
            ((desiredForward / desiredVelocityLength) < -0.90F))
        {
            const std::uint32_t gaitTag{(sprintActive || sprint.Intent) ? Anim::ToMask(Anim::ClipTag::Jog)
                                                                        : Anim::ToMask(Anim::ClipTag::Walk)};
            OutQuery.RequiredClipTags =
                gaitTag | Anim::ToMask(Anim::ClipTag::Loop) | Anim::ToMask(Anim::ClipTag::Backward);
            // 纯 S 只允许 cardinal Bwd；Bwd_L/Bwd_R 是斜向片段，先选它会再切一次。
            OutQuery.ExcludedClipTags |=
                Anim::ToMask(Anim::ClipTag::StrafeLeft) | Anim::ToMask(Anim::ClipTag::StrafeRight);
        }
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
            // 选“终点角最接近请求”的片段：Turn90 的 root 约 92°、Turn180 约 172°，
            // 分界取 133°（两侧剩余角都在 45° 头/腰上限内）。旧阈值 170° 会让
            // 140°/160° 都播 Turn90，剩余 48°/68° 只能压给脊柱——那就是“麻花”。
            if (std::fabs(turnYaw) > 2.3213F)
            {
                OutQuery.Flags |= Anim::MotionQueryFlagTurn180;
            }
            else
            {
                OutQuery.Flags |= Anim::MotionQueryFlagTurn90;
            }
        }
        // 阻挡兜底：实际位移连续 0.10 s 跟不上指令时只允许 Idle。预测轨迹看不到
        // 三角形侧墙或复杂转角，不能作为唯一判据；这个 flag 由真实位移触发，先于
        // MaySearchThisTick 生效，让本 tick 就能构建完整查询并切 Idle。
        const auto forceIdleQuery = [&OutQuery]() noexcept
        {
            OutQuery.Flags &=
                ~(Anim::MotionQueryFlagLocomotion | Anim::MotionQueryFlagRun | Anim::MotionQueryFlagLockSelection);
            OutQuery.Flags |= Anim::MotionQueryFlagIdle;
            OutQuery.RequiredClipTags = 0U;
            OutQuery.ExcludedClipTags = 0U;
            OutQuery.MaxCandidateFrameOffset = 0xFFFFFFFFU;
        };
        // 有速度时继续播当前 Walk/Jog：撞墙/贴墙滑行可能让沿 wish 的进度很低，
        // 但身体还在移动，不能切 Idle（日志里出现速度 2.5 m/s 却播 Idle_Loop）。
        // 只有速度也降到停步阈值以下，Blocked 才允许 Idle-only 查询。
        // 急停保持段（反向/大角度换向）例外：位移故意落后于指令是“腿部制动”，
        // 这段播 WALK 制动姿态（脚踩住、腿几乎不动），绝不能切 Idle。
        if (InApp.Movement.Blocked && !InApp.Movement.Intent.Braking && (horizontalSpeed < 0.20F))
        {
            forceIdleQuery();
        }

        // 支撑面来自脚下实际 trace；查询契约要求模型空间。每 tick 都要更新：
        // FootGrounding 的台阶高差限制读取同一组支撑高度。
        BuildSupportPlanes(InApp, InCollision, OutQuery);

        // 昂贵的查询数据只在“可能搜索”、10 Hz 调试刷新或转身时构建。连续 Walk/Run
        // 由 8 向混合覆盖，运行时不会搜索；每 tick 重跑一遍轨迹预测在课程地形上
        // 约 0.1 ms，直线巡航时纯属浪费。MaySearchThisTick 为 false 时一定不会搜索，
        // 因此可以安全地保留上一帧的轨迹采样给调试绘制。
        const bool maySearch{InApp.MotionRuntime.MaySearchThisTick(OutQuery, InDeltaSeconds)};
        const float refreshSeconds{0.10F};
        const std::uint32_t refreshTicks{
            static_cast<std::uint32_t>(std::max(1.0F, std::round(refreshSeconds / std::max(InDeltaSeconds, 1.0e-4F))))};
        const bool refreshPayload{(InApp.Tick % refreshTicks) == 0U};
        // 转身时每 tick 重建：预测线在相机/身体快速转向时如果只按 10 Hz 刷新，
        // 会以 6 帧为步长跳变；直线巡航则没有可感知差异，仍走 10 Hz 节流。
        const bool steeringPrediction{std::fabs(InApp.Movement.YawRate) > 0.10F};
        const bool buildSearchPayload{maySearch || refreshPayload || steeringPrediction};
        InApp.LastPredictionFresh = buildSearchPayload;
        if (buildSearchPayload)
        {
            BuildSearchPayload(InApp, InCollision, InConfig, OutQuery);
        }
        else
        {
            // 连续层不搜索；沿用上一份局部轨迹，调试线在 10 Hz 刷新间保持可见。
            OutQuery.Trajectory = InApp.LastPrediction.Samples;
        }

        // 迎面上墙/障碍：预测不再前进、末速度也归零，但输入仍按着。locomotion 查询会把
        // 候选钉在 Walk 上，表现成贴墙原地踏步；这里改成 Idle-only，等预测重新畅通
        // （转向或离开）后自然恢复移动。只有本 tick 重建过预测才采用该判定；若沿用
        // 旧轨迹，实际位移的 Blocked 状态已经负责同一件事。
        const bool headOnBlocked{buildSearchPayload && InApp.LastPrediction.HeadOnBlocked &&
                                 (InApp.LastPrediction.PredictedDistanceMeters < 0.10F)};
        if ((InApp.Movement.Blocked || headOnBlocked) && (horizontalSpeed < 0.20F))
        {
            // 撤销冲刺候选标签和选择锁，让 Idle-only 搜索生效；否则 RequiredClipTags
            // 仍指向 Run/Jog，Idle flag 与冲刺标签会互相打架。速度还高时保持
            // Walk/Jog，由播放率随速度收住；不能人还在滑、动画已经站住。
            forceIdleQuery();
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
        const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
        if (InOutApp.Movement.BlockStarted || (InOutApp.Movement.BlockReleased && InOutApp.Movement.HasMoveInput))
        {
            // 被挡/脱困都立即取消过渡并发起搜索：旧 Walk 的 350 ms 过渡会把
            // “撞墙后还在走”或“离开墙后还停着”放大成肉眼可见的延迟。
            InOutApp.MotionRuntime.CancelTransition();
            InOutApp.Movement.DirectionSearchCooldown = 0.0F;
        }
        LabSprintState& sprint{InOutApp.Movement.Sprint};
        if (sprint.BrakeWalk && !sprint.PreviousBrakeWalk)
        {
            // 制动保持段的第一个 tick：立即取消当前过渡并搜索 Walk。等 10 Hz 搜索
            // 自己过去，保持段（0.30 s）里前 5–6 tick 还在播 Jog，腾空相没有接触脚，
            // 制动窗口一半被浪费。
            InOutApp.MotionRuntime.CancelTransition();
            InOutApp.Movement.DirectionSearchCooldown = 0.0F;
        }
        sprint.PreviousBrakeWalk = sprint.BrakeWalk;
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
        if (InOutApp.MotionReport.SelectedClip < database.Clips.size())
        {
            const Anim::ClipInfo& currentClipInfo{database.Clips[InOutApp.MotionReport.SelectedClip]};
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
            // 大范围相机转向：身体也走 Run 的半径换算角速度，不再被 Walk 的 6 rad/s
            // 快速档截断；A/D 的 8 向横移不改变控制帧，所以身体仍不会跟着侧移转。
            turnRateRadPerSec = EvaluateRunTurnRate(InConfig, movingSpeed);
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
        // 相机转向的身体角速度上限：速度 v 下腿部只能提供 a_turn 的横向牵引，
        // 对应角速度 a_turn / v。超过它时身体转过去、速度转不过去，支撑脚就被身体
        // 拖着扫（溜冰）。这里按牵引限速，差额由 TurnInPlace 的 Lean 混合与入弯
        // 刹车补上；纯 WASD 换向不改变控制帧，因此不受这条限制影响。
        if (IsLabKernelActive(InOutApp) && InOutApp.Movement.HasMoveInput && (movingSpeed > 0.40F))
        {
            const bool cameraTurn{
                sprintActive &&
                ((std::fabs(InOutApp.Movement.ViewYawRate) > 0.40F) ||
                 (std::fabs(std::remainder(InOutApp.Movement.ViewYaw - InOutApp.Movement.Yaw, 6.2831853F)) > 0.20F))};
            turnRateRadPerSec = std::min(turnRateRadPerSec, LegTurnRateLimit(InConfig, movingSpeed, cameraTurn));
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
        // 冲刺中的大角度输入切向（WA→D）：10 Hz 搜索的 21 tick 冷却期间片段还停在旧
        // 方向。输入方向本身一步转了 60° 以上时立即请求搜索，片段/姿态当 tick 跟上。
        {
            const Math::Vec3 wishNow{InOutApp.Movement.DesiredVelocity.x, 0.0F, InOutApp.Movement.DesiredVelocity.z};
            const float wishNowSpeed{glm::length(wishNow)};
            if (InOutApp.Movement.PreviousWishValid && (wishNowSpeed > 0.10F) &&
                (InOutApp.Movement.DirectionSearchCooldown <= 0.0F))
            {
                const Math::Vec3 previousWish{InOutApp.Movement.PreviousWish.x, 0.0F, InOutApp.Movement.PreviousWish.z};
                const float previousSpeed{glm::length(previousWish)};
                if (previousSpeed > 0.10F)
                {
                    const float wishDot{glm::dot(previousWish / previousSpeed, wishNow / wishNowSpeed)};
                    if (wishDot < 0.50F)
                    {
                        InOutApp.MotionRuntime.RequestSearch();
                        InOutApp.Movement.DirectionSearchCooldown = 0.10F;
                    }
                }
            }
        }
        // 停止输入：Walk/Jog 的播放率随 bodySpeed 线性下降；速度接近 0（<0.20 m/s）
        // 才取消过渡并请求 Idle-only 搜索。不能像旧实现那样在 0.75 m/s 就切 Idle，
        // 否则玩家还能看见身体移动、动画已经站着不动。
        const bool stopping{!sprintActive && !InOutApp.Movement.HasMoveInput && !InOutApp.Movement.TurnActive &&
                            (InOutApp.Movement.TurnRequestTimer <= 0.0F) && (movingSpeed < 0.20F)};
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
            // 新请求立即取消过渡并强制搜索：Idle 的周期性帧切换（350 ms inertialization）
            // 会把 0.25 s 的 Turn 请求窗口整段挡住，转身片段永远等不到搜索机会。
            // 结束请求时只请求搜索、**不**取消过渡：非 RM fallback 的片尾收势要靠
            // inertialization 混回 Idle，硬切会把脚从最后一步直接弹回站姿。
            if (InOutApp.Movement.TurnActive)
            {
                InOutApp.MotionRuntime.CancelTransition();
            }
            else
            {
                InOutApp.MotionRuntime.RequestSearch();
            }
        }
        const bool profiling{InOutApp.Settings.TraceTiming || InOutApp.Settings.ProfileTick};
        const bool traceTiming{InOutApp.Settings.TraceTiming};
        std::chrono::steady_clock::time_point phaseStart{std::chrono::steady_clock::now()};
        // 每个阶段同时写两份账：TickTiming 是最近一 tick（性能面板），Timing 是
        // --trace-timing 的 120 tick 汇总。关闭 ProfileTick 时两块都不动。
        const auto recordPhase =
            [&profiling, &traceTiming, &phaseStart](double& InOutTickMicros, double& InOutTraceMicros) noexcept
        {
            if (!profiling)
            {
                return;
            }
            const double micros{MicrosecondsSince(phaseStart)};
            InOutTickMicros += micros;
            if (traceTiming)
            {
                InOutTraceMicros += micros;
            }
            phaseStart = std::chrono::steady_clock::now();
        };
        BuildMotionQuery(InOutApp, InCollision, InDeltaSeconds, InConfig, InOutApp.MotionQuery);
        recordPhase(InOutApp.TickTiming.Query, InOutApp.Timing.Query);
        {
            // Enter 相位把当前帧钉到方向对应的起跑片段；W+A/W+D 用 45° 版本，
            // 起跑中途加 A/D 时按当前相对时间换到对应方向。
            static LabSprintPhase lastSprintPhase{LabSprintPhase::None};
            static std::uint32_t enterFrames[3]{0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU};
            static int lastEnterSelection{-1};
            if (InOutApp.Movement.Sprint.Phase == LabSprintPhase::Enter)
            {
                // 起步第一帧的 CleanInput 还在去抖里（可能仍是 0 或上一个方向）：直接按它
                // 选会先播正向 Jog_Enter，去抖落地后再换到对角 Enter——起跑中途换片段，
                // 动画方向不对且当帧跳变。CleanInput 无效/接近零时改用**原始意图方向**。
                float strafe{InOutApp.Movement.CleanInput.x};
                if (!InOutApp.Movement.CleanInputValid || (std::fabs(strafe) < 0.20F))
                {
                    const Math::Vec3 wish{
                        InOutApp.Movement.DesiredVelocity.x, 0.0F, InOutApp.Movement.DesiredVelocity.z};
                    const float wishSpeed{glm::length(wish)};
                    if (wishSpeed > 0.10F)
                    {
                        const float controlYaw{InOutApp.Movement.ControlYaw};
                        const Math::Vec3 right{-std::cos(controlYaw), 0.0F, std::sin(controlYaw)};
                        strafe = glm::dot(wish / wishSpeed, right);
                    }
                }
                const int selection{(strafe < -0.20F) ? 1 : ((strafe > 0.20F) ? 2 : 0)};
                static const char* const enterNames[3]{"Jog_Enter", "Jog_Fwd_L_Enter", "Jog_Fwd_R_Enter"};
                if (enterFrames[selection] == 0xFFFFFFFFU)
                {
                    const auto& motionDatabase{InOutApp.MotionRuntime.GetDatabase()};
                    for (const auto& clip : motionDatabase.Clips)
                    {
                        if (clip.Name == enterNames[selection])
                        {
                            enterFrames[selection] = clip.FirstFrame;
                            break;
                        }
                    }
                }
                const bool phaseEdge{lastSprintPhase != LabSprintPhase::Enter};
                if ((enterFrames[selection] != 0xFFFFFFFFU) && (phaseEdge || (selection != lastEnterSelection)))
                {
                    std::uint32_t offset{0U};
                    if (!phaseEdge && (lastEnterSelection >= 0) &&
                        (enterFrames[static_cast<std::size_t>(lastEnterSelection)] != 0xFFFFFFFFU))
                    {
                        const std::uint32_t current{InOutApp.MotionRuntime.GetCurrentFrame()};
                        const std::uint32_t previousFirst{enterFrames[static_cast<std::size_t>(lastEnterSelection)]};
                        offset = (current > previousFirst) ? (current - previousFirst) : 0U;
                    }
                    if (InOutApp.Movement.Sprint.EntrySpeedMps > 0.60F)
                    {
                        const float windupFrames{std::max(0.0F, InOutApp.Sprint.EnterWindupSeconds) *
                                                 InOutApp.MotionRuntime.GetDatabase().FrameRate};
                        offset += static_cast<std::uint32_t>(std::lround(windupFrames));
                    }
                    InOutApp.MotionRuntime.SetCurrentFrame(enterFrames[selection] + offset);
                    lastEnterSelection = selection;
                }
            }
            else
            {
                // 离开 Enter 时只请求一次搜索，让 MM 自己过渡；不要硬切到 Idle
                // 首帧——那会把脚的位置瞬移，实测出现 18–47 m/s 的滑步尖峰。
                if (lastEnterSelection >= 0)
                {
                    InOutApp.MotionRuntime.RequestSearch();
                }
                lastEnterSelection = -1;
            }
            lastSprintPhase = InOutApp.Movement.Sprint.Phase;
        }
        // 起跑蓄力不再冻结动画：冻结会让 Enter 片段的蓄力段整体推迟（身体先动、动画
        // 后播），并在片段时间与阶段时钟之间拉开一个蓄力时长的错位，收尾只能等
        // 兜底计时器。位移由 WindupHold 负责（内核每 tick 清零速度），动画始终按
        // authored 1× 推进，蓄力结束的那一帧就是蹬地开始的那一帧。
        InOutApp.MotionRuntime.SetPaused(false);
        InOutApp.MotionRuntime.Tick(InOutApp.MotionQuery, InDeltaSeconds);
        recordPhase(InOutApp.TickTiming.Runtime, InOutApp.Timing.Runtime);
        InOutApp.MotionReport = InOutApp.MotionRuntime.GetReport();
        // ===== 协同层对账（规范 §13.4 / §13.7）：参考实现的固定步骤 =====
        // 下行：本 tick 查询 -> 内核量化契约；上行：动画报告 -> 内核报告。
        // 报告在这里闩锁（tick N 的产出在 N+1 被求解层读取），姿态修正在下一个
        // 显示姿态里消费；--trace-coupling 只控制打印，不控制这段是否执行。
        {
            // 协同契约的 Position 是求解层的身体状态位置（胶囊中心）；动画查询的
            // Position 是模型原点（脚底），两者相差半个身高。
            InOutApp.CouplingConfig.ProxyHalfHeight =
                Cbl::Kernel::Math::QuantizePosition(static_cast<double>(InConfig.HeightMeters) * 0.5);
            const Anim::Vec3 bodyPosition{InOutApp.Movement.Position.x,
                                          InOutApp.Movement.Position.y + (InConfig.HeightMeters * 0.5F),
                                          InOutApp.Movement.Position.z};
            CouplingKernel::MotionQuery couplingQuery{};
            Bridge::BuildKernelMotionQuery(InOutApp.MotionQuery, bodyPosition, couplingQuery);
            CouplingKernel::MotionReport couplingReport{};
            Bridge::BuildKernelMotionReport(InOutApp.MotionReport, InOutApp.MotionQuery, couplingReport);
            if (!InOutApp.Coupling.IsPrimed())
            {
                InOutApp.Coupling.Prime(couplingQuery);
            }
            (void)InOutApp.Coupling.Latch(couplingReport);
            // §9.13 白名单快照是同一份上行报告的投影。单槽闩锁：求解层在下一 tick 的
            // 步进里读 ServedGait（此时还是上一 tick 的产出），动画采样阶段在本 tick
            // 末尾读同一个槽位（此时已是本 tick 的产出）。
            Bridge::ProjectGaitState(couplingReport, InOutApp.MotionReport, InOutApp.MotionQuery, InOutApp.GaitState);
            InOutApp.ServedGait = InOutApp.GaitState;
            const CouplingKernel::ReconcileResult reconciled{
                InOutApp.Coupling.Reconcile(couplingQuery, couplingReport, InOutApp.CouplingConfig)};
            InOutApp.CouplingPose = reconciled.Pose;
            InOutApp.CouplingEvents = reconciled.Events;
            if (CouplingKernel::HasCouplingEvent(reconciled.Events, CouplingKernel::CouplingEvent::ReleaseFootLocks))
            {
                // 规范 §13.3：锚点失效（裁剪/模式切换/传送/过期）时释放脚锁与 pivot。
                ResetPivot(InOutApp);
                InOutApp.SecondaryLock.Reset();
            }
            if (InOutApp.Settings.TraceCoupling)
            {
                const CouplingKernel::MotionLedger& ledger{InOutApp.Coupling.GetLedger()};
                std::printf("COUPLING t=%llu mode=%u resid=(%.3f,%.3f,%.3f) yaw=%.3f offset=(%.3f,%.3f,%.3f) "
                            "yawOff=%.3f height=%.3f events=0x%x err=%u gait=%u/0x%x\n",
                            static_cast<unsigned long long>(InOutApp.Tick),
                            static_cast<unsigned>(ledger.Mode),
                            static_cast<double>(Cbl::Kernel::Math::DequantizePosition(ledger.RootResidualX)),
                            static_cast<double>(Cbl::Kernel::Math::DequantizePosition(ledger.RootResidualY)),
                            static_cast<double>(Cbl::Kernel::Math::DequantizePosition(ledger.RootResidualZ)),
                            static_cast<double>(Cbl::Kernel::Math::DequantizeAngle(ledger.RootResidualYaw)),
                            reconciled.Pose.Translation.X,
                            reconciled.Pose.Translation.Y,
                            reconciled.Pose.Translation.Z,
                            static_cast<double>(reconciled.Pose.Yaw),
                            static_cast<double>(Cbl::Kernel::Math::DequantizePosition(reconciled.Height.Delta)),
                            static_cast<unsigned>(reconciled.Events),
                            static_cast<unsigned>(reconciled.Error),
                            static_cast<unsigned>(InOutApp.ServedGait.ChannelCount),
                            static_cast<unsigned>(InOutApp.ServedGait.Flags));
            }
        }

        if (InOutApp.Settings.TraceMm)
        {
            const Anim::MotionDatabase& traceDatabase{InOutApp.MotionRuntime.GetDatabase()};
            const std::uint32_t clip{InOutApp.MotionReport.SelectedClip};
            const char* clipName{(clip < traceDatabase.Clips.size()) ? traceDatabase.Clips[clip].Name.c_str() : "?"};
            std::printf("MM t=%llu clip=%s frame=%u pb=%.2f ts=%.2f cost=%.4f current=%.4f eval=%u us=%.1f trans=%.2f "
                        "f0=%u/%u/%u f1=%u/%u/%u quality=0x%x authority=%u/%u c=0x%x rbYaw=%.3f ba=%.2f\n",
                        static_cast<unsigned long long>(InOutApp.Tick),
                        clipName,
                        InOutApp.MotionReport.SelectedFrame,
                        static_cast<double>(InOutApp.MotionReport.PlaybackScale),
                        static_cast<double>(InOutApp.MotionQuery.TimeScale),
                        static_cast<double>(InOutApp.MotionReport.Cost),
                        static_cast<double>(InOutApp.MotionReport.CurrentCost),
                        InOutApp.MotionReport.EvaluatedFrames,
                        static_cast<double>(InOutApp.MotionReport.SearchMicroseconds),
                        static_cast<double>(InOutApp.MotionReport.TransitionWeight),
                        static_cast<unsigned>(InOutApp.MotionReport.Feet[0U].Phase),
                        static_cast<unsigned>(InOutApp.MotionReport.Feet[0U].LockPhase),
                        static_cast<unsigned>(InOutApp.MotionReport.Feet[0U].Release),
                        static_cast<unsigned>(InOutApp.MotionReport.Feet[1U].Phase),
                        static_cast<unsigned>(InOutApp.MotionReport.Feet[1U].LockPhase),
                        static_cast<unsigned>(InOutApp.MotionReport.Feet[1U].Release),
                        InOutApp.MotionReport.QualityFlags,
                        static_cast<unsigned>(InOutApp.Movement.AuthorityReport.AcceptedCount),
                        static_cast<unsigned>(InOutApp.Movement.AuthorityReport.RejectedCount),
                        static_cast<unsigned>(InOutApp.Movement.AuthorityReport.ConflictFlags),
                        static_cast<double>(InOutApp.MotionReport.RootBoneYawOffset),
                        static_cast<double>(InOutApp.MotionRuntime.GetLocomotionBlendAngle()));
        }
        const float rootDistance{
            glm::length(Math::Vec3{InOutApp.MotionReport.RootDelta.X, 0.0F, InOutApp.MotionReport.RootDelta.Z}) /
            std::max(InDeltaSeconds, 1.0e-5F)};
        InOutApp.Movement.RootDistanceMps = rootDistance;
        InOutApp.Movement.RootDistanceValid = rootDistance > 0.05F;
        if (InConfig.RootMotionDriven && !sprint.Active() &&
            (InOutApp.MotionReport.SelectedClip < database.Clips.size()) &&
            (database.Clips[InOutApp.MotionReport.SelectedClip].RootPolicy == Anim::RootMotionPolicy::Extract))
        {
            // 姿势里的水平根位移已在 MotionRuntime::SampleFrame 剥离；这里消费同一 tick 的
            // RootDelta，让角色位置由动画驱动，避免“输入积分 + 动画根位移”双倍移动。
            const Math::Vec3 previousPosition{InOutApp.Movement.Position};
            InOutApp.Movement.Position.x += InOutApp.MotionReport.RootDelta.X;
            InOutApp.Movement.Position.z += InOutApp.MotionReport.RootDelta.Z;
            const bool collided{ResolveHorizontalCollisions(InOutApp.Movement, InCollision, InConfig)};
            StickToGround(InOutApp.Movement, InCollision, InConfig, previousPosition, InDeltaSeconds);
            const Math::Vec3 moved{InOutApp.Movement.Position - previousPosition};
            UpdateMovementBlocked(
                InOutApp.Movement,
                InOutApp.Movement.HasMoveInput,
                collided,
                glm::length(Math::Vec3{InOutApp.MotionReport.RootDelta.X, 0.0F, InOutApp.MotionReport.RootDelta.Z}),
                glm::length(Math::Vec3{moved.x, 0.0F, moved.z}),
                InDeltaSeconds);
        }
        bool selectedTurnClip{false};
        if (InOutApp.MotionReport.SelectedClip < database.Clips.size())
        {
            const Anim::ClipInfo& selected{database.Clips[InOutApp.MotionReport.SelectedClip]};
            selectedTurnClip = Anim::HasTag(selected.Tags, Anim::ClipTag::TurnLeft) ||
                               Anim::HasTag(selected.Tags, Anim::ClipTag::TurnRight);
            if (selectedTurnClip && (selected.RootPolicy == Anim::RootMotionPolicy::Extract))
            {
                // RM Turn：pose 已剥离 root yaw，这里把 root yaw 加回角色。
                // 转身期间身体角度只能沿本次转向继续走：片段的过渡/收势如果给出反向
                // 的 root delta，直接丢弃，避免身体瞬间往回甩（“转角瞬间回来”）。
                float turnDeltaYaw{InOutApp.MotionReport.RootDeltaYaw};
                if (InOutApp.Movement.TurnActive)
                {
                    const float turnDirection{(InOutApp.Movement.TurnRequestYaw >= 0.0F) ? 1.0F : -1.0F};
                    if ((turnDirection * turnDeltaYaw) < 0.0F)
                    {
                        turnDeltaYaw = 0.0F;
                    }
                }
                InOutApp.Movement.Yaw = std::remainder(InOutApp.Movement.Yaw + turnDeltaYaw, 6.2831853F);
                InOutApp.Movement.YawRate = 0.0F;
            }
            if (selectedTurnClip && InOutApp.Movement.TurnActive && (InOutApp.Movement.TurnRequestYaw != 0.0F))
            {
                // 片段完整播完（片段 root 就是 90/180），不按剩余角截断：截断会在
                // 抬脚相把片段掐断，收势的整个人体位移靠 inertialization 抹平，实测
                // 末帧关节跳变 0.24 m。片段结束后剩余角（≤45°）交给头/腰，不再
                // 起第二段、也不保持末帧——直接回 Idle，头/腰继续朝相机。
                // 非 RM Turn 片段（缺 RM 资产时的 fallback）同样在这里结束：它的身体
                // 角度由 StepFacing 的控制器补，片段结束不结束请求会让查询永远要求 Turn。
                const bool clipEnded{InOutApp.MotionReport.FrameTime >= (selected.Duration - 1.0e-3F)};
                if (clipEnded)
                {
                    InOutApp.Movement.TurnActive = false;
                    InOutApp.Movement.TurnRequestTimer = 0.0F;
                    InOutApp.Movement.TurnRequestYaw = 0.0F;
                    InOutApp.Movement.TurnRequestPeakYaw = 0.0F;
                    InOutApp.Movement.TurnCooldown = 0.20F;
                    InOutApp.MotionRuntime.RequestSearch();
                }
            }

            const int32_t assetClip{
                HostAnim::GetAssetClipIndex(InOutApp.MotionAssets, InOutApp.MotionReport.SelectedClip)};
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
            // 协同账本的姿态修正（模型空间根偏移 + 朝向）写在接地与脚锁之前：修正量来自
            // §13.4 的残差，Blended 模式下是低通后的有界值；零修正时不重算全局变换。
            if ((InOutApp.CouplingPose.Translation.X != 0.0) || (InOutApp.CouplingPose.Translation.Y != 0.0) ||
                (InOutApp.CouplingPose.Translation.Z != 0.0) || (InOutApp.CouplingPose.Yaw != 0.0F))
            {
                Bridge::ApplyPoseAdjustment(InOutApp.CouplingPose, displayPose, database.SkeletonData);
            }
            ApplyUpperBodyTwist(displayPose, InOutApp.UpperBodyJoints, InOutApp.Movement.UpperBodyYaw);
            UpdatePivotLock(InOutApp, displayPose, selectedTurnClip, InDeltaSeconds);
            recordPhase(InOutApp.TickTiming.Pose, InOutApp.Timing.Pose);
            if (InConfig.EnableFootGrounding)
            {
                FootGroundingInput groundingInput{};
                groundingInput.Collision = &InCollision;
                groundingInput.Report = &InOutApp.MotionReport;
                groundingInput.Position = Anim::Vec3{
                    InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z};
                groundingInput.Yaw = InOutApp.Movement.Yaw;
                groundingInput.Velocity = Anim::Vec3{
                    InOutApp.Movement.Velocity.x, InOutApp.Movement.Velocity.y, InOutApp.Movement.Velocity.z};
                groundingInput.HasMoveInput = InOutApp.Movement.HasMoveInput;
                // 身体支撑面：内核地面跟随本 tick 探到的那个面。显示根用它把身体的竖向位移
                // 分解成"沿坡面的量"与"跨级的跳变"（见 Animation/FootGrounding.h 的
                // RootJumpThreshold）。用逐脚法线会在屋脊上错判成每 tick 一次 5 cm 的跳变。
                if (IsLabKernelActive(InOutApp) && (InOutApp.Kernel.Ground.Grounded != 0U) &&
                    (InOutApp.Kernel.Ground.Walkable != 0U))
                {
                    groundingInput.SupportNormal =
                        Anim::Vec3{static_cast<float>(Contacts::DequantizeNormalAxis(InOutApp.Kernel.Ground.NormalX)),
                                   static_cast<float>(Contacts::DequantizeNormalAxis(InOutApp.Kernel.Ground.NormalZ)),
                                   static_cast<float>(Contacts::DequantizeNormalAxis(InOutApp.Kernel.Ground.NormalY))};
                    groundingInput.HasSupportNormal = true;
                }
                // 支撑/摆动一律按运行时的足相位；接地层再用探针几何做补充判定，
                // 不再有“Idle 强制双脚 stance”这类会与相位打架的开关。
                groundingInput.DeltaSeconds = InDeltaSeconds;
                UpdateFootGrounding(
                    InOutApp.Grounding,
                    MakeFootGroundingConfig(InConfig,
                                            IsLabKernelActive(InOutApp),
                                            InOutApp.Movement.Sprint.Active() || InOutApp.Movement.Sprint.Intent),
                    groundingInput,
                    database.SkeletonData,
                    displayPose,
                    InOutApp.GroundingDebug);
            }
            recordPhase(InOutApp.TickTiming.Grounding, InOutApp.Timing.Grounding);
            UpdateSecondaryFootLock(InOutApp, displayPose, InDeltaSeconds);
            UpdateTurnPivotLock(InOutApp, displayPose, InDeltaSeconds);
            if (!HostAnim::ApplyMotionPose(
                    InOutApp.Player, InOutApp.Asset, InOutApp.MotionAssets, displayPose, InOutApp.JointMatrices))
            {
                InOutApp.MotionMatchingReady = false;
                std::fprintf(stderr, "motion matching pose apply failed; animation updates stopped\n");
            }
            // 接触与滑移读数：在最终显示姿态（含接地修正）之后采样，量的是玩家真正看到的脚。
            SampleLabKernelContacts(InOutApp, InDeltaSeconds);
            // 阶段以实际播放的片段进度推进；这里 Player 已写入本 tick 的 clip/time。
            AdvanceSprintPhaseFromAnimation(InOutApp, InDeltaSeconds);
            recordPhase(InOutApp.TickTiming.Contacts, InOutApp.Timing.Contacts);
        }
    }

    /** 脚部修正调试：脚底 -> 目标、目标 -> 支撑面、支撑法线。 */
}  // namespace Cbl::Demo::AnimationLab