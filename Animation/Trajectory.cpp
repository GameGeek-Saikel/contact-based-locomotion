// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Trajectory.cpp
 * @brief 前向轨迹预测：目标驱动曲线 + 固定步长积分 + 盒体/陡坡碰撞与地形跟随。
 */

#include <Animation/Trajectory.h>

#include <algorithm>
#include <cmath>

namespace
{
    using namespace Cbl::Anim;

    [[nodiscard]] Vec3 RotateYaw(float InYaw, const Vec3& InValue) noexcept
    {
        return Rotate(FromAxisAngle(UpAxis, InYaw), InValue);
    }

    [[nodiscard]] Vec3 Horizontal(const Vec3& InValue) noexcept
    {
        return Vec3{InValue.X, 0.0F, InValue.Z};
    }

    /**
     * @brief 圆 vs AABB 的 collide-and-slide，规则与宿主移动壳一致。
     *
     * 低台阶（顶面 <= 脚底 + StepHeight）与头顶盒体（底面 >= 脚底 + 身高）不阻挡；
     * 其余盒体把位置推出并在朝盒体运动时消掉法向速度。最多 4 遍，处理角点。
     */
    [[nodiscard]] bool ResolveObstacles(const TrajectoryPredictionInput& InInput,
                                        std::span<const TrajectoryObstacle> InObstacles,
                                        float InFeetY,
                                        Vec3& InOutPosition,
                                        Vec3& InOutVelocity) noexcept
    {
        const float radius{std::max(0.01F, InInput.CharacterRadiusMeters)};
        const float radiusSquared{radius * radius};
        bool anyHit{false};
        for (std::uint32_t pass{0U}; pass < 4U; ++pass)
        {
            bool hit{false};
            for (const TrajectoryObstacle& obstacle : InObstacles)
            {
                if (obstacle.Max.Y <= (InFeetY + InInput.StepHeightMeters))
                {
                    continue;
                }
                if (obstacle.Min.Y >= (InFeetY + InInput.CharacterHeightMeters))
                {
                    continue;
                }
                const float closestX{std::clamp(InOutPosition.X, obstacle.Min.X, obstacle.Max.X)};
                const float closestZ{std::clamp(InOutPosition.Z, obstacle.Min.Z, obstacle.Max.Z)};
                float normalX{InOutPosition.X - closestX};
                float normalZ{InOutPosition.Z - closestZ};
                const float distanceSquared{(normalX * normalX) + (normalZ * normalZ)};
                if (distanceSquared >= radiusSquared)
                {
                    continue;
                }

                float depth{0.0F};
                if (distanceSquared > 1.0e-8F)
                {
                    const float distance{std::sqrt(distanceSquared)};
                    normalX /= distance;
                    normalZ /= distance;
                    depth = radius - distance;
                }
                else
                {
                    // 圆心落在盒内：沿最近面推出，与移动壳的退化分支一致。
                    const float toMinX{InOutPosition.X - obstacle.Min.X};
                    const float toMaxX{obstacle.Max.X - InOutPosition.X};
                    const float toMinZ{InOutPosition.Z - obstacle.Min.Z};
                    const float toMaxZ{obstacle.Max.Z - InOutPosition.Z};
                    const float minPenetration{std::min({toMinX, toMaxX, toMinZ, toMaxZ})};
                    if (minPenetration == toMinX)
                    {
                        normalX = -1.0F;
                        normalZ = 0.0F;
                        depth = toMinX + radius;
                    }
                    else if (minPenetration == toMaxX)
                    {
                        normalX = 1.0F;
                        normalZ = 0.0F;
                        depth = toMaxX + radius;
                    }
                    else if (minPenetration == toMinZ)
                    {
                        normalX = 0.0F;
                        normalZ = -1.0F;
                        depth = toMinZ + radius;
                    }
                    else
                    {
                        normalX = 0.0F;
                        normalZ = 1.0F;
                        depth = toMaxZ + radius;
                    }
                }

                InOutPosition.X += normalX * depth;
                InOutPosition.Z += normalZ * depth;
                const float normalVelocity{(InOutVelocity.X * normalX) + (InOutVelocity.Z * normalZ)};
                if (normalVelocity < 0.0F)
                {
                    InOutVelocity.X -= normalX * normalVelocity;
                    InOutVelocity.Z -= normalZ * normalVelocity;
                }
                hit = true;
            }
            anyHit = anyHit || hit;
            if (!hit)
            {
                break;
            }
        }
        return anyHit;
    }

    /** @return 已校验的采样时刻；非法时回落到默认的 0.2–1.2 s 契约。 */
    [[nodiscard]] std::array<float, TrajectorySampleCount> ValidTimes(
        const std::array<float, TrajectorySampleCount>& InTimes) noexcept
    {
        for (std::uint32_t sample{0U}; sample < TrajectorySampleCount; ++sample)
        {
            if (!std::isfinite(InTimes[sample]) || !(InTimes[sample] > 0.0F) ||
                ((sample > 0U) && !(InTimes[sample] > InTimes[sample - 1U])))
            {
                return DefaultTrajectoryTimes;
            }
        }
        return InTimes;
    }
}  // namespace

namespace Cbl::Anim
{
    void PredictTrajectory(const TrajectoryPredictionInput& InInput,
                           std::span<const TrajectoryObstacle> InObstacles,
                           TrajectoryPredictionResult& OutResult) noexcept
    {
        OutResult = TrajectoryPredictionResult{};
        const std::array<float, TrajectorySampleCount> times{ValidTimes(InInput.Times)};
        const float totalTime{times[TrajectorySampleCount - 1U]};

        const Vec3 wish{Horizontal(InInput.DesiredVelocity)};
        const float wishSpeed{std::sqrt((wish.X * wish.X) + (wish.Z * wish.Z))};
        const bool hasWish{wishSpeed > 0.05F};
        const Vec3 current{Horizontal(InInput.Velocity)};
        const float currentSpeed{std::sqrt((current.X * current.X) + (current.Z * current.Z))};
        const float currentYaw{std::atan2(current.X, current.Z)};
        // 没有输入时沿当前速度滑行减速；wish 不能把方向拉回世界 +Z。
        const float wishYaw{hasWish ? std::atan2(wish.X, wish.Z) : ((currentSpeed > 0.05F) ? currentYaw : InInput.Yaw)};
        // 静止起步时控制器直接在 wish 方向加速；无输入时保持身体朝向。
        const float velocityYaw{(currentSpeed > 0.05F) ? currentYaw : (hasWish ? wishYaw : InInput.Yaw)};
        const float targetSpeed{hasWish ? std::max(0.0F, InInput.MaxSpeedMps) : 0.0F};
        const float turnRate{std::max(0.0F, InInput.TurnRateRadPerSec)};
        const float acceleration{hasWish ? std::max(0.0F, InInput.AccelerationMps2)
                                         : std::max(0.0F, InInput.DecelerationMps2)};

        // 目标驱动曲线：从当前速度方向弯向 wish；接近 180° 的后撤/急反转保持直线，
        // 让 S 仍按控制器一样减速—倒退，而不是在 1.2 s 内绕一个半圆。
        const float curveStartYaw{(currentSpeed > 0.05F) ? currentYaw : InInput.Yaw};
        const float curveTargetYaw{hasWish ? wishYaw : curveStartYaw};
        const float curveYawDelta{std::remainder(curveTargetYaw - curveStartYaw, 6.2831853F)};
        // MaxCurveAngleRadians=0 表示**关闭**目标曲线（键盘直接换向 / 视角拐弯都走
        // 直线+角速度前推的路径）；旧条件用 <= 让 0 反而在“wish 与速度同向”时走进了
        // 曲线分支，DesiredYawRate 被忽略，转视角的圆弧预测变成直线。
        const bool useCurve{hasWish && (currentSpeed > 0.05F) && (InInput.MaxCurveAngleRadians > 0.0F) &&
                            (std::fabs(curveYawDelta) < InInput.MaxCurveAngleRadians)};
        const float positionBias{std::max(0.01F, InInput.PositionBias)};
        const auto curveWeight = [&](float InTime) noexcept
        {
            const float normalized{std::clamp(InTime / totalTime, 0.0F, 1.0F)};
            return 1.0F - std::pow(1.0F - normalized, positionBias);
        };
        const auto velocityAt = [&](float InTime) noexcept
        {
            float yaw{velocityYaw};
            if (useCurve)
            {
                yaw = curveStartYaw + (curveYawDelta * curveWeight(InTime));
            }
            else
            {
                // 目标方向随“按住方向 + 转视角”的角速度前推：相机在转时 wish 在世界里
                // 也在转，预测才是真实圆弧，而不是直奔当前 wish 的一根弦。
                const float targetYaw{wishYaw + (InInput.DesiredYawRateRadPerSec * InTime)};
                const float maxTurn{turnRate * InTime};
                yaw = velocityYaw + std::clamp(std::remainder(targetYaw - velocityYaw, 6.2831853F), -maxTurn, maxTurn);
            }
            const float speed{(targetSpeed >= currentSpeed)
                                  ? std::min(targetSpeed, currentSpeed + (acceleration * InTime))
                                  : std::max(targetSpeed, currentSpeed - (acceleration * InTime))};
            return Vec3{std::sin(yaw) * speed, 0.0F, std::cos(yaw) * speed};
        };

        const float stepLimit{std::clamp(InInput.SubstepSeconds, 1.0e-4F, totalTime)};
        const std::uint32_t stepCount{std::max(1U, static_cast<std::uint32_t>(std::lround(totalTime / stepLimit)))};
        const float stepSeconds{totalTime / static_cast<float>(stepCount)};

        // 采样步：保持严格递增，并把末段钉在最后一个积分步。
        std::array<std::uint32_t, TrajectorySampleCount> sampleSteps{};
        std::uint32_t previousStep{0U};
        for (std::uint32_t sample{0U}; sample < TrajectorySampleCount; ++sample)
        {
            std::uint32_t step{static_cast<std::uint32_t>(
                std::clamp(std::lround(times[sample] / stepSeconds), 1L, static_cast<long>(stepCount)))};
            if ((sample > 0U) && (step <= previousStep))
            {
                step = std::min(previousStep + 1U, stepCount);
            }
            sampleSteps[sample] = step;
            previousStep = step;
        }
        sampleSteps[TrajectorySampleCount - 1U] = stepCount;

        const float targetYawDelta{std::remainder(InInput.ControlYaw - InInput.Yaw, 6.2831853F)};
        const float facingRange{std::max(1.0e-3F, InInput.FacingConvergenceSeconds)};
        const float facingBias{std::max(0.0F, InInput.FacingBias)};

        Vec3 position{InInput.Position};
        float feetHeight{InInput.Position.Y};
        Vec3 resolvedVelocity{velocityAt(0.0F)};
        float predictedDistance{0.0F};
        float freeDistance{0.0F};
        float exitSpeed{0.0F};
        float firstContactTime{-1.0F};
        float firstContactDistance{0.0F};

        std::uint32_t sampleIndex{0U};
        std::uint32_t leadInIndex{0U};
        bool intervalContact{false};
        float intervalActual{0.0F};
        float intervalFree{0.0F};

        for (std::uint32_t step{1U}; step <= stepCount; ++step)
        {
            const float previousTime{static_cast<float>(step - 1U) * stepSeconds};
            const float time{static_cast<float>(step) * stepSeconds};
            const Vec3 previousVelocity{velocityAt(previousTime)};
            const Vec3 nextVelocity{velocityAt(time)};
            // 速度在步内线性变化，梯形积分与离散状态同一口径。
            const Vec3 freeDelta{(previousVelocity + nextVelocity) * (0.5F * stepSeconds)};
            freeDistance += Length(freeDelta);

            const Vec3 previousPosition{position};
            position += freeDelta;
            resolvedVelocity = nextVelocity;
            bool hit{InInput.CollideWithObstacles && !InObstacles.empty() &&
                     ResolveObstacles(InInput, InObstacles, feetHeight, position, resolvedVelocity)};

            // 地形：陡坡只保留沿坡缘分量；可行走坡让脚底跟上地面；台阶高度内直接抬脚。
            if (InInput.GroundProbe != nullptr)
            {
                const TrajectoryGroundSample ground{
                    InInput.GroundProbe(Vec3{position.X, feetHeight, position.Z}, InInput.GroundUserData)};
                if (ground.HasHit)
                {
                    const float horizontalSquared{(ground.Normal.X * ground.Normal.X) +
                                                  (ground.Normal.Z * ground.Normal.Z)};
                    if ((ground.Normal.Y < InInput.MaxWalkableSlopeCos) && (horizontalSquared > 1.0e-6F))
                    {
                        const float inverseHorizontal{1.0F / std::sqrt(horizontalSquared)};
                        const Vec3 downhill{
                            ground.Normal.X * inverseHorizontal, 0.0F, ground.Normal.Z * inverseHorizontal};
                        const float uphillStep{((position.X - previousPosition.X) * downhill.X) +
                                               ((position.Z - previousPosition.Z) * downhill.Z)};
                        if (uphillStep < 0.0F)
                        {
                            position.X -= downhill.X * uphillStep;
                            position.Z -= downhill.Z * uphillStep;
                            const float uphillSpeed{(resolvedVelocity.X * downhill.X) +
                                                    (resolvedVelocity.Z * downhill.Z)};
                            if (uphillSpeed < 0.0F)
                            {
                                resolvedVelocity.X -= downhill.X * uphillSpeed;
                                resolvedVelocity.Z -= downhill.Z * uphillSpeed;
                            }
                            hit = true;
                        }
                    }

                    const float rise{ground.Height - feetHeight};
                    if (rise > InInput.StepHeightMeters)
                    {
                        // 高于台阶高的三角面/台沿按墙处理：本步不前进。
                        position = previousPosition;
                        hit = true;
                    }
                    else if (rise >= 0.0F)
                    {
                        feetHeight = ground.Height;
                    }
                    else
                    {
                        feetHeight = std::max(ground.Height,
                                              feetHeight - (std::max(0.0F, InInput.MaxFallSpeedMps) * stepSeconds));
                    }
                }
            }

            // 前缘探针：中心还没到坡脚时，胶囊前半已经会插进陡坡。按半径提前截断，
            // 规则与宿主 StickToGround 的前向探针一致；可行走坡（法线足够朝上）不触发。
            if ((InInput.GroundProbe != nullptr) && (InInput.SlopeStandoffMeters > 0.0F))
            {
                const Vec3 stepDelta{position.X - previousPosition.X, 0.0F, position.Z - previousPosition.Z};
                const float stepLength{Length(stepDelta)};
                if (stepLength > 1.0e-6F)
                {
                    const Vec3 forward{stepDelta.X / stepLength, 0.0F, stepDelta.Z / stepLength};
                    const Vec3 ahead{position.X + (forward.X * InInput.SlopeStandoffMeters),
                                     feetHeight,
                                     position.Z + (forward.Z * InInput.SlopeStandoffMeters)};
                    const TrajectoryGroundSample aheadGround{InInput.GroundProbe(ahead, InInput.GroundUserData)};
                    if (aheadGround.HasHit)
                    {
                        // 坡体侧面：前缘顶面高于台阶高，即使法线朝上也不能从侧面跨上去。
                        // 只对三角面生效；盒体顶面/墙交给 ResolveObstacles，避免把沿墙滑动误判成撞墙。
                        const bool triangleLedge{(aheadGround.Kind == TrajectoryGroundKind::Triangle) &&
                                                 (aheadGround.Height > (feetHeight + InInput.StepHeightMeters))};
                        if (triangleLedge)
                        {
                            position = previousPosition;
                            hit = true;
                            const float intoSlope{(resolvedVelocity.X * forward.X) + (resolvedVelocity.Z * forward.Z)};
                            if (intoSlope > 0.0F)
                            {
                                resolvedVelocity.X -= forward.X * intoSlope;
                                resolvedVelocity.Z -= forward.Z * intoSlope;
                            }
                        }
                        else if ((aheadGround.Normal.Y < InInput.MaxWalkableSlopeCos) &&
                                 (aheadGround.Height > (feetHeight + 0.02F)))
                        {
                            const float horizontalSquared{(aheadGround.Normal.X * aheadGround.Normal.X) +
                                                          (aheadGround.Normal.Z * aheadGround.Normal.Z)};
                            if (horizontalSquared > 1.0e-6F)
                            {
                                const float inverseHorizontal{1.0F / std::sqrt(horizontalSquared)};
                                const Vec3 downhill{aheadGround.Normal.X * inverseHorizontal,
                                                    0.0F,
                                                    aheadGround.Normal.Z * inverseHorizontal};
                                const float uphillStep{((position.X - previousPosition.X) * downhill.X) +
                                                       ((position.Z - previousPosition.Z) * downhill.Z)};
                                if (uphillStep < 0.0F)
                                {
                                    position.X -= downhill.X * uphillStep;
                                    position.Z -= downhill.Z * uphillStep;
                                    hit = true;
                                }
                            }
                            const float intoSlope{(resolvedVelocity.X * forward.X) + (resolvedVelocity.Z * forward.Z)};
                            if (intoSlope > 0.0F)
                            {
                                resolvedVelocity.X -= forward.X * intoSlope;
                                resolvedVelocity.Z -= forward.Z * intoSlope;
                            }
                        }
                    }
                }
            }

            const Vec3 actualDelta{position - previousPosition};
            const float actualLength{Length(actualDelta)};
            const float freeLength{Length(freeDelta)};
            predictedDistance += actualLength;
            intervalActual += actualLength;
            intervalFree += freeLength;
            intervalContact = intervalContact || hit;
            exitSpeed = actualLength / stepSeconds;
            if (hit && (firstContactTime < 0.0F))
            {
                firstContactTime = time;
                firstContactDistance = predictedDistance;
            }

            // 0.2 s 前的实际积分路径单独留给调试绘制：高速 Run 的 90° 转向约
            // 0.2 s 完成，只画首个特征采样会得到一条横穿转弯的直线。
            if ((leadInIndex < TrajectoryLeadInSampleCount) && (time >= TrajectoryLeadInTimes[leadInIndex]))
            {
                const Vec3 localPosition{RotateYaw(-InInput.Yaw, position - InInput.Position)};
                OutResult.LeadInPositions[leadInIndex] = Vec2{localPosition.X, localPosition.Z};
                OutResult.LeadInHeights[leadInIndex] = feetHeight;
                std::uint32_t flags{ToMask(TrajectorySampleFlag::None)};
                if (intervalContact)
                {
                    flags |= ToMask(TrajectorySampleFlag::Contact);
                    if (intervalActual < (intervalFree * 0.5F))
                    {
                        flags |= ToMask(TrajectorySampleFlag::Blocked);
                    }
                }
                OutResult.LeadInFlags[leadInIndex] = flags;
                ++leadInIndex;
            }

            if ((sampleIndex < TrajectorySampleCount) && (step == sampleSteps[sampleIndex]))
            {
                TrajectorySample& sample{OutResult.Samples[sampleIndex]};
                const Vec3 localPosition{RotateYaw(-InInput.Yaw, position - InInput.Position)};
                sample.Time = times[sampleIndex];
                sample.Position = Vec2{localPosition.X, localPosition.Z};
                const float normalized{std::clamp(times[sampleIndex] / facingRange, 0.0F, 1.0F)};
                const float rotationWeight{1.0F - std::pow(1.0F - normalized, facingBias)};
                const float sampleYaw{InInput.Yaw + (targetYawDelta * rotationWeight)};
                const Vec3 localDirection{
                    RotateYaw(-InInput.Yaw, Vec3{std::sin(sampleYaw), 0.0F, std::cos(sampleYaw)})};
                sample.Direction = Vec2{localDirection.X, localDirection.Z};
                OutResult.SampleHeights[sampleIndex] = feetHeight;

                std::uint32_t flags{ToMask(TrajectorySampleFlag::None)};
                if (intervalContact)
                {
                    flags |= ToMask(TrajectorySampleFlag::Contact);
                    if (intervalActual < (intervalFree * 0.5F))
                    {
                        flags |= ToMask(TrajectorySampleFlag::Blocked);
                    }
                }
                OutResult.Flags[sampleIndex] = flags;
                intervalContact = false;
                intervalActual = 0.0F;
                intervalFree = 0.0F;
                ++sampleIndex;
            }
        }

        OutResult.FirstContactTimeSeconds = firstContactTime;
        OutResult.FirstContactDistanceMeters = firstContactDistance;
        OutResult.PredictedDistanceMeters = predictedDistance;
        OutResult.FreeDistanceMeters = freeDistance;
        OutResult.ExitSpeedMps = exitSpeed;
        OutResult.HeadOnBlocked =
            (firstContactTime >= 0.0F) && ((freeDistance - predictedDistance) > 0.20F) && (exitSpeed < 0.30F);
    }
}  // namespace Cbl::Anim
