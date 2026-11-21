// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabMovement.cpp
 * @brief 动画 Lab 的移动壳：输入意图、位移权威分派与出生点落地。
 *
 * 位移有两条互斥的权威：
 *
 * * **融合档（默认）**：期望速度交给 CBL 内核，由接触预算与地形摩擦决定实际位移；
 *   本文件只算“玩家想要什么速度”，不写位置。
 * * **纯动画档（\c --mode internal-reference-animation）**：沿用输入积分 + 圆 vs 盒的水平碰撞 + 地面吸附，
 *   不启动内核角色。两条路径共用同一套输入/冲刺阶段/转向限速，避免手感分叉。
 */

#include <AnimationLab/Lab/LabInternal.h>

#include <SDL3/SDL.h>
#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace Cbl::Demo::AnimationLab
{
    [[nodiscard]] Math::Vec3 MoveTowards(const Math::Vec3& InCurrent,
                                         const Math::Vec3& InTarget,
                                         float InMaxDelta) noexcept
    {
        const Math::Vec3 delta{InTarget - InCurrent};
        const float distance{glm::length(delta)};
        if ((distance <= InMaxDelta) || !(distance > 0.0F))
        {
            return InTarget;
        }
        return InCurrent + ((delta / distance) * InMaxDelta);
    }

    [[nodiscard]] float ApproachAngle(float InCurrent, float InTarget, float InMaxDelta) noexcept
    {
        constexpr float TwoPi{6.283185307179586F};
        const float delta{std::remainder(InTarget - InCurrent, TwoPi)};
        return InCurrent + std::clamp(delta, -InMaxDelta, InMaxDelta);
    }

    namespace
    {
        [[nodiscard]] float Cross2D(const glm::vec2& InA, const glm::vec2& InB) noexcept
        {
            return (InA.x * InB.y) - (InA.y * InB.x);
        }

        /** @return 点到二维线段的最近点。 */
        [[nodiscard]] glm::vec2 ClosestOnSegment(const glm::vec2& InPoint,
                                                 const glm::vec2& InA,
                                                 const glm::vec2& InB) noexcept
        {
            const glm::vec2 ab{InB - InA};
            const float lengthSquared{glm::dot(ab, ab)};
            if (!(lengthSquared > 1.0e-10F))
            {
                return InA;
            }
            const float t{std::clamp(glm::dot(InPoint - InA, ab) / lengthSquared, 0.0F, 1.0F)};
            return InA + (ab * t);
        }

        /**
         * @brief 竖直三角形的顶缘在水平位置 @p InPoint 处的局部高度。
         *
         * 坡体侧墙由覆盖整段坡长的两个大三角形组成；用整块三角形的最高点判断“台阶还是墙”
         * 会把坡脚 10 cm 的侧缘也当成 1.2 m 的墙，角色从侧面永远上不了坡。这里只对
         * 二维投影退化的竖直面求局部顶缘：把顶点投影到 XZ 后取最长两点，再对每个端点取
         * 同位置顶点的最大 Y，最后按投影参数插值。斜顶三角形仍返回整体最高点，交给
         * 不可行走坡的既有规则整段阻挡。
         */
        [[nodiscard]] float LocalVerticalTop(const Math::Vec3& InA,
                                             const Math::Vec3& InB,
                                             const Math::Vec3& InC,
                                             const glm::vec2& InPoint,
                                             float InArea) noexcept
        {
            const float maximumY{std::max({InA.y, InB.y, InC.y})};
            if (std::fabs(InArea) >= 1.0e-7F)
            {
                return maximumY;
            }
            const std::array<glm::vec2, 3> points{{{InA.x, InA.z}, {InB.x, InB.z}, {InC.x, InC.z}}};
            const std::array<float, 3> heights{{InA.y, InB.y, InC.y}};
            std::size_t first{0U};
            std::size_t second{1U};
            float longest{-1.0F};
            for (std::size_t i{0U}; i < points.size(); ++i)
            {
                for (std::size_t j{i + 1U}; j < points.size(); ++j)
                {
                    const glm::vec2 delta{points[j] - points[i]};
                    const float lengthSquared{glm::dot(delta, delta)};
                    if (lengthSquared > longest)
                    {
                        longest = lengthSquared;
                        first = i;
                        second = j;
                    }
                }
            }
            if (!(longest > 1.0e-10F))
            {
                return maximumY;
            }
            const auto endpointTop = [&points, &heights](std::size_t InIndex) noexcept
            {
                float top{-std::numeric_limits<float>::max()};
                for (std::size_t index{0U}; index < points.size(); ++index)
                {
                    const glm::vec2 delta{points[index] - points[InIndex]};
                    if (glm::dot(delta, delta) < 1.0e-8F)
                    {
                        top = std::max(top, heights[index]);
                    }
                }
                return top;
            };
            const glm::vec2 start{points[first]};
            const glm::vec2 delta{points[second] - points[first]};
            const float t{std::clamp(glm::dot(InPoint - start, delta) / longest, 0.0F, 1.0F)};
            return endpointTop(first) + ((endpointTop(second) - endpointTop(first)) * t);
        }

        /**
         * @brief 水平圆 vs 竖直/陡峭三角形墙的 push-out。
         *
         * 坡体渲染有侧面墙，旧碰撞只登记了顶面，角色能从侧面走进坡体。这里只接受
         * 非可行走法线（侧墙/端墙/>45° 坡面），用二维投影把圆推出；竖直面的判定高度
         * 取角色水平位置处的局部顶缘（坡脚低侧缘是台阶，不是 1.2 m 的墙）。可行走坡顶
         * 交给 StickToGround 的射线/坡面逻辑，不在这里挡。
         */
        [[nodiscard]] bool PushOutOfTriangleWall(LabMoveState& InOutState,
                                                 const Math::Vec3& InA,
                                                 const Math::Vec3& InB,
                                                 const Math::Vec3& InC,
                                                 float InFeet,
                                                 const LabMoveConfig& InConfig) noexcept
        {
            const Math::Vec3 position{InOutState.Position};
            const float radius{InConfig.RadiusMeters};
            const float minimumX{std::min({InA.x, InB.x, InC.x})};
            const float maximumX{std::max({InA.x, InB.x, InC.x})};
            const float minimumZ{std::min({InA.z, InB.z, InC.z})};
            const float maximumZ{std::max({InA.z, InB.z, InC.z})};
            if (((position.x + radius) < minimumX) || ((position.x - radius) > maximumX) ||
                ((position.z + radius) < minimumZ) || ((position.z - radius) > maximumZ))
            {
                return false;
            }

            const Math::Vec3 edgeAB{InB - InA};
            const Math::Vec3 edgeAC{InC - InA};
            const Math::Vec3 normal{glm::cross(edgeAB, edgeAC)};
            const float normalLength{glm::length(normal)};
            if (!(normalLength > 1.0e-6F))
            {
                return false;
            }
            const Math::Vec3 unitNormal{normal / normalLength};
            if (unitNormal.y >= InConfig.MaxWalkableSlopeCos)
            {
                return false;
            }

            const glm::vec2 p{position.x, position.z};
            const glm::vec2 a{InA.x, InA.z};
            const glm::vec2 b{InB.x, InB.z};
            const glm::vec2 c{InC.x, InC.z};
            const float area{Cross2D(b - a, c - a)};
            // 侧墙/端墙的局部顶缘高度，而不是整块三角形的最高点；坡脚的低侧缘才踩得上去。
            const float localTop{LocalVerticalTop(InA, InB, InC, p, area)};
            if ((localTop <= (InFeet + InConfig.StepHeightMeters)) ||
                (std::min({InA.y, InB.y, InC.y}) >= (InFeet + InConfig.HeightMeters)))
            {
                return false;
            }
            const bool inside{((Cross2D(b - a, p - a) >= 0.0F) && (Cross2D(c - b, p - b) >= 0.0F) &&
                               (Cross2D(a - c, p - c) >= 0.0F)) ||
                              ((Cross2D(b - a, p - a) <= 0.0F) && (Cross2D(c - b, p - b) <= 0.0F) &&
                               (Cross2D(a - c, p - c) <= 0.0F))};
            const bool degenerate{std::fabs(area) < 1.0e-7F};

            float bestDistanceSquared{std::numeric_limits<float>::max()};
            glm::vec2 closest{};
            const auto considerEdge = [&](const glm::vec2& InStart, const glm::vec2& InEnd)
            {
                const glm::vec2 candidate{ClosestOnSegment(p, InStart, InEnd)};
                const glm::vec2 delta{p - candidate};
                const float distanceSquared{glm::dot(delta, delta)};
                if (distanceSquared < bestDistanceSquared)
                {
                    bestDistanceSquared = distanceSquared;
                    closest = candidate;
                }
            };
            considerEdge(a, b);
            considerEdge(b, c);
            considerEdge(c, a);
            if (!(bestDistanceSquared < std::numeric_limits<float>::max()))
            {
                return false;
            }

            const float distance{std::sqrt(bestDistanceSquared)};
            const bool penetrating{(inside && !degenerate) || (distance < radius)};
            if (!penetrating)
            {
                return false;
            }

            const float depth{inside ? (radius + distance) : (radius - distance)};
            float normalX{unitNormal.x};
            float normalZ{unitNormal.z};
            const float horizontalLength{std::sqrt((normalX * normalX) + (normalZ * normalZ))};
            if (horizontalLength > 1.0e-6F)
            {
                normalX /= horizontalLength;
                normalZ /= horizontalLength;
            }
            else
            {
                const glm::vec2 away{p - closest};
                const float awayLength{glm::length(away)};
                if (!(awayLength > 1.0e-6F))
                {
                    return false;
                }
                normalX = away.x / awayLength;
                normalZ = away.y / awayLength;
            }

            InOutState.Position.x += normalX * depth;
            InOutState.Position.z += normalZ * depth;
            const float normalVelocity{(InOutState.Velocity.x * normalX) + (InOutState.Velocity.z * normalZ)};
            if (normalVelocity < 0.0F)
            {
                InOutState.Velocity.x -= normalX * normalVelocity;
                InOutState.Velocity.z -= normalZ * normalVelocity;
            }
            return true;
        }
    }  // namespace

    bool ResolveHorizontalCollisions(LabMoveState& InOutState,
                                     const Scene::SceneCollision& InCollision,
                                     const LabMoveConfig& InConfig) noexcept
    {
        const float feet{InOutState.Position.y};
        const float radius{InConfig.RadiusMeters};
        bool collided{false};
        for (int pass{0}; pass < 4; ++pass)
        {
            bool hit{false};
            InCollision.ForEachBox(
                [&](const Math::Vec3& InMin, const Math::Vec3& InMax, Scene::SurfaceMaterial)
                {
                    if (InMax.y <= feet + InConfig.StepHeightMeters)
                    {
                        return;
                    }
                    if (InMin.y >= feet + InConfig.HeightMeters)
                    {
                        return;
                    }

                    const float closestX{std::clamp(InOutState.Position.x, InMin.x, InMax.x)};
                    const float closestZ{std::clamp(InOutState.Position.z, InMin.z, InMax.z)};
                    float normalX{InOutState.Position.x - closestX};
                    float normalZ{InOutState.Position.z - closestZ};
                    const float distanceSquared{(normalX * normalX) + (normalZ * normalZ)};
                    if (distanceSquared >= (radius * radius))
                    {
                        return;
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
                        const float toMinX{InOutState.Position.x - InMin.x};
                        const float toMaxX{InMax.x - InOutState.Position.x};
                        const float toMinZ{InOutState.Position.z - InMin.z};
                        const float toMaxZ{InMax.z - InOutState.Position.z};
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

                    InOutState.Position.x += normalX * depth;
                    InOutState.Position.z += normalZ * depth;
                    const float normalVelocity{(InOutState.Velocity.x * normalX) + (InOutState.Velocity.z * normalZ)};
                    if (normalVelocity < 0.0F)
                    {
                        InOutState.Velocity.x -= normalX * normalVelocity;
                        InOutState.Velocity.z -= normalZ * normalVelocity;
                    }
                    hit = true;
                });
            InCollision.ForEachTriangle(
                [&](const Math::Vec3& InA, const Math::Vec3& InB, const Math::Vec3& InC, Scene::SurfaceMaterial)
                {
                    if (PushOutOfTriangleWall(InOutState, InA, InB, InC, feet, InConfig))
                    {
                        hit = true;
                    }
                });
            if (!hit)
            {
                break;
            }
            collided = true;
        }
        return collided;
    }

    /** @return 相机视线（水平）偏航。 */
    [[nodiscard]] float ViewYawOf(const Scene::Camera& InCamera) noexcept
    {
        const Math::Vec3 view{InCamera.GetForwardDirection()};
        return std::atan2(view.x, view.z);
    }

    [[nodiscard]] float EvaluateMovingTurnRate(const LabMoveConfig& InConfig, float InErrorRad) noexcept
    {
        const float magnitude{std::fabs(InErrorRad)};
        if (magnitude <= InConfig.FastTurnStartRad)
        {
            return InConfig.MovingTurnRateRadPerSec;
        }
        if (magnitude >= InConfig.FastTurnFullRad)
        {
            return InConfig.FastMovingTurnRateRadPerSec;
        }
        const float span{InConfig.FastTurnFullRad - InConfig.FastTurnStartRad};
        const float t{(magnitude - InConfig.FastTurnStartRad) / std::max(span, 1.0e-4F)};
        const float smooth{t * t * (3.0F - (2.0F * t))};
        return InConfig.MovingTurnRateRadPerSec +
               ((InConfig.FastMovingTurnRateRadPerSec - InConfig.MovingTurnRateRadPerSec) * smooth);
    }

    float EvaluateRunTurnRate(const LabMoveConfig& InConfig, float InSpeedMps) noexcept
    {
        const float radiusRate{InSpeedMps / std::max(InConfig.RunTurnRadiusMeters, 0.05F)};
        return std::clamp(radiusRate, InConfig.SprintTurnRateRadPerSec, InConfig.RunMaxTurnRateRadPerSec);
    }

    float LegTurnRateLimit(const LabMoveConfig& InConfig, float InSpeedMps, bool InCameraTurn) noexcept
    {
        // 相机转向：速度不变，身体/控制帧按固定转速快速拧向视角（Lean 前导），
        // 速度方向交给接触冲量按支撑相追。Jog 的接触预算（0.64 rad/s @5.5）会把
        // 转弯半径拉到 8.6 m，观感上就是“绕大圈”。
        if (InCameraTurn)
        {
            return InConfig.RunCameraTurnRateRadPerSec;
        }
        // 键位换向 / 非相机转向：与 8 向方向层共用接触预算（TurnDirectionTractionMps2
        // / v）与最小转弯半径 v/r_min。低速支撑相长，身体每转 1 rad/s 鞋底就按
        // “脚到髋的横向偏移 × ω”扫过地面；r_min 让走圈不退化成原地打转。
        const float tractionRate{InConfig.TurnDirectionTractionMps2 / std::max(InSpeedMps, 0.60F)};
        const float radiusRate{InSpeedMps / std::max(InConfig.MinTurnRadiusMeters, 0.10F)};
        return std::min(tractionRate, radiusRate);
    }

    void UpdateControlYaw(LabMoveState& InOutState,
                          const Scene::Camera& InCamera,
                          float InDeltaSeconds,
                          const LabMoveConfig& InConfig,
                          bool InMoving) noexcept
    {
        const float deltaSeconds{std::max(InDeltaSeconds, 1.0e-5F)};
        InOutState.ControlYawRate = 0.0F;
        if (InConfig.FixedControlYawSet)
        {
            InOutState.ControlYaw = InConfig.FixedControlYaw;
            InOutState.ControlValid = true;
            return;
        }
        const float viewYaw{ViewYawOf(InCamera)};
        if (!InOutState.ControlValid)
        {
            InOutState.ControlYaw = InOutState.Yaw;
            InOutState.LastViewYaw = viewYaw;
            InOutState.ControlValid = true;
        }
        const float viewDelta{std::remainder(viewYaw - InOutState.LastViewYaw, 6.2831853F)};
        InOutState.LastViewYaw = viewYaw;
        InOutState.ViewYaw = viewYaw;
        InOutState.ViewYawRate = viewDelta / deltaSeconds;
        if (!InMoving)
        {
            InOutState.ControlFreezeTimer = 0.0F;
        }
        else if (InConfig.FreezeControlWhileCameraSpins &&
                 (std::fabs(viewDelta) > (InConfig.ControlFreezeRateRadPerSec * deltaSeconds)))
        {
            InOutState.ControlFreezeTimer = 0.15F;
        }
        InOutState.ControlFreezeTimer = std::max(0.0F, InOutState.ControlFreezeTimer - deltaSeconds);
        if (InOutState.ControlFreezeTimer > 0.0F)
        {
            return;
        }
        const float error{std::remainder(viewYaw - InOutState.ControlYaw, 6.2831853F)};
        const float speed{std::sqrt((InOutState.Velocity.x * InOutState.Velocity.x) +
                                    (InOutState.Velocity.z * InOutState.Velocity.z))};
        float movingRate{InOutState.Sprint.Active() ? EvaluateRunTurnRate(InConfig, speed)
                                                    : EvaluateMovingTurnRate(InConfig, error)};
        if (InConfig.LimitControlTurnByLegs && InMoving)
        {
            // 相机转向（仅奔跑）用固定快档：速度不减，身体/控制帧快速对准视角，
            // 由 Lean 前导 + 支撑脚 pivot 承担；键位换向仍按接触预算与最小半径。
            const bool cameraTurn{InOutState.Sprint.Active() &&
                                  ((std::fabs(InOutState.ViewYawRate) > 0.40F) ||
                                   (std::fabs(std::remainder(viewYaw - InOutState.Yaw, 6.2831853F)) > 0.20F))};
            movingRate = std::min(movingRate, LegTurnRateLimit(InConfig, speed, cameraTurn));
        }
        const float rate{InMoving ? movingRate : 8.0F};
        const float previousControlYaw{InOutState.ControlYaw};
        InOutState.ControlYaw = ApproachAngle(InOutState.ControlYaw, viewYaw, rate * deltaSeconds);
        InOutState.ControlYawRate =
            std::remainder(InOutState.ControlYaw - previousControlYaw, 6.2831853F) / deltaSeconds;
    }

    void StickToGround(LabMoveState& InOutState,
                       const Scene::SceneCollision& InCollision,
                       const LabMoveConfig& InConfig,
                       const Math::Vec3& InPreviousPosition,
                       float InDeltaSeconds) noexcept
    {
        const Scene::SurfaceHit ground{InCollision.RaycastDown(
            Math::Vec3{InOutState.Position.x, InOutState.Position.y + 1.0F, InOutState.Position.z}, 3.0F)};
        if (!ground.HasHit)
        {
            return;
        }
        if (ground.Point.y > (InOutState.Position.y + InConfig.StepHeightMeters))
        {
            // 中心已经进入抬升面（坡体侧面/台沿）：退回水平位移，避免直接穿进坡体。
            InOutState.Position.x = InPreviousPosition.x;
            InOutState.Position.z = InPreviousPosition.z;
            return;
        }

        // 陡坡：坡面法线的水平分量指向下坡。只消掉“往上坡走”的分量，角色停在坡脚；
        // 侧向沿坡缘移动不受影响。这里不能按“本 tick 抬升是否超过某个阈值”判断：
        // 被挡住后速度每 tick 从 0 重新加速，低速时单 tick 抬升低于阈值，逐 tick 地
        // 从门限下渗过去（实测 5 s 内沿 50° 坡爬了 0.5 m）。判据必须只看坡面与运动方向。
        const float horizontalSquared{(ground.Normal.x * ground.Normal.x) + (ground.Normal.z * ground.Normal.z)};
        const bool supportNear{ground.Point.y >= (InOutState.Position.y - 0.10F)};
        if (supportNear && (ground.Normal.y < InConfig.MaxWalkableSlopeCos) && (horizontalSquared > 1.0e-6F))
        {
            const float inverseHorizontal{1.0F / std::sqrt(horizontalSquared)};
            const Math::Vec3 downhill{ground.Normal.x * inverseHorizontal, 0.0F, ground.Normal.z * inverseHorizontal};
            const float uphillStep{((InOutState.Position.x - InPreviousPosition.x) * downhill.x) +
                                   ((InOutState.Position.z - InPreviousPosition.z) * downhill.z)};
            if (uphillStep < 0.0F)
            {
                InOutState.Position.x -= downhill.x * uphillStep;
                InOutState.Position.z -= downhill.z * uphillStep;
            }
            const float uphillSpeed{(InOutState.Velocity.x * downhill.x) + (InOutState.Velocity.z * downhill.z)};
            if (uphillSpeed < 0.0F)
            {
                InOutState.Velocity.x -= downhill.x * uphillSpeed;
                InOutState.Velocity.z -= downhill.z * uphillSpeed;
            }
        }

        // 前缘探针：中心还在地面时，胶囊前半已经会插进陡坡。按半径提前截断，移动壳与
        // 预测器用同一条规则；可行走坡不触发。只处理“前缘地面高于脚底”的上坡情形。
        const Math::Vec3 stepDelta{
            InOutState.Position.x - InPreviousPosition.x, 0.0F, InOutState.Position.z - InPreviousPosition.z};
        const float stepLength{glm::length(stepDelta)};
        if (stepLength > 1.0e-6F)
        {
            const Math::Vec3 forward{stepDelta / stepLength};
            const Math::Vec3 aheadPosition{InOutState.Position.x + (forward.x * InConfig.RadiusMeters),
                                           InOutState.Position.y,
                                           InOutState.Position.z + (forward.z * InConfig.RadiusMeters)};
            const Scene::SurfaceHit ahead{
                InCollision.RaycastDown(Math::Vec3{aheadPosition.x, aheadPosition.y + 1.0F, aheadPosition.z}, 3.0F)};
            if (ahead.HasHit && (ahead.Kind == Scene::SurfaceHitKind::Triangle) &&
                (ahead.Point.y > (InOutState.Position.y + InConfig.StepHeightMeters)))
            {
                // 坡体侧面：前缘顶面高于台阶高，即使法线朝上也不能从侧面跨上去。
                InOutState.Position.x = InPreviousPosition.x;
                InOutState.Position.z = InPreviousPosition.z;
                const float intoSlope{(InOutState.Velocity.x * forward.x) + (InOutState.Velocity.z * forward.z)};
                if (intoSlope > 0.0F)
                {
                    InOutState.Velocity.x -= forward.x * intoSlope;
                    InOutState.Velocity.z -= forward.z * intoSlope;
                }
                return;
            }
            if (ahead.HasHit && (ahead.Normal.y < InConfig.MaxWalkableSlopeCos) &&
                (ahead.Point.y > (InOutState.Position.y + 0.02F)))
            {
                const float aheadHorizontalSquared{(ahead.Normal.x * ahead.Normal.x) +
                                                   (ahead.Normal.z * ahead.Normal.z)};
                if (aheadHorizontalSquared > 1.0e-6F)
                {
                    const float inverseHorizontal{1.0F / std::sqrt(aheadHorizontalSquared)};
                    const Math::Vec3 downhill{
                        ahead.Normal.x * inverseHorizontal, 0.0F, ahead.Normal.z * inverseHorizontal};
                    const float uphillStep{((InOutState.Position.x - InPreviousPosition.x) * downhill.x) +
                                           ((InOutState.Position.z - InPreviousPosition.z) * downhill.z)};
                    if (uphillStep < 0.0F)
                    {
                        InOutState.Position.x -= downhill.x * uphillStep;
                        InOutState.Position.z -= downhill.z * uphillStep;
                    }
                }
                const float intoSlope{(InOutState.Velocity.x * forward.x) + (InOutState.Velocity.z * forward.z)};
                if (intoSlope > 0.0F)
                {
                    InOutState.Velocity.x -= forward.x * intoSlope;
                    InOutState.Velocity.z -= forward.z * intoSlope;
                }
            }
        }

        const float dropLimit{InConfig.MaxFallSpeedMps * InDeltaSeconds};
        InOutState.Position.y = (ground.Point.y >= (InOutState.Position.y - dropLimit))
                                    ? ground.Point.y
                                    : (InOutState.Position.y - dropLimit);
    }

    void UpdateMovementBlocked(LabMoveState& InOutState,
                               bool InWantsMove,
                               bool InCollisionBlocked,
                               float InExpectedMeters,
                               float InActualMeters,
                               float InDeltaSeconds) noexcept
    {
        const bool wasBlocked{InOutState.Blocked};
        const float deltaSeconds{std::max(0.0F, InDeltaSeconds)};
        if (!InCollisionBlocked)
        {
            // 沿 wish 的位移投影在平地换向/转弯时也会短暂接近 0；没有真实碰撞
            // 就不能累计 Blocked（实际录制里 course 平地也出现过 flagged=0x40）。
            InOutState.BlockedSeconds = 0.0F;
            InOutState.Blocked = false;
            InOutState.BlockStarted = false;
            InOutState.BlockReleased = wasBlocked;
            return;
        }
        if (InOutState.BrakeHoldSeconds > 0.0F)
        {
            // 制动段身体按 14 m/s² 减速，沿 wish 的进度本来就会掉到 0；这不是撞墙。
            // 制动期间必须继续播当前 Walk/Jog，不能 forceIdleQuery。
            InOutState.BlockedSeconds = 0.0F;
            InOutState.Blocked = false;
            InOutState.BlockStarted = false;
            InOutState.BlockReleased = wasBlocked;
            return;
        }
        if (InOutState.BlockGraceSeconds > 0.0F)
        {
            // 身体还在转过去时沿新 wish 的进度天然很低，不能算撞墙；只要速度方向
            // 与意图方向仍明显不一致，就把宽限续到下一帧。对齐后才开始计时。
            const Math::Vec3 velocity{InOutState.Velocity.x, 0.0F, InOutState.Velocity.z};
            const Math::Vec3 desired{InOutState.DesiredVelocity.x, 0.0F, InOutState.DesiredVelocity.z};
            const float speed{glm::length(velocity)};
            const float desiredSpeed{glm::length(desired)};
            if ((speed > 0.30F) && (desiredSpeed > 0.10F) &&
                (glm::dot(velocity, desired) < (0.90F * speed * desiredSpeed)))
            {
                InOutState.BlockGraceSeconds = std::max(InOutState.BlockGraceSeconds, 2.0F * deltaSeconds);
            }
            InOutState.BlockGraceSeconds = std::max(0.0F, InOutState.BlockGraceSeconds - deltaSeconds);
            InOutState.BlockedSeconds = 0.0F;
            InOutState.Blocked = false;
            InOutState.BlockStarted = false;
            InOutState.BlockReleased = wasBlocked;
            return;
        }
        const float expected{std::max(0.0F, InExpectedMeters)};
        const float actual{std::max(0.0F, InActualMeters)};
        const float desiredSpeed{
            glm::length(Math::Vec3{InOutState.DesiredVelocity.x, 0.0F, InOutState.DesiredVelocity.z})};
        // 既有“本 tick 确实在动”的门槛，也接受“目标速度已经起来但碰撞把速度清零”：
        // DesiredVelocity 是输入意图，GaitTarget 是同一目标在步幅包络里的值。两者都看，
        // 顶墙时速度被清零、请求速度变小，Blocked 仍不会被误判成“玩家已经松手”。
        const bool movingIntent{InWantsMove && ((expected > (0.15F * deltaSeconds)) || (desiredSpeed > 0.25F) ||
                                                (InOutState.GaitTarget > 0.25F))};
        if (!movingIntent)
        {
            InOutState.BlockedSeconds = 0.0F;
            InOutState.Blocked = false;
        }
        else
        {
            const float ratio{(expected > 1.0e-6F) ? (actual / expected) : 1.0F};
            if (ratio < 0.25F)
            {
                InOutState.BlockedSeconds = std::min(1.0F, InOutState.BlockedSeconds + deltaSeconds);
            }
            else if (ratio > 0.60F)
            {
                InOutState.BlockedSeconds = std::max(0.0F, InOutState.BlockedSeconds - (2.0F * deltaSeconds));
            }
            InOutState.Blocked = InOutState.BlockedSeconds >= 0.10F;
        }
        InOutState.BlockStarted = InOutState.Blocked && !wasBlocked;
        InOutState.BlockReleased = !InOutState.Blocked && wasBlocked;
    }

    namespace
    {
        /** 一次输入采样折出的移动请求；两条位移权威共用。 */
        struct LabMoveRequest
        {
            /** 经转向限速与冲刺斜坡后的期望速度（Demo 系，水平）。 */
            Math::Vec3 DesiredVelocity{};
            bool WantsMove{false};
        };

        /** @return 朝目标线性移动最多 @p InMaxDelta 的标量。 */
        [[nodiscard]] float MoveTowardsValue(float InCurrent, float InTarget, float InMaxDelta) noexcept
        {
            const float delta{InTarget - InCurrent};
            if (std::fabs(delta) <= InMaxDelta)
            {
                return InTarget;
            }
            return InCurrent + std::copysign(InMaxDelta, delta);
        }

        /**
         * @brief 按输入方向在八向片段速度表里插值，得到该动作自己的目标速度。
         *
         * 局部角 0 = 前、+90° = 左；相邻两段线性插值。表项 ≤ 0（片段缺失/未测速）
         * 回退到 @p InFallback。侧移步幅比正向短，硬编码一个 1.1 m/s 会让侧移脚滑。
         */
        [[nodiscard]] float DirectionalSpeed(const std::array<float, 8>& InSpeeds,
                                             const Math::Vec3& InWish,
                                             float InYaw,
                                             float InFallback) noexcept
        {
            const float lengthSquared{(InWish.x * InWish.x) + (InWish.z * InWish.z)};
            if (!(lengthSquared > 1.0e-8F))
            {
                return InFallback;
            }
            const float yawCosine{std::cos(InYaw)};
            const float yawSine{std::sin(InYaw)};
            const float localX{(yawCosine * InWish.x) - (yawSine * InWish.z)};
            const float localZ{(yawSine * InWish.x) + (yawCosine * InWish.z)};
            constexpr float StepRadians{0.7853981633974483F};
            float angle{std::atan2(localX, localZ)};
            if (angle < 0.0F)
            {
                angle += 6.283185307179586F;
            }
            const float units{angle / StepRadians};
            const std::size_t lower{static_cast<std::size_t>(units) % InSpeeds.size()};
            const std::size_t upper{(lower + 1U) % InSpeeds.size()};
            const float weight{units - std::floor(units)};
            const float lowerSpeed{(InSpeeds[lower] > 0.0F) ? InSpeeds[lower] : InFallback};
            const float upperSpeed{(InSpeeds[upper] > 0.0F) ? InSpeeds[upper] : InFallback};
            return lowerSpeed + ((upperSpeed - lowerSpeed) * weight);
        }

        /**
         * @brief 把键盘的数字方向去抖成干净局部方向（控制帧：x = 右，y = 前）。
         *
         * 只有在**松键**引起方向变化时才需要等待稳定：WA→S 常先松开 A（原始方向短暂
         * 变成 W），或全松开一帧再按 S。不足 c InputSettleSeconds 的中间方向不进入
         * 移动/动画；直接按下新方向（A→D、W→S）立即采纳，不会丢失有效操作。全松后
         * 继续沿用上一条方向 c InputReleaseGraceSeconds，避免松开按键的过渡帧把
         * Walk 打断成 Idle。
         *
         * @param InRawDir 本 tick 的原始局部单位方向（无按键时为零）。
         * @param InRawActive 本 tick 是否有方向键/摇杆输入。
         * @param InPressedKey 本 tick 是否有方向键按下沿。
         * @param InReleasedKey 本 tick 是否有方向键松开沿。
         * @return 本 tick 应使用的干净局部方向。
         */
        [[nodiscard]] glm::vec2 FilterKeyboardInput(LabMoveState& InOutState,
                                                    const LabMoveConfig& InConfig,
                                                    float InDeltaSeconds,
                                                    const glm::vec2& InRawDir,
                                                    bool InRawActive,
                                                    bool InPressedKey,
                                                    bool InReleasedKey) noexcept
        {
            if (!InRawActive)
            {
                InOutState.PendingSeconds = 0.0F;
                if (!InOutState.CleanInputValid)
                {
                    return glm::vec2{0.0F, 0.0F};
                }
                InOutState.InputReleaseSeconds += InDeltaSeconds;
                if (InOutState.InputReleaseSeconds >= InConfig.InputReleaseGraceSeconds)
                {
                    InOutState.CleanInputValid = false;
                    InOutState.CleanInput = glm::vec2{0.0F, 0.0F};
                }
                return InOutState.CleanInput;
            }

            InOutState.InputReleaseSeconds = 0.0F;
            if (!InOutState.CleanInputValid)
            {
                InOutState.CleanInput = InRawDir;
                InOutState.CleanInputValid = true;
                InOutState.PendingSeconds = 0.0F;
                return InOutState.CleanInput;
            }
            if (glm::dot(InRawDir, InOutState.CleanInput) > 0.999F)
            {
                // 同一方向：直接确认（转视角时局部方向本来就不变）。
                InOutState.CleanInput = InRawDir;
                InOutState.PendingSeconds = 0.0F;
                return InOutState.CleanInput;
            }
            if (InPressedKey)
            {
                // 纯按下换向：这是玩家的明确操作（A→D、WA→S 直接按 S），立即采纳。
                InOutState.CleanInput = InRawDir;
                InOutState.CleanInputValid = true;
                InOutState.PendingSeconds = 0.0F;
                return InOutState.CleanInput;
            }

            // 松键引起的过渡方向：先压住，稳定 c InputSettleSeconds 后才采纳。
            if (glm::dot(InRawDir, InOutState.PendingInput) > 0.999F)
            {
                InOutState.PendingSeconds += InDeltaSeconds;
            }
            else
            {
                InOutState.PendingInput = InRawDir;
                InOutState.PendingSeconds = 0.0F;
            }
            if (InReleasedKey)
            {
                // 松开沿这一 tick 的原始方向只是过渡态，不计入稳定时长。
                InOutState.PendingSeconds = 0.0F;
            }
            if (InOutState.PendingSeconds >= InConfig.InputSettleSeconds)
            {
                InOutState.CleanInput = InRawDir;
                InOutState.PendingSeconds = 0.0F;
            }
            return InOutState.CleanInput;
        }

        /**
         * @brief 采样输入并解出本 tick 的移动请求。
         *
         * 只写输入边沿状态、冲刺意图与 @c DesiredVelocity；不移动位置、不改速度。
         *
         * @param InKernelMode true 时走**接触驱动**：c LabMoveState::GaitSpeed 独立积分，
         *        期望速度 = 方向 × 步幅速度；false 时保留纯动画子集的输入积分/限速转向。
         */
        void ResolveSteeringIntent(LabMoveState& InOutState, const LabMoveConfig& InConfig, float InSpeedMps) noexcept;

        [[nodiscard]] LabMoveRequest ResolveLabMoveRequest(LabMoveState& InOutState,
                                                           const bool* InKeys,
                                                           float InDeltaSeconds,
                                                           const LabMoveConfig& InConfig,
                                                           float InSpeedScale,
                                                           bool InKernelMode,
                                                           std::uint64_t InTick) noexcept
        {
            // 融合档与 AnimLab 共用同一套请求（8 向 wish、速度转向、冲刺转向、加减速包络），
            // 内核只替换位移积分者。
            LabMoveRequest request{};
            const bool keyW{InKeys[SDL_SCANCODE_W]};
            const bool keyA{InKeys[SDL_SCANCODE_A]};
            const bool keyS{InKeys[SDL_SCANCODE_S]};
            const bool keyD{InKeys[SDL_SCANCODE_D]};
            const bool sprintHeld{InKeys[SDL_SCANCODE_LSHIFT] || InKeys[SDL_SCANCODE_RSHIFT]};
            if (keyW && !InOutState.PrevW)
            {
                InOutState.ForwardKey = 1;
            }
            if (keyS && !InOutState.PrevS)
            {
                InOutState.ForwardKey = -1;
            }
            if (keyA && !InOutState.PrevA)
            {
                InOutState.LateralKey = -1;
            }
            if (keyD && !InOutState.PrevD)
            {
                InOutState.LateralKey = 1;
            }
            if (!keyW && !keyS)
            {
                InOutState.ForwardKey = 0;
            }
            if (!keyA && !keyD)
            {
                InOutState.LateralKey = 0;
            }
            // 相反方向键同时按住时取最后按下的一侧，避免 W+D 按 A 的过渡帧变成纯 W
            // （WD→WA 会先经过 W），也避免 A/D、W/S 对按直接抵消成零。
            float forwardInput{(keyW && keyS) ? static_cast<float>(InOutState.ForwardKey)
                                              : ((keyW ? 1.0F : 0.0F) - (keyS ? 1.0F : 0.0F))};
            float rightInput{(keyA && keyD) ? static_cast<float>(InOutState.LateralKey)
                                            : ((keyD ? 1.0F : 0.0F) - (keyA ? 1.0F : 0.0F))};
            const bool pressedKey{(!InOutState.PrevW && keyW) || (!InOutState.PrevA && keyA) ||
                                  (!InOutState.PrevS && keyS) || (!InOutState.PrevD && keyD)};
            const bool releasedKey{(InOutState.PrevW && !keyW) || (InOutState.PrevA && !keyA) ||
                                   (InOutState.PrevS && !keyS) || (InOutState.PrevD && !keyD)};
            InOutState.PrevW = keyW;
            InOutState.PrevA = keyA;
            InOutState.PrevS = keyS;
            InOutState.PrevD = keyD;
            if (InOutState.AnalogValid)
            {
                // 游戏手柄左摇杆：x = 右，y = 前；幅度保留为模拟量速度。
                forwardInput = std::clamp(InOutState.AnalogInput.x, -1.0F, 1.0F);
                rightInput = std::clamp(InOutState.AnalogInput.y, -1.0F, 1.0F);
            }

            // 用控制帧而不是原始视角；相机可以继续自由绕角色转，但输入方向不会瞬变。
            const Math::Vec3 cameraForward{std::sin(InOutState.ControlYaw), 0.0F, std::cos(InOutState.ControlYaw)};
            const Math::Vec3 cameraRight{-std::cos(InOutState.ControlYaw), 0.0F, std::sin(InOutState.ControlYaw)};

            // 键盘数字输入的局部方向：去抖在控制帧做，转视角不会改变它，因此镜头
            // 跟随不会被当成噪声延迟；只有按键沿会进入去抖逻辑。
            const float rawAxisLength{std::sqrt((forwardInput * forwardInput) + (rightInput * rightInput))};
            // 局部方向约定：x = 右（rightInput），y = 前（forwardInput）；重建世界 wish 时
            // 顺序必须是 cameraForward * y + cameraRight * x。
            const glm::vec2 rawLocal{rawAxisLength > 1.0e-4F
                                         ? glm::vec2{rightInput / rawAxisLength, forwardInput / rawAxisLength}
                                         : glm::vec2{0.0F, 0.0F}};
            glm::vec2 cleanLocal{0.0F, 0.0F};
            bool wantsMove{false};
            Math::Vec3 wish{};
            if (InOutState.AnalogValid)
            {
                // 摇杆是连续量，直接跟随；同时把去抖状态对齐，切回键盘时不会用到旧方向。
                cleanLocal = rawLocal;
                InOutState.CleanInput = rawLocal;
                InOutState.CleanInputValid = rawAxisLength > 1.0e-4F;
                InOutState.PendingSeconds = 0.0F;
                InOutState.InputReleaseSeconds = 0.0F;
                wantsMove = InOutState.CleanInputValid;
                wish = (cameraForward * forwardInput) + (cameraRight * rightInput);
                if (glm::length(wish) > 1.0F)
                {
                    wish = Math::SafeNormalize(wish);
                }
            }
            else if (InKernelMode)
            {
                // WA→S 常先松 A（原始方向短暂变成 W）或全松一帧再按 S：松键引起的
                // 中间方向要等 40 ms 稳定才采纳；直接按下新方向（A→D、W→S）立即采纳。
                // 全松后保留 100 ms 的“土狼”方向，避免过渡帧把 Walk 打断成 Idle。
                cleanLocal = FilterKeyboardInput(
                    InOutState, InConfig, InDeltaSeconds, rawLocal, rawAxisLength > 1.0e-4F, pressedKey, releasedKey);
                wantsMove =
                    InOutState.CleanInputValid && ((std::fabs(cleanLocal.x) + std::fabs(cleanLocal.y)) > 1.0e-4F);
                wish = (cameraForward * cleanLocal.y) + (cameraRight * cleanLocal.x);
                if (glm::length(wish) > 1.0F)
                {
                    wish = Math::SafeNormalize(wish);
                }
            }
            else
            {
                // 纯动画子集是裸输入诊断路径：不去抖，保持原先逐 tick 的键盘响应，
                // 便于复现动画问题；融合档（实际 Demo）才走输入缓冲。
                cleanLocal = rawLocal;
                InOutState.CleanInput = rawLocal;
                InOutState.CleanInputValid = rawAxisLength > 1.0e-4F;
                InOutState.PendingSeconds = 0.0F;
                InOutState.InputReleaseSeconds = 0.0F;
                wantsMove = rawAxisLength > 1.0e-4F;
                wish = (cameraForward * forwardInput) + (cameraRight * rightInput);
                if (glm::length(wish) > 1.0F)
                {
                    wish = Math::SafeNormalize(wish);
                }
            }

            // 输入归并交给内核（规范 §11.1 的 L4）：径向死区、模长归一与量化一次完成。
            // 去抖与相机参照系变换是宿主职责（§11.5），已经在上面的 cleanLocal 里完成；
            // 摇杆保留模拟量幅度（死区配置为 0），键盘是单位向量。
            Locomotion::RawInputSample sample{};
            sample.MoveX = static_cast<double>(InOutState.AnalogValid ? rightInput : cleanLocal.x);
            sample.MoveY = static_cast<double>(InOutState.AnalogValid ? forwardInput : cleanLocal.y);
            sample.Buttons = sprintHeld ? Locomotion::WithIntentButton(0U, Locomotion::IntentButton::Sprint) : 0U;
            const Locomotion::InputMergeResult merged{
                Locomotion::MergeInputSnapshot(&sample, 1U, InOutState.InputMerge)};
            InOutState.Input = merged.Snapshot;
            const float mergedX{static_cast<float>(Locomotion::SnapshotMoveX(merged.Snapshot))};
            const float mergedY{static_cast<float>(Locomotion::SnapshotMoveY(merged.Snapshot))};
            wantsMove = InOutState.CleanInputValid && ((std::fabs(mergedX) + std::fabs(mergedY)) > 1.0e-4F);
            wish = (cameraForward * mergedY) + (cameraRight * mergedX);
            // Q0.15/±127 量化会把对角方向的模长抬到 1.002；恢复“模长不超过 1”的旧口径。
            if (glm::length(wish) > 1.0F)
            {
                wish = Math::SafeNormalize(wish);
            }
            const float wishMagnitude{glm::length(wish)};
            const Math::Vec3 intentDirection{(wishMagnitude > 1.0e-6F) ? (wish / wishMagnitude)
                                                                       : Math::Vec3{0.0F, 0.0F, 0.0F}};

            InOutState.HasMoveInput = wantsMove;
            // 内核意图（规范 §11 L2）：方向是内核系单位向量（X/Y 水平、Z 上），
            // 幅度折算进 DesiredSpeedMps；不携带速度权威。
            InOutState.Intent = LabIntent{};
            InOutState.Intent.Motion.DesiredDirX = static_cast<double>(intentDirection.x);
            InOutState.Intent.Motion.DesiredDirY = static_cast<double>(intentDirection.z);
            InOutState.Intent.Motion.TimestampTicks = InTick;
            InOutState.Intent.Motion.Buttons = sample.Buttons;
            InOutState.Intent.WantsMove = wantsMove;
            const float currentSpeed{glm::length(Math::Vec3{InOutState.Velocity.x, 0.0F, InOutState.Velocity.z})};

            // ===== 移动键换向（前向家族内的转向）=====
            // W↔WA↔WD、S↔SA↔SD 是“在同一前进/后退方向上转个角度”，不是反向：
            // 正常奔跑不会停下来再换方向，应该带着速度逐步转过去。判据只看新旧
            // wish 在身体前后轴上的分量：同号且都够大 = 同一家族内的转向。
            const Math::Vec3 forwardDirection{std::sin(InOutState.Yaw), 0.0F, std::cos(InOutState.Yaw)};
            const float wishLength{glm::length(wish)};
            const Math::Vec3 unitWish{(wishLength > 1.0e-4F) ? (wish / wishLength) : Math::Vec3{0.0F, 0.0F, 0.0F}};
            const float currentForward{(wishLength > 1.0e-4F) ? glm::dot(unitWish, forwardDirection) : 0.0F};
            const float previousForward{
                InOutState.PreviousWishValid ? glm::dot(InOutState.PreviousWish, forwardDirection) : 0.0F};
            const float previousWishDot{InOutState.PreviousWishValid ? glm::dot(unitWish, InOutState.PreviousWish)
                                                                     : 1.0F};
            const bool familyTurn{InOutState.PreviousWishValid && wantsMove && (std::fabs(currentForward) > 0.30F) &&
                                  (std::fabs(previousForward) > 0.30F) &&
                                  ((currentForward * previousForward) > 0.09F) && (previousWishDot < 0.995F)};
            /**
             * @brief 真正的“掉头”（新旧 wish 夹角 >150°）。
             *
             * 90°–135° 的换向（W→A、WA→D）是切向变向：保留奔跑姿态、只压一小段制动，
             * 不能当成急停。只有 W↔S、A↔D 这类接近 180° 的输入才需要把旧动量吃干净、
             * 并临时切 Walk 制动步态（Jog 的支撑相只占 12–14%，腾空段没有接触点）。
             */
            const bool hardReverse{InOutState.PreviousWishValid && (previousWishDot < -0.87F)};
            // 本次保持段是否属于“掉头”：触发时写入，保持段期间沿用（wish 每 tick
            // 都会被覆盖成新方向，不能靠 per-tick dot 判断）。

            // 相机转向不刹车：速度保持 authored，转向由 Lean 前导 + 支撑脚 pivot
            // 表达。入弯降速会把转弯半径压小，但也会让奔跑的步幅/播放率失去一致性；
            // 需要"先刹后转"的场合（掉头、急停）走反向输入那条制动路径。
            InOutState.TurnSpeedLimitMps = 0.0F;
            if (InOutState.TurnSpeedLimitMps > 0.0F)
            {
                InOutState.TurnBrakeSeconds = 0.25F;
            }
            else
            {
                InOutState.TurnBrakeSeconds = std::max(0.0F, InOutState.TurnBrakeSeconds - InDeltaSeconds);
            }

            // 反向输入的急停：新 wish 与上一 tick 的 wish 反向（>90°）且还在动，就先刹车
            // 一段时间，期间请求速度为 0。否则新方向的推进会在同一 tick 与旧动量对消，
            // 制动“后摇”被发力反冲掉，手感粘滞。
            InOutState.BrakeHoldSeconds = std::max(0.0F, InOutState.BrakeHoldSeconds - InDeltaSeconds);
            // 保持段按**动量**续期：固定的 0.30 s 只够把 2 m/s 的步行速度刹住；奔跑
            // 5.5 m/s 的保持段一结束，身体通常还有 4 m/s，而 reverse 的新方向推进
            // 与旧动量对消、Jog 的腾空相又没有接触点，剩下的动量只能靠惯性滑出去
            // （实测 3.5 m 后才停）。旧动量还没吃掉时逐 tick 续期，直到速度进入
            // 步行档或身体已经转向新方向。
            if (InKernelMode && wantsMove && (InOutState.BrakeHoldSeconds <= 0.0F) && InOutState.BrakeHoldReverse)
            {
                // 只给**掉头**续期：切向变向（含 WA→D 的 135°）保持 0.30 s 短急停，
                // 不能续到速度掉进 Walk 档——那是“直接切 Jog 新方向”的损失。
                const Math::Vec3 velocity{InOutState.Velocity.x, 0.0F, InOutState.Velocity.z};
                if ((currentSpeed > 1.50F) && (glm::dot(velocity, unitWish) < 0.0F))
                {
                    InOutState.BrakeHoldSeconds = 0.05F;
                }
            }
            if (wantsMove && (wishLength > 1.0e-4F))
            {
                const bool reversing{InOutState.PreviousWishValid && (previousWishDot < InConfig.ReverseBrakeCosine)};
                if ((InConfig.ReverseBrakeSeconds > 0.0F) && reversing)
                {
                    InOutState.BrakeHoldReverse = (previousWishDot < -0.87F);
                    // 每次反向都**重置**保持段，而不是只在空闲时触发：快速 A/D、W/S 来回切
                    // 向时，旧逻辑会在两次 0.10 s 保持之间漏出 1–2 帧推进，身体被推着蠕动。
                    // 现在只要换向就重新计时，腿来不及进入支撑相，动量由制动段吃掉。
                    InOutState.BrakeHoldSeconds =
                        InOutState.Sprint.Active() ? InConfig.SprintBrakeSeconds : InConfig.ReverseBrakeSeconds;
                }
                else if (InKernelMode && InOutState.Sprint.Active() && InOutState.PreviousWishValid &&
                         (previousWishDot < InConfig.SprintTurnBrakeCosine) && !familyTurn &&
                         (InConfig.SprintTurnBrakeSeconds > 0.0F))
                {
                    // 只有“跨家族”的大角度切向（例如 W→A 这种从正向到纯侧移）才需要
                    // 短急停；W↔WA↔WD、S↔SA↔SD 的同家族转向走上面的入弯限速，
                    // 带速度逐步转过去，不再把请求清零。切向变向不算掉头：保留
                    // Jog 姿态，只有 0.30 s 的短制动。
                    InOutState.BrakeHoldSeconds =
                        std::max(InOutState.BrakeHoldSeconds, InConfig.SprintTurnBrakeSeconds);
                    InOutState.BrakeHoldReverse = false;
                    // 切向急停也走**腿部制动**：制动段播 Walk（支撑相占空比 55–70%，
                    // 贴地接触足够把半吨的旧动量吃掉），同时方向层已经直切到新方向
                    // （Shift+D 的腿部发力从第一帧就在）。继续播 Jog 只有 ~14% 支撑
                    // 占空比，制动窗口里几乎不产生接触冲量，脚被横拖（wa_to_d 滑移 5.97）。
                    InOutState.Sprint.BrakeWalk = true;
                }
                if (InOutState.PreviousWishValid && (previousWishDot < 0.50F))
                {
                    // >60° 换向：沿新 wish 的位移投影会短暂接近 0，不能当成撞墙。
                    InOutState.BlockGraceSeconds = std::max(InOutState.BlockGraceSeconds, 0.25F);
                }
                InOutState.PreviousWish = unitWish;
                InOutState.PreviousWishValid = true;
            }
            const bool braking{InOutState.BrakeHoldSeconds > 0.0F};
            InOutState.Intent.Braking = braking;
            // 制动结束后的 0.30 s 释放窗口：侧移门控用它覆盖“刚刹停、正在反向
            // 起跑”的过渡段（此时速度已接近目标，速度判据不触发）。
            if (braking)
            {
                InOutState.BrakeReleaseSeconds = 0.30F;
            }
            else
            {
                InOutState.BrakeReleaseSeconds = std::max(0.0F, InOutState.BrakeReleaseSeconds - InDeltaSeconds);
            }
            InOutState.WindupHold = false;
            // 输入沿只决定“进入/退出哪个冲刺阶段”；Enter→Loop / Exit→None 由动画播放
            // 进度在 AdvanceSprintPhaseFromAnimation() 中推进，避免阶段时长与 10 Hz 搜索、
            // 距离匹配播放率脱节。
            // 急停期间视为松开移动输入：冲刺状态机退出，避免边刹车边保持 Run 片段。
            // 制动段保留已激活的冲刺状态：Run/Jog 片段与身体速度一起衰减，腿才会
            // 按真实速度继续迈步刹车；若在这里直接退出冲刺，片段切回 Walk、播放率
            // 按 1.07 的 auth 速度被钳住，2.8 m/s 的身体会在慢动作里滑行。
            if (InOutState.Sprint.Active() && sprintHeld && wantsMove)
            {
                InOutState.Sprint.RunBrakeSeconds = 0.0F;
            }
            else if (InOutState.Sprint.Active() && (!sprintHeld || !wantsMove) && (currentSpeed > 0.20F))
            {
                InOutState.Sprint.RunBrakeSeconds = 0.50F;
            }
            else
            {
                InOutState.Sprint.RunBrakeSeconds = std::max(0.0F, InOutState.Sprint.RunBrakeSeconds - InDeltaSeconds);
            }
            InOutState.Sprint.RunBraking = InOutState.Sprint.RunBrakeSeconds > 0.0F;
            if (currentSpeed < 0.20F)
            {
                InOutState.Sprint.RunBraking = false;
                InOutState.Sprint.RunBrakeSeconds = 0.0F;
            }
            // 前后反向（W↔S）与左右反向（A↔D）都先进入零请求急停保持段；差别只在
            // 查询速度：前后反向时查询当 tick 指向新 wish（动画提前掉头），左右反向
            // 维持零请求。这里先算出 foreAft，供请求/授权与步态切换共用。
            const bool foreAftBrake{braking && (std::fabs(currentForward) > 0.70F)};
            // 急停保持段临时播 Walk：Jog 的支撑相只占 12–14%，腾空段没有接触脚，
            // 纯 Jog 会带着 5.5 m/s 的动量滑出去 3.5 m。Walk 的支撑相占空比 55–70%，
            // 制动接触足够；保持段结束后冲刺状态机重新进 Jog Loop。
            if (InKernelMode && braking && InOutState.Sprint.Active() && hardReverse)
            {
                InOutState.Sprint.BrakeWalk = true;
            }
            UpdateSprintIntent(InOutState,
                               InConfig,
                               sprintHeld,
                               wantsMove && (!braking || InOutState.Sprint.Active()),
                               currentSpeed,
                               InDeltaSeconds);
            const LabSprintState& sprint{InOutState.Sprint};
            const bool sprintActive{sprint.Active()};

            // 每个动作的目标速度来自该方向片段的实测步幅；侧移不再借用正向的 1.1 m/s。
            const float walkSpeed{DirectionalSpeed(InConfig.WalkSpeeds, wish, InOutState.Yaw, InConfig.MaxSpeedMps)};
            const float sprintSpeed{DirectionalSpeed(
                InConfig.RunSpeeds, wish, InOutState.Yaw, std::max(InConfig.Sprint.LoopSpeedMps, walkSpeed))};
            float targetSpeed{walkSpeed};
            float rate{InConfig.AccelerationMps2};
            // Shift 已按下、Sprint 阶段可能要到本 tick 后面才建立；第一只脚接触
            // 恰好发生在这个边沿。这里提前把请求目标设为 sprintSpeed，否则第一次
            // 接触仍按 Walk 的 0.5 m/s 请求，接触力被压小、脚一落地就滑。
            // Walk 制动段（掉头/入弯）由 Walk 目标与制动通道接管：Shift 还按着也不能把
            // 目标速度写回 5.5，否则步态已经是 Walk、身体还在按奔跑目标推。
            const bool sprintRequested{!sprint.BrakeWalk && (sprintActive || (sprintHeld && wantsMove))};
            // 收油减速（目标速度低于身体速度）：Walk 按身体速度重定时，让支撑相
            // 鞋底行程等于身体位移。只覆盖奔跑档的减速（>1.3 m/s），正常步行收步
            // 仍走运行时默认的距离匹配；反向急停由 brakeGait 负责，不在这里重复。
            //
            // 必须只在**松开冲刺意图**时成立：W→WA/WD 的方向目标速度低于当前前跑速度
            // （斜向 authored 4.5 < 5.53），若按速度差判成减速，Jog 会被距离匹配重定时
            // 到 0.91×，等身体落到斜向目标后播放率又跳回 1×——表现就是换向瞬间
            // “动画突然加速/减速”。方向变化不改变步态节拍。
            {
                const float decelIntent{sprintRequested ? sprintSpeed : (wantsMove ? walkSpeed : 0.0F)};
                InOutState.GaitTransition =
                    !braking && !sprintRequested && (currentSpeed > 1.30F) && (decelIntent < (currentSpeed - 0.10F));
            }
            if (sprintRequested)
            {
                switch (sprint.Phase)
                {
                    case LabSprintPhase::Enter:
                    {
                        // 蓄力段：双脚在地、身体不动；蓄力结束后才按剩余进入时间加速。
                        const float enterSeconds{std::max(InConfig.Sprint.EnterSeconds, 0.10F)};
                        const float windup{std::clamp(InConfig.Sprint.EnterWindupSeconds, 0.0F, enterSeconds * 0.8F)};
                        if (sprint.PhaseSeconds < windup)
                        {
                            // 查询目标保持 sprintSpeed（动画仍选 Jog/Enter），只让内核停推。
                            targetSpeed = sprintSpeed;
                            rate = 24.0F;
                            InOutState.WindupHold = true;
                        }
                        else
                        {
                            targetSpeed = sprintSpeed;
                            const float remaining{std::max(enterSeconds - windup, 0.05F)};
                            const float delta{std::fabs(sprintSpeed - sprint.EntrySpeedMps)};
                            // 0.6 s 推出段要从 0 到 5.5：约 9.2 m/s²，和 Enter 片段一致。
                            rate = std::clamp(delta / remaining, 1.0F, 24.0F);
                        }
                        break;
                    }
                    case LabSprintPhase::Loop:
                    {
                        targetSpeed = sprintSpeed;
                        const float rampSeconds{InConfig.Sprint.EnterSeconds};
                        const bool enteringLoop{(rampSeconds > 0.05F) && (sprint.PhaseSeconds < rampSeconds)};
                        if (enteringLoop)
                        {
                            const float delta{std::fabs(sprintSpeed - sprint.EntrySpeedMps)};
                            rate = std::clamp(delta / rampSeconds, 1.0F, 24.0F);
                        }
                        else
                        {
                            rate = std::max(InConfig.SprintAccelerationMps2, 0.1F);
                        }
                        break;
                    }
                    case LabSprintPhase::Exit:
                    {
                        targetSpeed = 0.0F;
                        const float stopSeconds{std::max(InConfig.Sprint.StopSeconds, 0.10F)};
                        const float startSpeed{std::max(sprint.ExitSpeedMps, currentSpeed)};
                        rate = std::clamp(startSpeed / stopSeconds, 1.0F, 30.0F);
                        break;
                    }
                    case LabSprintPhase::None:
                        if (sprintHeld && wantsMove)
                        {
                            targetSpeed = sprintSpeed;
                            rate = std::max(InConfig.SprintAccelerationMps2, 0.1F);
                        }
                        break;
                }
            }
            else
            {
                const bool decelerating{currentSpeed > (walkSpeed + 0.01F)};
                rate = decelerating ? InConfig.SprintDecelerationMps2
                                    : (wantsMove ? InConfig.AccelerationMps2 : InConfig.DecelerationMps2);
            }
            // ===== 内核权威层（规范 §10）：把“前进”与“急停”建成两个 act =====
            // 仲裁只决定**授权速率**：急停 act 优先级更高、VMax = 0；没有它时 locomotion
            // 的 VMax 就是本 tick 的目标速率。接触门控由接触预算逐通道负责，因此这里
            // 两个 act 都用 GateKind::Always。W↔S 的前后反向是“按新方向发力”，不投急停 act。
            const float locomotionSpeed{targetSpeed};
            const float speedScale{std::clamp(InSpeedScale, 0.0F, 1.0F)};
            const auto makeGrant = [](std::uint32_t InActId, std::int32_t InPriority, float InSpeed) noexcept
            {
                Locomotion::AuthorityGrant grant{};
                grant.ActId = InActId;
                grant.Priority = InPriority;
                grant.BudgetPRaw = 0;
                grant.VMaxRaw = Locomotion::QuantizeVMaxRaw(static_cast<double>(InSpeed));
                grant.LinearOwner = Locomotion::OwnerKind::ActId;
                grant.Gate = Locomotion::GateKind::Always;
                grant.Accumulate = Locomotion::AccumulateMode::Override;
                grant.BudgetScope = Locomotion::OwnerBudget::VMaxOnly;
                return grant;
            };
            Locomotion::AuthorityGrant candidates[2]{};
            std::size_t candidateCount{0U};
            candidates[candidateCount++] = makeGrant(1U, Locomotion::PriorityNormal, locomotionSpeed * speedScale);
            if (braking && !foreAftBrake)
            {
                candidates[candidateCount++] = makeGrant(2U, Locomotion::PriorityHigh, 0.0F);
            }
            Locomotion::AuthorityGrant accepted[2]{};
            Locomotion::ArbitrationReport arbitrationReport{};
            const Locomotion::AuthorityError arbitrationError{
                Locomotion::Arbitrate(candidates, candidateCount, accepted, 2U, arbitrationReport)};
            float authorizedSpeed{locomotionSpeed * speedScale};
            if ((arbitrationError == Locomotion::AuthorityError::None) && (arbitrationReport.AcceptedCount > 0U))
            {
                // 全序最前的授权（优先级降序、actId 升序）给出本 tick 的速率上限。
                authorizedSpeed = static_cast<float>(Locomotion::DequantizeVMaxRaw(accepted[0].VMaxRaw));
                InOutState.AuthorizedGrant = accepted[0];
            }
            InOutState.AuthorityReport = arbitrationReport;
            if (braking)
            {
                rate = std::max(InConfig.BrakeDecelerationMps2, InConfig.DecelerationMps2);
            }
            targetSpeed = wantsMove ? authorizedSpeed : 0.0F;
            InOutState.RequestRateMps2 = rate;
            request.WantsMove = wantsMove;
            // 意图速率：目标速率 × 输入幅度（摇杆模拟量折算进速率，方向保持单位向量）。
            InOutState.Intent.Motion.DesiredSpeedMps = static_cast<double>(targetSpeed * wishMagnitude);

            // 步幅速度参考独立积分：它不读身体速度，因此不会出现“身体先动、脚再被拽住”
            // 的反馈回路。没输入时目标为 0，按减速包络收回。
            float gaitTarget{wantsMove ? targetSpeed : 0.0F};
            if (braking)
            {
                // 制动段不是“把步频归零”：腿要按**身体实际速度**继续迈步/撑地来刹车。
                // 归零后播放率掉到下限、腿冻住，而身体还带着旧动量滑行，观感就是
                // “动画完全没动、人却在移动”。冲刺 2.8 m/s 的动量尤其明显。
                gaitTarget = currentSpeed;
            }
            InOutState.GaitTarget = gaitTarget;
            InOutState.GaitSpeed = MoveTowardsValue(InOutState.GaitSpeed, gaitTarget, rate * InDeltaSeconds);

            // 动画侧的请求与 AnimLab 完全一致：同样的 8 向 wish、速度转向/冲刺转向、
            // 加减速包络；融合档只是把“谁来积分位移”换成内核，不另写一套请求。
            // 前后反向时查询/动画方向当 tick 就跟新 wish；左右急停仍维持零请求。
            // 注意查询速度与请求速度分离：保持段内**请求速度**为 0（下面 requestSpeed），
            // 查询速度只决定动画选哪条片段。前后反向如果连查询都停在旧方向，姿态会
            // 和已经翻过去的 wish 打架；如果连请求也翻过去，身体还带着 5 m/s 的旧
            // 速度、支撑脚却在按新方向迈步，结果是原地掉头而不是急停。
            InOutState.DesiredVelocity =
                (wantsMove && (!braking || foreAftBrake))
                    ? (intentDirection * static_cast<float>(InOutState.Intent.Motion.DesiredSpeedMps))
                    : Math::Vec3{0.0F, 0.0F, 0.0F};
            // 输入意图 → 状态意图：之后内核/查询只读 Steering，不再解析 Intent。
            ResolveSteeringIntent(InOutState, InConfig, currentSpeed);
            // 冲刺转向只在“按住方向 + 转视角”时启用：WASD 直接换向时请求速度就是新方向，
            // 不再沿转弯半径把速度拧过去（八向动画 + 八向移动）。
            const bool viewTurning{std::fabs(InOutState.YawRate) > 0.25F};
            const bool sprintSteering{sprintActive && wantsMove && !braking && viewTurning && (currentSpeed > 0.05F)};
            if (sprintSteering)
            {
                // 用目标转弯半径把速度换算成角速度：2.8 m/s 时约 8 rad/s（R≈0.35 m），
                // 不再用固定 4 rad/s 让高速转弯半径随速度线性变大。
                const float velocityYaw{std::atan2(InOutState.Velocity.x, InOutState.Velocity.z)};
                const float wishYaw{std::atan2(wish.x, wish.z)};
                const float delta{std::remainder(wishYaw - velocityYaw, 6.2831853F)};
                const float maxStep{EvaluateRunTurnRate(InConfig, currentSpeed) * InDeltaSeconds};
                const float newYaw{velocityYaw + std::clamp(delta, -maxStep, maxStep)};
                // 速度大小取**独立步幅参考**，不取身体速度：融合档里身体被接触/打滑拖慢时，
                // 用 currentSpeed + rate·dt 会让请求速度跟着身体一起掉，形成“越跑越慢”的
                // 反馈回路。方向仍按当前速度限速旋转，保持转弯半径。
                const float newSpeed{InOutState.GaitSpeed};
                request.DesiredVelocity = Math::Vec3{std::sin(newYaw) * newSpeed, 0.0F, std::cos(newYaw) * newSpeed};
            }
            else if (InKernelMode)
            {
                // 内核档请求速度取独立步幅参考 × wish（开环）。起步时 GaitSpeed 从 0
                // 斜坡爬升，第一只脚接触时请求只有 0.1–0.3 m/s，接触力也被压到很小，
                // 脚一落地就滑。这里在冲刺加速阶段直接请求 GaitTarget（2.81），让
                // 第一只支撑脚一接触就得到完整推进力；实际位移仍由 μ·N 限制。
                const bool sprintAccelerating{(sprintActive || (sprintHeld && wantsMove)) &&
                                              (InOutState.GaitTarget > InOutState.GaitSpeed)};
                // 保持段内请求速度为 0：只制动、不推新方向，否则新方向的推进会在
                // 同一 tick 把制动冲量反冲掉。保持段结束后按新 wish 请求接触力。
                float requestSpeed{braking ? 0.0F
                                           : (sprintAccelerating ? InOutState.GaitTarget : InOutState.GaitSpeed)};
                // 减速时请求速度直接用**目标速度**，不用加速包络：请求速度就是支撑相的
                // 表面速度（跑步机），包络从旧速度往目标插值时高于身体，接触会把身体
                // 往前“拉”（该减速反而加速）。表面停在目标速度上，相对滑移始终为正，
                // 摩擦单调制动；到达目标后过渡结束，回到正常步态包络。
                if (InOutState.GaitTransition && !braking)
                {
                    requestSpeed = targetSpeed;
                }
                request.DesiredVelocity = intentDirection * (requestSpeed * wishMagnitude);
            }
            else
            {
                request.DesiredVelocity =
                    MoveTowards(InOutState.Velocity, InOutState.DesiredVelocity, rate * InDeltaSeconds);
            }
            request.DesiredVelocity.y = 0.0F;
            // 请求速度（含冲刺转向）单独回写：内核读它作为支撑脚表面速度，
            // 不要覆盖查询/预测用的意图速度 DesiredVelocity（那是“玩家想去哪”）。
            InOutState.RequestedVelocity = request.DesiredVelocity;
            if (!InKernelMode)
            {
                // 纯动画子集没有独立的步幅驱动：GaitSpeed 只是请求速度的遥测镜像。
                // 融合档保留上面独立积分出的包络值，不能再用身体速度反推（那会重新引入
                // “身体被挡住 → 步频归零”的反馈回路）。
                InOutState.GaitSpeed =
                    glm::length(Math::Vec3{request.DesiredVelocity.x, 0.0F, request.DesiredVelocity.z});
            }
            return request;
        }

        /**
         * @brief 采样身体速度方向的角速度（0.20 s 低通）。
         *
         * 跑步的转向冲量只在支撑相出现，速度方向是脉冲式转过去的；MM 的前向预测要的是
         * “平均还会怎么转”，所以对逐 tick 差分做低通。速度过低时方向无意义，直接清零。
         */
        void UpdateVelocityYawRate(LabMoveState& InOutState, float InDeltaSeconds) noexcept
        {
            const float deltaSeconds{std::max(InDeltaSeconds, 1.0e-5F)};
            const float speed{std::sqrt((InOutState.Velocity.x * InOutState.Velocity.x) +
                                        (InOutState.Velocity.z * InOutState.Velocity.z))};
            if (speed <= 0.35F)
            {
                InOutState.VelocityYawRate = 0.0F;
                InOutState.VelocityYawValid = false;
                return;
            }
            const float yaw{std::atan2(InOutState.Velocity.x, InOutState.Velocity.z)};
            if (InOutState.VelocityYawValid)
            {
                const float instantaneous{std::remainder(yaw - InOutState.LastVelocityYaw, 6.2831853F) / deltaSeconds};
                const float response{1.0F - std::exp(-deltaSeconds / 0.20F)};
                InOutState.VelocityYawRate += (instantaneous - InOutState.VelocityYawRate) * response;
            }
            InOutState.LastVelocityYaw = yaw;
            InOutState.VelocityYawValid = true;
        }

        /**
         * @brief 把输入意图解析成**状态意图**：角色此刻要走向哪个世界方向。
         *
         * 输入在控制帧里，视角可以比控制帧转得快；本函数把“输入在视角坐标系下的
         * 方向”解析出来，并给出该方向的允许转速（相机转向 = Lean 快速档，其余 =
         * 接触预算/最小转弯半径）。内核与查询预测只读这份状态，不再各自解析输入。
         */
        void ResolveSteeringIntent(LabMoveState& InOutState, const LabMoveConfig& InConfig, float InSpeedMps) noexcept
        {
            InOutState.Steering = LabMoveState::LabSteeringIntent{};
            const Math::Vec3 wish{InOutState.DesiredVelocity.x, 0.0F, InOutState.DesiredVelocity.z};
            const float wishSpeed{glm::length(wish)};
            if (!InOutState.HasMoveInput || !(wishSpeed > 0.05F))
            {
                return;
            }
            const float wishYaw{std::atan2(wish.x, wish.z)};
            const float controlYaw{InOutState.ControlValid ? InOutState.ControlYaw : InOutState.Yaw};
            const float velocityYaw{(InSpeedMps > 0.10F) ? std::atan2(InOutState.Velocity.x, InOutState.Velocity.z)
                                                         : InOutState.Yaw};
            // 输入角在控制帧里定义，再放到**视角坐标系**：W 朝视角跑，A 相对视角向左。
            const float inputAngle{std::remainder(wishYaw - controlYaw, 6.2831853F)};
            const float aimYaw{InOutState.ViewYaw + inputAngle};
            const float aimLead{std::fabs(std::remainder(aimYaw - velocityYaw, 6.2831853F))};
            const float wishLead{std::fabs(std::remainder(wishYaw - velocityYaw, 6.2831853F))};
            // >120° 是甩视角掉头：先退回控制帧 wish，再不行就保持当前速度方向
            // （预测/动画都不该把角色画成原地掉头）。
            InOutState.Steering.Yaw =
                (aimLead < 2.0943951F) ? aimYaw : ((wishLead < 2.0943951F) ? wishYaw : velocityYaw);
            InOutState.Steering.CameraTurn =
                InOutState.Sprint.Active() &&
                ((std::fabs(InOutState.ViewYawRate) > 0.40F) ||
                 (std::fabs(std::remainder(InOutState.ViewYaw - InOutState.Yaw, 6.2831853F)) > 0.20F));
            // 冲刺中按住前向再按 A/D：行进方向要比步幅方向晚 45°，接触预算下要转 1.8 s，
            // 支撑脚在这段时间里被横拖。这里和相机转向共用 Lean 快速转向：状态意图的
            // 转速提到 RunCameraTurnRate，内核把速度按它转向，Lean 承接倾角。
            // 冲刺键位换向：前向为主的换向（W→WA/WD）或**大角度切向**（WA→D、WA→A 这种
            // 行进方向差 > 35° 的跨家族转）都走快速转向。后者只有侧向输入，不满足前向
            // 条件；不接管时身体按 a_turn/v（5 m/s 下 0.7 rad/s）慢慢扫过去，旧动量把
            // 身体带出 135° 的大弧线。
            const bool keyboardTurn{InOutState.Sprint.Active() &&
                                    ((InOutState.CleanInput.y > 0.50F) || (aimLead > 0.60F)) && (aimLead > 0.12F)};
            InOutState.Steering.FastTurn = InOutState.Steering.CameraTurn || keyboardTurn;
            InOutState.Steering.RateRadPerSec = InOutState.Steering.FastTurn
                                                    ? InConfig.RunCameraTurnRateRadPerSec
                                                    : LegTurnRateLimit(InConfig, InSpeedMps, false);
            InOutState.Steering.Valid = true;
        }

        /** 纯动画档：把请求速度写回移动壳，并按输入积分位移。 */
        void StepKinematicMovement(LabMoveState& InOutState,
                                   const Scene::SceneCollision& InCollision,
                                   const LabMoveRequest& InRequest,
                                   float InDeltaSeconds,
                                   const LabMoveConfig& InConfig) noexcept
        {
            InOutState.Velocity = InRequest.DesiredVelocity;
            InOutState.Velocity.y = 0.0F;

            const Math::Vec3 previousPosition{InOutState.Position};
            const float commandSpeed{glm::length(Math::Vec3{InOutState.Velocity.x, 0.0F, InOutState.Velocity.z})};
            const bool inputDriven{!InConfig.RootMotionDriven || InOutState.Sprint.Active()};
            if (inputDriven)
            {
                InOutState.Position.x += InOutState.Velocity.x * InDeltaSeconds;
                InOutState.Position.z += InOutState.Velocity.z * InDeltaSeconds;
            }
            const bool collided{ResolveHorizontalCollisions(InOutState, InCollision, InConfig)};
            StickToGround(InOutState, InCollision, InConfig, previousPosition, InDeltaSeconds);
            if (inputDriven)
            {
                const Math::Vec3 delta{InOutState.Position - previousPosition};
                UpdateMovementBlocked(InOutState,
                                      InRequest.WantsMove,
                                      collided,
                                      commandSpeed * InDeltaSeconds,
                                      glm::length(Math::Vec3{delta.x, 0.0F, delta.z}),
                                      InDeltaSeconds);
            }
        }
    }  // namespace

    void StepMovement(LabApp& InOutApp,
                      const Scene::SceneCollision& InCollision,
                      const bool* InKeys,
                      float InDeltaSeconds,
                      const LabMoveConfig& InConfig) noexcept
    {
        LabMoveState& state{InOutApp.Movement};
        const bool kernelDriven{IsLabKernelActive(InOutApp)};
        const float speedScale{kernelDriven ? InOutApp.Kernel.SpeedScale : 1.0F};
        const LabMoveRequest request{
            ResolveLabMoveRequest(state, InKeys, InDeltaSeconds, InConfig, speedScale, kernelDriven, InOutApp.Tick)};

        if (!kernelDriven)
        {
            StepKinematicMovement(state, InCollision, request, InDeltaSeconds, InConfig);
            UpdateVelocityYawRate(state, InDeltaSeconds);
            return;
        }

        // 融合档：位移权威在内核。Blocked 只看真实水平位移与请求位移的比值。
        const Math::Vec3 previousPosition{state.Position};
        const bool measureMovement{InOutApp.Settings.ProfileTick || InOutApp.Settings.TraceTiming};
        const std::chrono::steady_clock::time_point kernelStart{
            measureMovement ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{}};
        StepLabKernelMovement(InOutApp, InCollision, InDeltaSeconds, InConfig);
        if (measureMovement)
        {
            InOutApp.Kernel.LastMovementMicroseconds = MicrosecondsSince(kernelStart);
        }
        const Math::Vec3 moved{state.Position - previousPosition};
        // 期望位移取自**步幅解算结果**（支撑脚踝），不是输入的 wish：顶墙时步幅仍在走，
        // 实际位移为 0，Blocked 才会正确触发。
        const float expectedSpeed{
            glm::length(Math::Vec3{InOutApp.Kernel.StrideVelocity.x, 0.0F, InOutApp.Kernel.StrideVelocity.z})};
        // 只看沿意图方向的前进量：贴着台阶/墙侧滑时 |moved| 不为 0，但沿 wish 的进度
        // 接近 0；用位移模长会把“卡在台阶前滑来滑去”判成没卡住，动画继续原地迈步。
        const Math::Vec3 wishDir{
            (glm::length(Math::Vec3{request.DesiredVelocity.x, 0.0F, request.DesiredVelocity.z}) > 0.10F)
                ? glm::normalize(Math::Vec3{request.DesiredVelocity.x, 0.0F, request.DesiredVelocity.z})
                : Math::Vec3{0.0F, 0.0F, 0.0F}};
        const float progress{std::max(0.0F, glm::dot(Math::Vec3{moved.x, 0.0F, moved.z}, wishDir))};
        // 融合档的内核不走 ResolveHorizontalCollisions（场景墙/障碍不在内核碰撞体里），
        // 位移投影只反映“换向时旧动量还没转过去”，不是撞墙；Blocked 只看预测
        // headOnBlocked，这里传 false，避免平地换向被误判。
        UpdateMovementBlocked(
            state, request.WantsMove, false, expectedSpeed * InDeltaSeconds, progress, InDeltaSeconds);
        UpdateVelocityYawRate(state, InDeltaSeconds);
    }

    void SnapSpawnToGround(LabApp& InOutApp) noexcept
    {
        const Scene::SurfaceHit ground{InOutApp.Scene.GetCollision().RaycastDown(
            Math::Vec3{InOutApp.Movement.Position.x, 50.0F, InOutApp.Movement.Position.z}, 100.0F)};
        if (ground.HasHit)
        {
            InOutApp.Movement.Position.y = ground.Point.y;
        }
        SyncLabKernelFromMovement(InOutApp);
    }

}  // namespace Cbl::Demo::AnimationLab
