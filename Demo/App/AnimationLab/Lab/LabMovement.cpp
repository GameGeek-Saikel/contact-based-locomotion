// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabMovement.cpp
 * @brief 动画 Lab 的移动壳：输入积分、水平碰撞、地面吸附与出生点落地。
 *
 * 这一层不碰动画数据库，只维护 LabMoveState；Motion Matching 与硬切换状态机
 * 读取它的位置/速度/控制帧。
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
        const bool inside{
            ((Cross2D(b - a, p - a) >= 0.0F) && (Cross2D(c - b, p - b) >= 0.0F) && (Cross2D(a - c, p - c) >= 0.0F)) ||
            ((Cross2D(b - a, p - a) <= 0.0F) && (Cross2D(c - b, p - b) <= 0.0F) && (Cross2D(a - c, p - c) <= 0.0F))};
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

    /**
     * @brief 水平圆 vs AABB / 陡峭三角形墙的碰撞；低台阶跳过，交给地面吸附抬脚。
     */
    void ResolveHorizontalCollisions(LabMoveState& InOutState,
                                     const Scene::SceneCollision& InCollision,
                                     const LabMoveConfig& InConfig) noexcept
    {
        const float feet{InOutState.Position.y};
        const float radius{InConfig.RadiusMeters};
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
        }
    }

    /** @return 相机视线（水平）偏航。 */
    [[nodiscard]] float ViewYawOf(const Scene::Camera& InCamera) noexcept
    {
        const Math::Vec3 view{InCamera.GetForwardDirection()};
        return std::atan2(view.x, view.z);
    }

    /**
     * @brief 移动中按朝向误差插值的转向速率（rad/s）。
     *
     * 小误差（< @c FastTurnStartRad）走 @c MovingTurnRateRadPerSec，相机微动不晃；
     * 大误差（> @c FastTurnFullRad）走 @c FastMovingTurnRateRadPerSec，快速转向；
     * 中间用 smoothstep 过渡，避免角速度突变在动画里表现为一下折角。
     */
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

    /**
     * @brief 更新相机相对控制帧。
     *
     * 相机可以比角色转得快得多；如果 WASD/朝向直接跟原始视角，鼠标甩到角色正面时
     * 身体/速度/查询会在几帧内错开 180°，搜索只能选 Walk_Bwd。控制帧按角色可转速率
     * 跟随视角，移动与朝向始终落在角色能做到的角速度内；站立时用 8 rad/s 快速对齐。
     */
    void UpdateControlYaw(LabMoveState& InOutState,
                          const Scene::Camera& InCamera,
                          float InDeltaSeconds,
                          const LabMoveConfig& InConfig,
                          bool InMoving) noexcept
    {
        const float deltaSeconds{std::max(InDeltaSeconds, 1.0e-5F)};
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
        if (!InMoving)
        {
            InOutState.ControlFreezeTimer = 0.0F;
        }
        else if (InConfig.FreezeControlWhileCameraSpins &&
                 (std::fabs(viewDelta) > (InConfig.ControlFreezeRateRadPerSec * deltaSeconds)))
        {
            // 相机甩得比角色能转的快：冻结控制帧，角色保持当前走向，相机只负责观察。
            // 0.15 s 后再按误差分档追上视角。阈值跟着角色能力走：写死 3 rad/s 时，
            // 鼠标转 180° 的常用速度就会一直触发冻结，看起来像“角色不跟着转”。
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
        // Walk 仍按 2.5/6 rad/s 分档；Run 的大范围相机转向用 Run 自己的半径角速度，
        // 否则控制帧只有 6 rad/s，身体/速度再快也只能跟着 6 画大弧。
        const float movingRate{InOutState.Sprint.Active() ? EvaluateRunTurnRate(InConfig, speed)
                                                          : EvaluateMovingTurnRate(InConfig, error)};
        const float rate{InMoving ? movingRate : 8.0F};
        InOutState.ControlYaw = ApproachAngle(InOutState.ControlYaw, viewYaw, rate * deltaSeconds);
    }

    /**
     * @brief 把角色贴到脚下的支撑面，并拦住不可行走的陡坡。
     *
     * 上台阶立即贴合；落差大于本 tick 允许的下降量时按 @c MaxFallSpeedMps 限速下降，
     * 而不是瞬移（1.2 m 平台一步踩空会被瞬间吸到地面）。陡于 @c MaxWalkableSlopeCos 的
     * 上坡不整体回退水平位移，只消掉沿坡向上的分量：正面撞坡停在坡脚，侧向仍可沿坡缘移动。
     */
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
                               float InExpectedMeters,
                               float InActualMeters,
                               float InDeltaSeconds) noexcept
    {
        const bool wasBlocked{InOutState.Blocked};
        const float deltaSeconds{std::max(0.0F, InDeltaSeconds)};
        const float expected{std::max(0.0F, InExpectedMeters)};
        const float actual{std::max(0.0F, InActualMeters)};
        const float desiredSpeed{
            glm::length(Math::Vec3{InOutState.DesiredVelocity.x, 0.0F, InOutState.DesiredVelocity.z})};
        // 既有“本 tick 确实在动”的门槛，也接受“目标速度已经起来但碰撞把速度清零”：
        // 顶墙时速度每 tick 从 0 加速到几厘米/秒，只看 expected 会反复清空 Blocked。
        const bool movingIntent{InWantsMove && ((expected > (0.15F * deltaSeconds)) || (desiredSpeed > 0.25F))};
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

    void StepMovement(LabMoveState& InOutState,
                      const Scene::SceneCollision& InCollision,
                      const bool* InKeys,
                      float InDeltaSeconds,
                      const LabMoveConfig& InConfig) noexcept
    {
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

        Math::Vec3 wish{(cameraForward * forwardInput) + (cameraRight * rightInput)};
        if (glm::length(wish) > 1.0F)
        {
            wish = Math::SafeNormalize(wish);
        }

        const bool wantsMove{(std::fabs(forwardInput) + std::fabs(rightInput)) > 0.0F};
        InOutState.HasMoveInput = wantsMove;
        const float currentSpeed{glm::length(Math::Vec3{InOutState.Velocity.x, 0.0F, InOutState.Velocity.z})};

        // 输入沿只决定“进入/退出哪个冲刺阶段”；Enter→Loop / Exit→None 由动画播放
        // 进度在 AdvanceSprintPhaseFromAnimation() 中推进，避免阶段时长与 10 Hz 搜索、
        // 距离匹配播放率脱节。
        UpdateSprintIntent(InOutState, InConfig, sprintHeld, wantsMove, currentSpeed);
        const LabSprintState& sprint{InOutState.Sprint};
        const bool sprintActive{sprint.Active()};

        const float walkSpeed{InConfig.MaxSpeedMps};
        const float sprintSpeed{std::max(InConfig.Sprint.LoopSpeedMps, walkSpeed)};
        float targetSpeed{walkSpeed};
        float rate{InConfig.AccelerationMps2};
        if (sprintActive)
        {
            switch (sprint.Phase)
            {
                case LabSprintPhase::Enter:
                {
                    // 把加速斜坡摊到 Enter 片段时长上；旧实现固定 8 m/s²，0.3 s 就到
                    // 2.8 m/s，而片段还要 0.87 s，后 0.5 s 一直靠脚滑追位移。
                    targetSpeed = sprintSpeed;
                    const float enterSeconds{std::max(InConfig.Sprint.EnterSeconds, 0.10F)};
                    const float delta{std::fabs(sprintSpeed - sprint.EntrySpeedMps)};
                    rate = std::clamp(delta / enterSeconds, 1.0F, 24.0F);
                    break;
                }
                case LabSprintPhase::Loop:
                {
                    targetSpeed = sprintSpeed;
                    const float rampSeconds{InConfig.Sprint.EnterSeconds};
                    const bool enteringLoop{(rampSeconds > 0.05F) && (sprint.PhaseSeconds < rampSeconds)};
                    if (enteringLoop)
                    {
                        // 从移动状态跳过 Enter 时，仍用 Enter 的时长摊开加速斜坡，
                        // 避免 0.3 s 内从 Walk 猛拉到奔跑速度导致脚底打滑。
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
                    // Sprint_Exit 是制动片段：把当前速度摊到 StopSeconds 上，阶段结束
                    // 时速度正好接近 0，后面交给 Idle 过渡。
                    targetSpeed = 0.0F;
                    const float stopSeconds{std::max(InConfig.Sprint.StopSeconds, 0.10F)};
                    const float startSpeed{std::max(sprint.ExitSpeedMps, currentSpeed)};
                    rate = std::clamp(startSpeed / stopSeconds, 1.0F, 30.0F);
                    break;
                }
                case LabSprintPhase::None:
                    break;
            }
        }
        else
        {
            const bool decelerating{currentSpeed > (walkSpeed + 0.01F)};
            rate = decelerating ? InConfig.SprintDecelerationMps2
                                : (wantsMove ? InConfig.AccelerationMps2 : InConfig.DecelerationMps2);
        }
        InOutState.DesiredVelocity = wish * targetSpeed;

        const bool sprintSteering{sprintActive && InConfig.EnableSprintSteering && wantsMove && (currentSpeed > 0.05F)};
        if (sprintSteering)
        {
            // 用目标转弯半径把速度换算成角速度：2.8 m/s 时约 8 rad/s（R≈0.35 m），
            // 不再用固定 4 rad/s 让高速转弯半径随速度线性变大。
            const float velocityYaw{std::atan2(InOutState.Velocity.x, InOutState.Velocity.z)};
            const float wishYaw{std::atan2(wish.x, wish.z)};
            const float delta{std::remainder(wishYaw - velocityYaw, 6.2831853F)};
            const float maxStep{EvaluateRunTurnRate(InConfig, currentSpeed) * InDeltaSeconds};
            const float newYaw{velocityYaw + std::clamp(delta, -maxStep, maxStep)};
            const float newSpeed{(targetSpeed >= currentSpeed)
                                     ? std::min(currentSpeed + (rate * InDeltaSeconds), targetSpeed)
                                     : std::max(targetSpeed, currentSpeed - (rate * InDeltaSeconds))};
            InOutState.Velocity = Math::Vec3{std::sin(newYaw) * newSpeed, 0.0F, std::cos(newYaw) * newSpeed};
        }
        else if (InConfig.EnableVelocitySteering && wantsMove && (currentSpeed > 0.05F))
        {
            // 普通移动保留旧路径：相机 180° 反转时速度方向不能瞬间跟进。
            const float velocityYaw{std::atan2(InOutState.Velocity.x, InOutState.Velocity.z)};
            const float wishYaw{std::atan2(wish.x, wish.z)};
            const float delta{std::remainder(wishYaw - velocityYaw, 6.2831853F)};
            const float maxStep{InConfig.MovingTurnRateRadPerSec * InDeltaSeconds};
            const float newYaw{velocityYaw + std::clamp(delta, -maxStep, maxStep)};
            const float newSpeed{(targetSpeed >= currentSpeed)
                                     ? std::min(currentSpeed + (rate * InDeltaSeconds), targetSpeed)
                                     : std::max(targetSpeed, currentSpeed - (rate * InDeltaSeconds))};
            InOutState.Velocity = Math::Vec3{std::sin(newYaw) * newSpeed, 0.0F, std::cos(newYaw) * newSpeed};
        }
        else
        {
            InOutState.Velocity = MoveTowards(InOutState.Velocity, InOutState.DesiredVelocity, rate * InDeltaSeconds);
        }
        InOutState.Velocity.y = 0.0F;

        const Math::Vec3 previousPosition{InOutState.Position};
        const float commandSpeed{glm::length(Math::Vec3{InOutState.Velocity.x, 0.0F, InOutState.Velocity.z})};
        const bool inputDriven{!InConfig.RootMotionDriven || sprintActive};
        // RM 模式下普通步态由 RootDelta 驱动；冲刺片段在 PrepareSprintDatabaseForRootMotion
        // 中被标记为输入积分（UAL RM 的 Sprint 根速度约 8.25 m/s，与原地步幅不一致），
        // 因此这里只在冲刺阶段恢复输入积分。
        if (inputDriven)
        {
            InOutState.Position.x += InOutState.Velocity.x * InDeltaSeconds;
            InOutState.Position.z += InOutState.Velocity.z * InDeltaSeconds;
        }
        ResolveHorizontalCollisions(InOutState, InCollision, InConfig);
        StickToGround(InOutState, InCollision, InConfig, previousPosition, InDeltaSeconds);
        if (inputDriven)
        {
            const Math::Vec3 delta{InOutState.Position - previousPosition};
            UpdateMovementBlocked(InOutState,
                                  wantsMove,
                                  commandSpeed * InDeltaSeconds,
                                  glm::length(Math::Vec3{delta.x, 0.0F, delta.z}),
                                  InDeltaSeconds);
        }
    }

    void SnapSpawnToGround(LabApp& InOutApp) noexcept
    {
        const Scene::SurfaceHit ground{InOutApp.Scene.GetCollision().RaycastDown(
            Math::Vec3{InOutApp.Movement.Position.x, 50.0F, InOutApp.Movement.Position.z}, 100.0F)};
        if (ground.HasHit)
        {
            InOutApp.Movement.Position.y = ground.Point.y;
        }
    }

}  // namespace Cbl::Demo::AnimationLab
