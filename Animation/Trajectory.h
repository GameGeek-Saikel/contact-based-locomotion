// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Trajectory.h
 * @brief 宿主侧查询轨迹预测：目标驱动曲线、地形跟随与 AABB collider 截断。
 *
 * 预测只读查询状态、场景盒体与地形回调，不写运行时、不依赖引擎。输出位置在角色的局部
 * 坐标系（原点 = 角色位置，局部 +Z = 当前朝向），可直接填入 @ref MotionQuery::Trajectory。
 */

#pragma once

#include <Animation/Math.h>
#include <Animation/Types.h>

#include <array>
#include <cstdint>
#include <span>

namespace Cbl::Anim
{
    /** 预测采样段的碰撞状态位。 */
    enum class TrajectorySampleFlag : std::uint32_t
    {
        None = 0U,
        /** 该采样段内发生过碰撞响应：位置被推出、速度消掉法向分量或陡坡挡住上坡分量。 */
        Contact = 1U << 0U,
        /** 接触且该段推进量显著低于无碰撞预测：迎面被挡死。 */
        Blocked = 1U << 1U,
    };

    [[nodiscard]] constexpr std::uint32_t ToMask(TrajectorySampleFlag InFlag) noexcept
    {
        return static_cast<std::uint32_t>(InFlag);
    }

    [[nodiscard]] constexpr bool HasFlag(std::uint32_t InMask, TrajectorySampleFlag InFlag) noexcept
    {
        return (InMask & ToMask(InFlag)) != 0U;
    }

    /** 世界空间 AABB；与宿主移动壳的碰撞盒同一口径。 */
    struct TrajectoryObstacle
    {
        Vec3 Min{};
        Vec3 Max{};
    };

    /** 预测点脚下地面的几何来源。 */
    enum class TrajectoryGroundKind : std::uint8_t
    {
        None = 0U,
        Ground = 1U,
        Box = 2U,
        Triangle = 3U,
    };

    /** 预测点脚下的地面查询结果。 */
    struct TrajectoryGroundSample
    {
        bool HasHit{false};
        float Height{0.0F};
        /** 支撑面法线（Y 为上）；用于识别可行走坡与陡坡。 */
        Vec3 Normal{0.0F, 1.0F, 0.0F};
        /** 三角面（坡体侧面/顶面）与盒体顶面要分开处理：前者可形成侧向墙。 */
        TrajectoryGroundKind Kind{TrajectoryGroundKind::None};
    };

    /**
     * @brief 地面查询回调。
     *
     * @param InPosition 预测点的脚底世界位置；回调可自行向上偏移后向下 trace。
     * @param InUserData 调用方提供的只读上下文（例如场景碰撞对象）。
     * @return 未命中时 @c HasHit 为 false。
     */
    using TrajectoryGroundProbe = TrajectoryGroundSample (*)(const Vec3& InPosition, const void* InUserData) noexcept;

    struct TrajectoryPredictionInput
    {
        Vec3 Position{};
        Vec3 Velocity{};
        Vec3 DesiredVelocity{};
        float Yaw{0.0F};
        /** 控制帧朝向；朝向特征按 @ref FacingConvergenceSeconds 向它收敛。 */
        float ControlYaw{0.0F};
        std::array<float, TrajectorySampleCount> Times{DefaultTrajectoryTimes};

        float MaxSpeedMps{1.2F};
        float AccelerationMps2{6.0F};
        float DecelerationMps2{8.0F};
        /** 速度方向朝 wish 收敛的角速度上限，单位 rad/s。 */
        float TurnRateRadPerSec{2.5F};
        /**
         * @brief wish 方向随时间旋转的角速度（弧度/秒），用于“按住方向 + 转视角”的拐弯。
         *
         * 相机转动时控制帧在转，wish 在世界里以该角速度旋转；预测把目标方向按
         * c wishYaw + 该值·t 前推，得到圆弧。宿主应把该值限制在可接受范围内，
         * 不能把瞬时身体 YawRate 无限外推；键盘直接换向时填 0（目标固定），
         * 由 @ref TurnRateRadPerSec 从当前速度方向限速收敛。
         */
        float DesiredYawRateRadPerSec{0.0F};

        /**
         * @brief 目标驱动曲线（参考 O3DE TrajectoryQuery 的位置曲线）。
         *
         * 运动方向从当前速度方向按 @ref PositionBias 弯向 wish 方向；到达末段采样时
         * 方向与 wish 一致。指数越大，前段越直、后段弯得越快。
         */
        float PositionBias{2.0F};
        /** 目标方向与当前运动方向夹角超过该值时保持直线（主要用于 S 后撤与急反转）。 */
        float MaxCurveAngleRadians{2.0943951F};

        float CharacterRadiusMeters{0.30F};
        float CharacterHeightMeters{1.70F};
        /** 顶面不高于脚底 + 该值的盒体视为可上台阶，不参与水平阻挡。 */
        float StepHeightMeters{0.30F};

        /** 可选的地形查询；为空时只做盒体碰撞。 */
        TrajectoryGroundProbe GroundProbe{nullptr};
        const void* GroundUserData{nullptr};
        /** 可行走坡度的余弦上限，与内核 MaxSlopeCosRaw / 移动壳同口径。 */
        float MaxWalkableSlopeCos{0.70710678F};
        /**
         * @brief 陡坡前的提前停止距离（米）；通常等于角色半径。
         *
         * 只探脚下地面时，角色中心会一直顶到坡脚，胶囊前半会插进坡面。该值让预测在
         * “前缘贴坡”时就截断；移动壳的 StickToGround 用同一条前向探针。
         */
        float SlopeStandoffMeters{0.0F};
        /** 走出台沿时脚底的下落限速；与移动壳的 MaxFallSpeedMps 一致。 */
        float MaxFallSpeedMps{6.0F};

        /** 朝向特征向 @ref ControlYaw 收敛的时长与曲线指数。 */
        float FacingConvergenceSeconds{0.6F};
        float FacingBias{6.0F};

        /** 积分步长上限；实际步长 = 总时长 / round(总时长 / 该值)。 */
        float SubstepSeconds{1.0F / 120.0F};
        bool CollideWithObstacles{true};
    };

    /** 调试绘制用的早期轨迹点数量；首个查询采样在 0.2 s，高速转向会在此之前完成。 */
    inline constexpr std::uint32_t TrajectoryLeadInSampleCount{7};
    inline constexpr std::array<float, TrajectoryLeadInSampleCount> TrajectoryLeadInTimes{
        0.025F, 0.050F, 0.075F, 0.100F, 0.125F, 0.150F, 0.175F};

    struct TrajectoryPredictionResult
    {
        std::array<TrajectorySample, TrajectorySampleCount> Samples{};
        std::array<std::uint32_t, TrajectorySampleCount> Flags{};
        /** 每个采样点的预测脚底世界高度；供调试绘制贴合地形。 */
        std::array<float, TrajectorySampleCount> SampleHeights{};
        /**
         * @brief 首个查询采样之前的实际积分位置；只用于把起始弧线画弯。
         *
         * 这些点每 25 ms 一个，绘制时只连成线、不画箭头/十字；采样标记只落在
         * c Samples 的等间隔 0.2 s 点上，避免角色脚边堆出预测点。
         */
        std::array<Vec2, TrajectoryLeadInSampleCount> LeadInPositions{};
        std::array<float, TrajectoryLeadInSampleCount> LeadInHeights{};
        std::array<std::uint32_t, TrajectoryLeadInSampleCount> LeadInFlags{};
        /** 第一次接触的时间；负值表示整段无碰撞。 */
        float FirstContactTimeSeconds{-1.0F};
        /** 从起点沿预测路径到第一次接触的距离（米）。 */
        float FirstContactDistanceMeters{0.0F};
        /** 实际预测路径长度（含贴墙/陡坡阻挡）。 */
        float PredictedDistanceMeters{0.0F};
        /** 无碰撞时的路径长度，用于量化“被挡掉多少”。 */
        float FreeDistanceMeters{0.0F};
        /** 最后一个积分步的实际速度；撞墙为 0，贴墙为切向速度。 */
        float ExitSpeedMps{0.0F};
        /** 迎面被挡死：有接触、被挡距离超过 0.2 m 且末速度 < 0.3 m/s。 */
        bool HeadOnBlocked{false};
    };

    /**
     * @brief 预测查询轨迹。
     *
     * @param InInput 当前状态、目标曲线参数、地形查询与采样时刻。
     * @param InObstacles 世界空间 AABB；空表示没有盒体障碍。
     * @param OutResult 采样点、碰撞标记、地形高度与诊断量；调用前无需初始化。
     *
     * 运动方向从当前速度出发，按 @ref TrajectoryPredictionInput::PositionBias 弯向 wish；
     * 朝向特征按 @ref TrajectoryPredictionInput::FacingBias 向 ControlYaw 收敛。每个子步
     * 先用圆 vs AABB 做 collide-and-slide，再查询地形：陡于 @ref
     * TrajectoryPredictionInput::MaxWalkableSlopeCos 的上坡只保留沿坡缘的分量，可行走坡
     * 则让脚底跟上地面高度。@c Samples 的 @c Position 在局部坐标系，@c Direction 已按
     * ControlYaw 填好，可直接作为查询特征。
     */
    void PredictTrajectory(const TrajectoryPredictionInput& InInput,
                           std::span<const TrajectoryObstacle> InObstacles,
                           TrajectoryPredictionResult& OutResult) noexcept;
}  // namespace Cbl::Anim
