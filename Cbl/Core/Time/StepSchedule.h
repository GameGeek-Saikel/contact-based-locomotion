// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file StepSchedule.h
 * @brief 恒定物理步长与 tick 调度：把「物理刷新率」与「状态提交率」彻底分开。
 *
 * 设计前提（本模块存在的理由）：
 *   - **物理以恒定步长推进**：dt 恒为 1 / PhysicsStepsPerSecond，与网络 tick 率、
 *     渲染帧率都无关。一阶积分器的离散偏差正比于 dt，所以只要 dt 恒定，偏差就是
 *     一个固定的设计参数，跨 tick 率、跨平台、跨帧率都一致——技巧因此可迁移。
 *   - **tick 只是状态提交/采样边界**：20 / 60 / 64 / 128 tps 决定"多久提交一次状态"，
 *     不决定"物理跑多快"。
 *   - **渲染帧不参与物理**：帧率不足时宿主做插值/外推（规范 §13.7），绝不改变物理步数，
 *     因此"帧不足"不可能改变轨迹，也不可能被玩家利用。
 *
 * 调度是**闭式整数函数**，不持有累加器状态：
 *
 *   steps(k) = floor((k + 1) · P / T) − floor(k · P / T)
 *
 * 其中 k 是 tick 序号、P 是物理刷新率、T 是提交率。由此得到三条重要性质：
 *   1. 不漂移：N 个 tick 后的总物理步数恒为 floor(N · P / T)；
 *   2. 可复现：步数只由 (P, T, k) 决定，与调用时机、帧耗时、机器负载无关；
 *   3. 跨提交率一致：相同总时长在不同 T 下得到**相同**的物理步数与轨迹
 *      （10 秒 @ P=60：20/60/64/128 tps 都是 600 步）。
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Time/TickConfig.h>

namespace Cbl::Kernel::Time
{
    /** 物理刷新率配置；与 tick 率无关。 */
    struct PhysicsConfig
    {
        /** 每秒物理步数；必须 ≥ 1。常用 60（默认）或 90。 */
        std::uint32_t StepsPerSecond{60U};
    };

    /** 默认物理刷新率。 */
    inline constexpr std::uint32_t DefaultPhysicsStepsPerSecond{60U};

    /** @return 物理配置是否合法。 */
    [[nodiscard]] inline bool IsValidPhysicsConfig(const PhysicsConfig& InConfig) noexcept
    {
        return InConfig.StepsPerSecond >= 1U;
    }

    /**
     * @brief 恒定物理步长。
     *
     * @param InConfig 物理配置。
     * @return 1 / StepsPerSecond，以有理数给出；配置非法时按默认物理率折算。
     */
    [[nodiscard]] TickDelta GetPhysicsDelta(const PhysicsConfig& InConfig) noexcept;

    /**
     * @brief 第 InTickIndex 个 tick 应当推进的物理步数。
     *
     * @param InPhysicsStepsPerSecond 物理刷新率 P，必须 ≥ 1。
     * @param InTickStepsPerSecond 提交率 T，必须 ≥ 1。
     * @param InTickIndex tick 序号，从 0 开始。
     * @return 该 tick 的物理步数；P < T 时可以为 0。
     */
    [[nodiscard]] std::uint32_t GetPhysicsStepsForTick(std::uint32_t InPhysicsStepsPerSecond,
                                                       std::uint32_t InTickStepsPerSecond,
                                                       std::uint64_t InTickIndex) noexcept;

    /**
     * @brief 前 InTickCount 个 tick 累计的物理步数。
     *
     * @param InPhysicsStepsPerSecond 物理刷新率 P，必须 ≥ 1。
     * @param InTickStepsPerSecond 提交率 T，必须 ≥ 1。
     * @param InTickCount tick 数量。
     * @return floor(InTickCount × P / T)；参数非法时返回 0。
     */
    [[nodiscard]] std::uint64_t GetTotalPhysicsSteps(std::uint32_t InPhysicsStepsPerSecond,
                                                     std::uint32_t InTickStepsPerSecond,
                                                     std::uint64_t InTickCount) noexcept;

    /**
     * @brief 覆盖给定时长所需的 tick 数（四舍五入）。
     *
     * @param InTickStepsPerSecond 提交率。
     * @param InSeconds 时长，单位秒。
     * @return tick 数；参数非法或时长非正时返回 0。
     * @note 本函数用四舍五入（std::llround），与 GetTotalPhysicsSteps 的 floor 口径不同。
     */
    [[nodiscard]] std::uint64_t GetTickCountForSeconds(std::uint32_t InTickStepsPerSecond, double InSeconds) noexcept;
}  // namespace Cbl::Kernel::Time
