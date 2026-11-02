// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MotionCoupling.h
 * @brief Anim::MotionReport → Cbl::Kernel::Coupling::AnimGaitState 的纯函数桥。
 *
 * 桥只做坐标轴序、世界/模型空间与量化转换；不包含动画实现，也不写 Kernel 状态。
 */

#pragma once

#include <Animation/Types.h>

#include <Cbl/Core/Coupling/Coupling.h>

namespace Cbl::Bridge
{
    /**
     * @brief 把动画报告折成协同层上行量。
     *
     * @param InReport 动画报告；脚锚点在 Anim 模型空间。
     * @param InQuery 同一 tick 查询；提供角色世界位置与朝向。
     * @param OutState 输出：8 通道量化快照。
     */
    void BuildAnimGaitState(const Anim::MotionReport& InReport,
                            const Anim::MotionQuery& InQuery,
                            Kernel::Coupling::AnimGaitState& OutState) noexcept;
}  // namespace Cbl::Bridge
