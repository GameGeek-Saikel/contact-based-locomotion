// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HostInput.h
 * @brief 输入到意图 / 权威的接线：相机系意图解析与一条常开发力授权。
 *
 * 这一层是**宿主侧**的，但刻意不依赖 SDL / glm / 窗口：它只吃"归一化后的移动轴 + 相机水平基底"，
 * 因此可以在无引擎的测试与基准里直接验算。谁把设备输入变成这两个量，是 Demo 侧（或真实引擎宿主）的事。
 */

#pragma once

#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Locomotion/ImpulseProfile.h>
#include <Cbl/Core/Locomotion/Intent.h>

#include <cstdint>

namespace Cbl::Host::Backend
{
    namespace Locomotion = Cbl::Kernel::Locomotion;

    /**
     * @brief 已归一化的移动意图输入。
     *
     * 轴的定义域与 @ref Locomotion::InputSnapshot 一致：[-1, 1]，模长 > 1 时由调用方或
     * @ref ResolveIntentFromAxes 归一。@c ForwardX/Y 与 @c RightX/Y 是**内核系**（Z 上）的
     * 水平基底，由调用方从相机或其它参照系算出（见 @c Demo 侧的 @c MakeKernelCameraBasis）。
     */
    struct HostMoveInput
    {
        /** 前后轴，+1 表示沿基底前向。 */
        double ForwardAxis{0.0};

        /** 左右轴，+1 表示沿基底右向。 */
        double RightAxis{0.0};

        /** 相机/参照系前向（水平、单位向量），内核系。 */
        double ForwardX{1.0};

        double ForwardY{0.0};

        /** 相机/参照系右向（水平、单位向量），内核系；应与前向正交。 */
        double RightX{0.0};

        double RightY{1.0};

        /** 冲刺档：同时抬高目标速率并点亮 Sprint 按键位。 */
        bool Sprint{false};

        /** 提交 tick 序号。 */
        std::uint64_t Tick{0U};
    };

    /** @return 由归一化输入折出的运动意图；方向已投影到水平面并单位化。 */
    [[nodiscard]] Locomotion::MotionIntent ResolveIntentFromAxes(const HostMoveInput& InInput) noexcept;

    /**
     * @brief 构造常开发力授权。
     *
     * @c GateKind::Always 表示该通道不受接触类别门控；@ref Locomotion::OwnerBudget::Own 要求
     * @c BudgetPRaw > 0，因此调用方必须给出本步的有效功率预算。
     */
    [[nodiscard]] Locomotion::AuthorityGrant MakeThrustGrant(double InPowerBudgetWatts,
                                                             double InSpeedLimitMps,
                                                             std::uint32_t InActId = 1U) noexcept;
}  // namespace Cbl::Host::Backend
