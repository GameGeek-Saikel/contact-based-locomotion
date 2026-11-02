// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HostInput.h
 * @brief 输入到意图 / 权威的接线：相机系意图解析与一条常开发力授权。
 *
 * 这一层是**宿主侧**的，但刻意不依赖 SDL / glm / 窗口：它只吃"已折出的移动轴 + 相机水平基底"，
 * 因此可以在无引擎的测试与基准里直接验算。谁把设备输入变成这两个量，是 Demo 侧（或真实引擎宿主）的事
 * （Demo 侧对应 @c MakeKernelCameraBasis，见 @c Demo/Apps/Demo/Core/DemoRunner.cpp）。
 *
 * 归一化口径照抄规范 §11.5 的实现清单：① 死区采用径向（Radial）；② 模长 > 1 时除以模长；
 * ③ 相机相对变换投影到水平面。顺序也是条款给出的顺序（死区 → 归一 → 参照系变换）。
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
     * @brief 径向死区半径（规范 §11.5 ①），单位与移动轴同刻度（[-1, 1] 域内）。
     *
     * 判定是**严格小于**：模长恰好等于阈值时保留（与内核 @c InputMerge 的径向死区同口径）。
     * 键盘轴只会取 0 / 1 / √2，因此本值只在模拟摇杆或脚本化的分数轴输入上真正生效。
     */
    inline constexpr double MoveAxisDeadZone{0.15};

    /** 数字移动键的集合；与设备 / 引擎无关，便于在无 SDL 的测试里直接验算。 */
    struct HostMoveKeys
    {
        bool Forward{false};

        bool Backward{false};

        bool Left{false};

        bool Right{false};
    };

    /** 由数字键折出的归一化移动轴，定义域 [-1, 1]；模长 > 1 由 @ref ResolveIntentFromAxes 归一。 */
    struct HostMoveAxes
    {
        /** 前后轴，+1 表示沿基底前向。 */
        double ForwardAxis{0.0};

        /** 左右轴，+1 表示沿基底右向。 */
        double RightAxis{0.0};
    };

    /**
     * @brief 数字键 → 移动轴：@c ForwardAxis = 前 − 后、@c RightAxis = 右 − 左。
     *
     * 反向键**自然抵消**（同时按下前与后得到 0），不需要额外的"互斥"分支：这是减法本身的定义。
     */
    [[nodiscard]] HostMoveAxes ResolveMoveAxes(const HostMoveKeys& InKeys) noexcept;

    /**
     * @brief 已归一化的移动意图输入。
     *
     * 轴的定义域与 @ref Locomotion::InputSnapshot 一致：[-1, 1]。@c ForwardX/Y 与 @c RightX/Y 是
     * **内核系**（Z 上）的水平基底，由调用方从相机或其它参照系算出（见 @c Demo 侧的
     * @c MakeKernelCameraBasis）。基底必须是单位、正交的水平向量：意图方向按
     * @c ForwardBasis·ForwardAxis + @c RightBasis·RightAxis 线性合成。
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

        /**
         * 当前选中的冲量档（走 / 冲刺）。
         *
         * @c MotionIntent::DesiredSpeedMps 直接取它的 @c VTargetMps——这是目标速率的**唯一真值源**
         * （规范 §8.1 的 @c v_target 字段），宿主不再另抄一份常数。为空时目标速率按 0 写出。
         */
        const Locomotion::ImpulseProfile* Profile{nullptr};

        /** 冲刺档：点亮 @c IntentButton::Sprint 按键位。 */
        bool Sprint{false};

        /** 提交 tick 序号。 */
        std::uint64_t Tick{0U};
    };

    /**
     * @brief 由归一化输入折出的运动意图；方向已投影到水平面。
     *
     * 处理顺序（规范 §11.5）：① 径向死区把过小的模长置零；② 模长 > 1 时归一；③ 用相机水平基底
     * 把轴映射成内核系方向。@c TurnRateRadPerSec 恒为 0（写入 @c MotionIntent{} 的默认值后
     * **不再赋值**）：v0 只接纯移动，转向通道留空（规范 §6.3 / §6.5）。
     */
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
