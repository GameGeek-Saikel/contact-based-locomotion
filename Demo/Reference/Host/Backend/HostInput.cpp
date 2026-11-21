// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HostInput.cpp
 * @brief 输入到意图 / 权威的实现。
 */

#include <Demo/Reference/Host/Backend/HostInput.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Host::Backend
{
    HostMoveAxes ResolveMoveAxes(const HostMoveKeys& InKeys) noexcept
    {
        HostMoveAxes axes{};
        // 反向键相加即抵消：同时按下时两者相减为 0，不需要任何优先级分支。
        axes.ForwardAxis = (InKeys.Forward ? 1.0 : 0.0) - (InKeys.Backward ? 1.0 : 0.0);
        axes.RightAxis = (InKeys.Right ? 1.0 : 0.0) - (InKeys.Left ? 1.0 : 0.0);
        return axes;
    }

    Locomotion::MotionIntent ResolveIntentFromAxes(const HostMoveInput& InInput) noexcept
    {
        Locomotion::MotionIntent intent{};

        intent.TimestampTicks = InInput.Tick;
        intent.Source = static_cast<std::uint8_t>(Locomotion::IntentSource::Player);
        intent.Priority = Locomotion::IntentPriorityNormal;
        intent.Buttons = InInput.Sprint ? Locomotion::WithIntentButton(0U, Locomotion::IntentButton::Sprint) : 0U;
        // 目标速率的唯一真值源是所选档位的 v_target（规范 §8.1）：宿主不再内联 3.2 / 6.0 这类常数。
        if (InInput.Profile != nullptr)
        {
            intent.DesiredSpeedMps = InInput.Profile->VTargetMps;
        }

        // 规范 §11.5 ①：径向死区。判定取"严格小于"（与内核 InputMerge 同口径），
        // 非有限（NaN）也走这条零分支，不会把噪声带进方向。
        const double axisMagnitude{
            std::sqrt((InInput.ForwardAxis * InInput.ForwardAxis) + (InInput.RightAxis * InInput.RightAxis))};
        if (!(axisMagnitude >= MoveAxisDeadZone))
        {
            // DesiredDir 保持零向量 = "无方向意图"（规范 §11.1：意图是归一化后的数据）。
            return intent;
        }

        // 规范 §11.5 ②：模长 > 1 时除以模长（对角不加速）；≤ 1 的分数幅值按原样保留。
        double forwardAxis{InInput.ForwardAxis};
        double rightAxis{InInput.RightAxis};
        if (axisMagnitude > 1.0)
        {
            forwardAxis /= axisMagnitude;
            rightAxis /= axisMagnitude;
        }

        // 规范 §11.5 ③：相机相对变换——把移动轴投影到内核系水平基底上。
        intent.DesiredDirX = (InInput.ForwardX * forwardAxis) + (InInput.RightX * rightAxis);
        intent.DesiredDirY = (InInput.ForwardY * forwardAxis) + (InInput.RightY * rightAxis);
        intent.DesiredDirZ = 0.0;

        // TurnRateRadPerSec 保持 MotionIntent{} 的默认 0：v0 不接转向（规范 §6.3 / §6.5）。
        return intent;
    }

    Locomotion::AuthorityGrant MakeThrustGrant(double InPowerBudgetWatts,
                                               double InSpeedLimitMps,
                                               std::uint32_t InActId) noexcept
    {
        Locomotion::AuthorityGrant grant{};
        grant.ActId = (InActId == 0U) ? 1U : InActId;
        grant.Priority = Locomotion::PriorityNormal;
        grant.Gate = Locomotion::GateKind::Always;
        grant.Accumulate = Locomotion::AccumulateMode::Override;
        grant.BudgetScope = Locomotion::OwnerBudget::Own;
        grant.BudgetPRaw = Locomotion::QuantizePowerRaw(InPowerBudgetWatts > 0.0 ? InPowerBudgetWatts : 0.0);
        grant.VMaxRaw = Locomotion::QuantizeVMaxRaw(InSpeedLimitMps > 0.0 ? InSpeedLimitMps : 0.0);
        return grant;
    }
}  // namespace Cbl::Host::Backend
