// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Equilibrium.h
 * @brief 静力接触均衡：在摩擦锥内求满足合力/合力矩平衡的逐点法向与摩擦载荷。
 *
 * 模型（Stage A 的静力半边）：
 *
 *     Σ (N_k n_k + t_k) = m g e_z
 *     Σ r_k × (N_k n_k + t_k) = 0
 *     N_k >= 0,  |t_k| <= mu_k N_k
 *     minimize Σ [w_n (N_k - N_k^0)^2 + w_t |t_k|^2]
 *
 * 单坡/平地退化为解析解；异质法线与 C >= 4 由同一个凸 QP 处理。求解器只算**静力载荷**，
 * 瞬态的法向入射吸收与切向相对速度修正仍由 SolvePassivePoint 负责；两者在报告中分开记账。
 *
 * 纯函数、定容、无分配。输入点必须已经按 ContactKey 升序排列；输出与输入顺序无关。
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Contacts/Budget.h>

namespace Cbl::Kernel::Contacts
{
    /** 均衡求解诊断位。 */
    enum class EquilibriumFlag : std::uint32_t
    {
        None = 0U,

        /** 没有可参与的点。 */
        NoContacts = 1U,

        /** 输入存在非有限值。 */
        NonFinite = 2U,

        /** 对偶迭代达到上限仍未满足力/力矩残差。 */
        NotConverged = 4U,

        /** 力/力矩目标在摩擦锥内不可行（例如坡度过陡）。 */
        Infeasible = 8U,
    };

    [[nodiscard]] constexpr bool HasEquilibriumFlag(std::uint32_t InFlags, EquilibriumFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /** 静力均衡输入。 */
    struct ContactEquilibriumInput
    {
        /** 参与点；只读取前 PointCount 个。 */
        const BudgetPoint* Points{nullptr};

        /** 参与点数，至多 MaxBudgetPoints。 */
        std::uint32_t PointCount{0U};

        /** 质心（力矩参考点），单位 m。 */
        double ComX{0.0};
        double ComY{0.0};
        double ComZ{0.0};

        /** 角色质量，单位 kg。 */
        double MassKilograms{0.0};

        /** 重力加速度，单位 m/s²；支持力目标为 +m·g·e_z。 */
        double Gravity{9.81};

        /** 参考 up 轴（不必归一化）；全零回退 +Z。 */
        double UpX{0.0};
        double UpY{0.0};
        double UpZ{0.0};

        /** 对偶迭代上限。 */
        std::uint32_t MaxIterations{1024U};

        /** 力/力矩残差容差，单位分别为 N 与 N·m。 */
        double Tolerance{1.0e-6};
    };

    /** 静力均衡结果；逐点力是**力**（N），不是冲量。 */
    struct ContactEquilibriumResult
    {
        /** 法向力，单位 N。 */
        double NormalForce[MaxBudgetPoints]{};

        /** 摩擦力的世界分量，单位 N。 */
        double FrictionForceX[MaxBudgetPoints]{};
        double FrictionForceY[MaxBudgetPoints]{};
        double FrictionForceZ[MaxBudgetPoints]{};

        /** 合力与绕质心合力矩，单位 N / N·m。 */
        double TotalForceX{0.0};
        double TotalForceY{0.0};
        double TotalForceZ{0.0};
        double TotalTorqueX{0.0};
        double TotalTorqueY{0.0};
        double TotalTorqueZ{0.0};

        /** 最终力/力矩残差（相对目标），单位 N / N·m。 */
        double ForceResidual{0.0};
        double TorqueResidual{0.0};

        /** 最大锥违反量，单位 N；0 表示全部在锥内。 */
        double ConeResidual{0.0};

        /** 实际迭代数。 */
        std::uint32_t Iterations{0U};

        /** @ref EquilibriumFlag 位掩码。 */
        std::uint32_t Flags{0U};
    };

    /**
     * @brief 求解静力接触均衡。
     *
     * @return 逐点法向/摩擦载荷、合力/合力矩、残差与诊断位。不可行/未收敛时仍返回当前最优点，
     *         调用方必须检查 Flags 后决定是否使用。
     */
    [[nodiscard]] ContactEquilibriumResult SolveContactEquilibrium(const ContactEquilibriumInput& InInput) noexcept;
}  // namespace Cbl::Kernel::Contacts
