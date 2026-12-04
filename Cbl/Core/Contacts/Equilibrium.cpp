// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Equilibrium.cpp
 * @brief 静力接触均衡的对偶投影梯度实现。
 */

#include <Cbl/Core/Contacts/Equilibrium.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace
{
    using Cbl::Kernel::Contacts::BudgetPoint;
    using Cbl::Kernel::Contacts::ContactEquilibriumInput;
    using Cbl::Kernel::Contacts::ContactEquilibriumResult;
    using Cbl::Kernel::Contacts::EquilibriumFlag;
    using Cbl::Kernel::Contacts::MaxBudgetPoints;
    using Cbl::Kernel::Contacts::NormalQuantum;

    struct Vec3
    {
        double X{0.0};
        double Y{0.0};
        double Z{0.0};
    };

    [[nodiscard]] Vec3 Cross(const Vec3& InLeft, const Vec3& InRight) noexcept
    {
        return Vec3{InLeft.Y * InRight.Z - InLeft.Z * InRight.Y,
                    InLeft.Z * InRight.X - InLeft.X * InRight.Z,
                    InLeft.X * InRight.Y - InLeft.Y * InRight.X};
    }

    /**
     * @brief 左手叉积：L 帧里的物理伪向量（力矩）。
     *
     * 内核是左手系，标准代数叉积给的是物理叉积的相反数；力矩必须用这一份。
     */
    [[nodiscard]] Vec3 CrossPhysical(const Vec3& InLeft, const Vec3& InRight) noexcept
    {
        return Vec3{InLeft.Z * InRight.Y - InLeft.Y * InRight.Z,
                    InLeft.X * InRight.Z - InLeft.Z * InRight.X,
                    InLeft.Y * InRight.X - InLeft.X * InRight.Y};
    }

    [[nodiscard]] double Dot(const Vec3& InLeft, const Vec3& InRight) noexcept
    {
        return InLeft.X * InRight.X + InLeft.Y * InRight.Y + InLeft.Z * InRight.Z;
    }

    [[nodiscard]] bool Normalize(Vec3& InOutValue) noexcept
    {
        const double length{std::sqrt(Dot(InOutValue, InOutValue))};
        if (!(length > 1.0e-12) || !std::isfinite(length))
        {
            return false;
        }
        InOutValue.X /= length;
        InOutValue.Y /= length;
        InOutValue.Z /= length;
        return true;
    }

    [[nodiscard]] bool IsFinite(double InValue) noexcept
    {
        return std::isfinite(InValue);
    }

    /** @brief 二阶锥 K = {(n,u1,u2) : n >= 0, sqrt(u1²+u2²) <= n} 的闭式投影。 */
    void ProjectCone(double& InOutNormal, double& InOutU1, double& InOutU2) noexcept
    {
        const double radial{std::sqrt((InOutU1 * InOutU1) + (InOutU2 * InOutU2))};
        if (InOutNormal >= radial)
        {
            return;
        }
        if (InOutNormal <= -radial)
        {
            InOutNormal = 0.0;
            InOutU1 = 0.0;
            InOutU2 = 0.0;
            return;
        }
        const double projectedNormal{0.5 * (InOutNormal + radial)};
        const double scale{(radial > 0.0) ? (projectedNormal / radial) : 0.0};
        InOutNormal = projectedNormal;
        InOutU1 *= scale;
        InOutU2 *= scale;
    }

    struct ContactData
    {
        std::uint32_t SourceIndex{0U};
        Vec3 Normal{};
        Vec3 Arm{};
        Vec3 Tangent1{};
        Vec3 Tangent2{};
        double Mu1{0.0};
        double Mu2{0.0};
        double BaselineNormal{0.0};
        double ColumnNormal[6]{};
        double ColumnTangent1[6]{};
        double ColumnTangent2[6]{};
    };

    [[nodiscard]] double Dot6(const double (&InLeft)[6], const double (&InRight)[6]) noexcept
    {
        double value{0.0};
        for (int index = 0; index < 6; ++index)
        {
            value += InLeft[index] * InRight[index];
        }
        return value;
    }

    void BuildColumn(const Vec3& InForce, const Vec3& InArm, double (&OutColumn)[6]) noexcept
    {
        OutColumn[0] = InForce.X;
        OutColumn[1] = InForce.Y;
        OutColumn[2] = InForce.Z;
        const Vec3 torque{CrossPhysical(InArm, InForce)};
        OutColumn[3] = torque.X;
        OutColumn[4] = torque.Y;
        OutColumn[5] = torque.Z;
    }

    [[nodiscard]] bool BuildContact(const BudgetPoint& InPoint,
                                    const Vec3& InUp,
                                    double InMassKilograms,
                                    double InGravity,
                                    std::uint32_t InParticipantCount,
                                    ContactData& OutContact) noexcept
    {
        const Vec3 normal{static_cast<double>(InPoint.NormalX) * NormalQuantum,
                          static_cast<double>(InPoint.NormalY) * NormalQuantum,
                          static_cast<double>(InPoint.NormalZ) * NormalQuantum};
        if (!Normalize(OutContact.Normal = normal))
        {
            return false;
        }

        OutContact.Arm = Vec3{static_cast<double>(InPoint.PointX) * (1.0 / 16777216.0),
                              static_cast<double>(InPoint.PointY) * (1.0 / 16777216.0),
                              static_cast<double>(InPoint.PointZ) * (1.0 / 16777216.0)};

        const double cosine{std::clamp(Dot(OutContact.Normal, InUp), 0.0, 1.0)};
        OutContact.BaselineNormal =
            (InParticipantCount > 0U) ? (InMassKilograms * InGravity * cosine / static_cast<double>(InParticipantCount))
                                      : 0.0;
        if (!std::isfinite(OutContact.BaselineNormal) || (OutContact.BaselineNormal < 0.0))
        {
            OutContact.BaselineNormal = 0.0;
        }

        OutContact.Mu1 = static_cast<double>(InPoint.FrictionRaw) * NormalQuantum;
        OutContact.Mu2 = (InPoint.FrictionSecondaryRaw != 0U)
                             ? (static_cast<double>(InPoint.FrictionSecondaryRaw) * NormalQuantum)
                             : OutContact.Mu1;
        if (!std::isfinite(OutContact.Mu1) || (OutContact.Mu1 < 0.0))
        {
            OutContact.Mu1 = 0.0;
        }
        if (!std::isfinite(OutContact.Mu2) || (OutContact.Mu2 < 0.0))
        {
            OutContact.Mu2 = OutContact.Mu1;
        }

        // 主轴：优先用宿主给出的 grain axis 在切平面的投影；否则用最小分量轴构造。
        const Vec3 grain{static_cast<double>(InPoint.GrainAxisX),
                         static_cast<double>(InPoint.GrainAxisY),
                         static_cast<double>(InPoint.GrainAxisZ)};
        Vec3 tangent{grain.X - (Dot(grain, OutContact.Normal) * OutContact.Normal.X),
                     grain.Y - (Dot(grain, OutContact.Normal) * OutContact.Normal.Y),
                     grain.Z - (Dot(grain, OutContact.Normal) * OutContact.Normal.Z)};
        if (!Normalize(tangent))
        {
            const double ax{std::fabs(OutContact.Normal.X)};
            const double ay{std::fabs(OutContact.Normal.Y)};
            const double az{std::fabs(OutContact.Normal.Z)};
            const Vec3 axis{(ax <= ay && ax <= az) ? 1.0 : 0.0,
                            (ax > ay && ay <= az) ? 1.0 : 0.0,
                            (ax > az && ay > az) ? 1.0 : 0.0};
            tangent = Cross(OutContact.Normal, axis);
            if (!Normalize(tangent))
            {
                tangent = Cross(OutContact.Normal, Vec3{0.0, 0.0, 1.0});
                if (!Normalize(tangent))
                {
                    return false;
                }
            }
        }
        OutContact.Tangent1 = tangent;
        OutContact.Tangent2 = Cross(OutContact.Normal, tangent);

        BuildColumn(OutContact.Normal, OutContact.Arm, OutContact.ColumnNormal);
        BuildColumn(Vec3{OutContact.Mu1 * tangent.X, OutContact.Mu1 * tangent.Y, OutContact.Mu1 * tangent.Z},
                    OutContact.Arm,
                    OutContact.ColumnTangent1);
        const Vec3 secondary{OutContact.Mu2 * OutContact.Tangent2.X,
                             OutContact.Mu2 * OutContact.Tangent2.Y,
                             OutContact.Mu2 * OutContact.Tangent2.Z};
        BuildColumn(secondary, OutContact.Arm, OutContact.ColumnTangent2);
        return true;
    }

    /** @brief 在 y 处的对偶（锥投影后）和残差。 */
    [[nodiscard]] double Evaluate(const ContactData* InContacts,
                                  std::uint32_t InCount,
                                  const double (&InTarget)[6],
                                  const double (&InY)[6],
                                  ContactEquilibriumResult* OutResult,
                                  double* OutConeResidual) noexcept
    {
        double totalForce[3]{0.0, 0.0, 0.0};
        double totalTorque[3]{0.0, 0.0, 0.0};
        double coneResidual{0.0};
        for (std::uint32_t index = 0U; index < InCount; ++index)
        {
            const ContactData& contact{InContacts[index]};
            double normal{contact.BaselineNormal - Dot6(contact.ColumnNormal, InY)};
            double u1{-Dot6(contact.ColumnTangent1, InY)};
            double u2{-Dot6(contact.ColumnTangent2, InY)};
            ProjectCone(normal, u1, u2);
            const double radial{std::sqrt((u1 * u1) + (u2 * u2))};
            coneResidual = std::max(coneResidual, radial - normal);

            const Vec3 friction{contact.Tangent1.X * contact.Mu1 * u1 + contact.Tangent2.X * contact.Mu2 * u2,
                                contact.Tangent1.Y * contact.Mu1 * u1 + contact.Tangent2.Y * contact.Mu2 * u2,
                                contact.Tangent1.Z * contact.Mu1 * u1 + contact.Tangent2.Z * contact.Mu2 * u2};
            const Vec3 force{contact.Normal.X * normal + friction.X,
                             contact.Normal.Y * normal + friction.Y,
                             contact.Normal.Z * normal + friction.Z};
            totalForce[0] += force.X;
            totalForce[1] += force.Y;
            totalForce[2] += force.Z;
            const Vec3 torque{CrossPhysical(contact.Arm, force)};
            totalTorque[0] += torque.X;
            totalTorque[1] += torque.Y;
            totalTorque[2] += torque.Z;

            if (OutResult != nullptr)
            {
                const std::uint32_t slot{contact.SourceIndex};
                OutResult->NormalForce[slot] = normal;
                OutResult->FrictionForceX[slot] = friction.X;
                OutResult->FrictionForceY[slot] = friction.Y;
                OutResult->FrictionForceZ[slot] = friction.Z;
            }
        }

        double residual[6]{InTarget[0] - totalForce[0],
                           InTarget[1] - totalForce[1],
                           InTarget[2] - totalForce[2],
                           InTarget[3] - totalTorque[0],
                           InTarget[4] - totalTorque[1],
                           InTarget[5] - totalTorque[2]};
        double forceResidual{0.0};
        double torqueResidual{0.0};
        for (int index = 0; index < 6; ++index)
        {
            if (!std::isfinite(residual[index]))
            {
                forceResidual = std::numeric_limits<double>::infinity();
                torqueResidual = std::numeric_limits<double>::infinity();
                break;
            }
            if (index < 3)
            {
                forceResidual = std::max(forceResidual, std::fabs(residual[index]));
            }
            else
            {
                torqueResidual = std::max(torqueResidual, std::fabs(residual[index]));
            }
        }
        const double maxResidual{std::max(forceResidual, torqueResidual)};
        if (OutConeResidual != nullptr)
        {
            *OutConeResidual = coneResidual;
        }
        if (OutResult != nullptr)
        {
            OutResult->TotalForceX = totalForce[0];
            OutResult->TotalForceY = totalForce[1];
            OutResult->TotalForceZ = totalForce[2];
            OutResult->TotalTorqueX = totalTorque[0];
            OutResult->TotalTorqueY = totalTorque[1];
            OutResult->TotalTorqueZ = totalTorque[2];
            OutResult->ForceResidual = forceResidual;
            OutResult->TorqueResidual = torqueResidual;
            OutResult->ConeResidual = coneResidual;
        }
        return maxResidual;
    }
}  // namespace

namespace Cbl::Kernel::Contacts
{
    ContactEquilibriumResult SolveContactEquilibrium(const ContactEquilibriumInput& InInput) noexcept
    {
        ContactEquilibriumResult result{};
        result.Flags = static_cast<std::uint32_t>(EquilibriumFlag::None);

        if ((InInput.Points == nullptr) || (InInput.PointCount == 0U))
        {
            result.Flags |= static_cast<std::uint32_t>(EquilibriumFlag::NoContacts);
            return result;
        }

        const std::uint32_t count{InInput.PointCount < MaxBudgetPoints ? InInput.PointCount : MaxBudgetPoints};
        if (!IsFinite(InInput.MassKilograms) || !IsFinite(InInput.Gravity) || !IsFinite(InInput.ComX) ||
            !IsFinite(InInput.ComY) || !IsFinite(InInput.ComZ) || !std::isgreater(InInput.MassKilograms, 0.0))
        {
            result.Flags |= static_cast<std::uint32_t>(EquilibriumFlag::NonFinite);
            return result;
        }

        Vec3 up{InInput.UpX, InInput.UpY, InInput.UpZ};
        if (!Normalize(up))
        {
            up = Vec3{0.0, 0.0, 1.0};
        }

        std::uint32_t activeCount{0U};
        for (std::uint32_t index = 0U; index < count; ++index)
        {
            if (InInput.Points[index].GateOpen != 0U)
            {
                ++activeCount;
            }
        }

        ContactData contacts[MaxBudgetPoints]{};
        std::uint32_t used{0U};
        for (std::uint32_t index = 0U; index < count; ++index)
        {
            const BudgetPoint& point{InInput.Points[index]};
            if (point.GateOpen == 0U)
            {
                continue;
            }
            ContactData& contact{contacts[used]};
            if (BuildContact(point, up, InInput.MassKilograms, InInput.Gravity, activeCount, contact))
            {
                contact.SourceIndex = index;
                contact.Arm.X -= InInput.ComX;
                contact.Arm.Y -= InInput.ComY;
                contact.Arm.Z -= InInput.ComZ;
                // Arm 变化后力矩列必须重算。
                BuildColumn(contact.Normal, contact.Arm, contact.ColumnNormal);
                const Vec3 tangent1{contact.Mu1 * contact.Tangent1.X,
                                    contact.Mu1 * contact.Tangent1.Y,
                                    contact.Mu1 * contact.Tangent1.Z};
                const Vec3 tangent2{contact.Mu2 * contact.Tangent2.X,
                                    contact.Mu2 * contact.Tangent2.Y,
                                    contact.Mu2 * contact.Tangent2.Z};
                BuildColumn(tangent1, contact.Arm, contact.ColumnTangent1);
                BuildColumn(tangent2, contact.Arm, contact.ColumnTangent2);
                ++used;
            }
        }

        if (used == 0U)
        {
            result.Flags |= static_cast<std::uint32_t>(EquilibriumFlag::NoContacts);
            return result;
        }

        // 对偶 Hessian 的迹/幂迭代给出步长上界；alpha = 0.9 / L 保证投影梯度稳定。
        double gram[6][6]{};
        for (std::uint32_t index = 0U; index < used; ++index)
        {
            const ContactData& contact{contacts[index]};
            const double* columns[3]{contact.ColumnNormal, contact.ColumnTangent1, contact.ColumnTangent2};
            for (const double* column : columns)
            {
                for (int row = 0; row < 6; ++row)
                {
                    for (int columnIndex = 0; columnIndex < 6; ++columnIndex)
                    {
                        gram[row][columnIndex] += column[row] * column[columnIndex];
                    }
                }
            }
        }

        // 用迹作为最大特征值的上界：幂迭代若初值恰好与主特征向量正交会低估 L，
        // 投影梯度就可能发散。迹上界更保守，但保证 alpha < 1/L；代价只是多迭代。
        double eigenvalue{0.0};
        for (int index = 0; index < 6; ++index)
        {
            eigenvalue += gram[index][index];
        }

        if (!(eigenvalue > 1.0e-12) || !std::isfinite(eigenvalue))
        {
            result.Flags |= static_cast<std::uint32_t>(EquilibriumFlag::Infeasible);
            return result;
        }

        const double target[6]{0.0, 0.0, InInput.MassKilograms * InInput.Gravity, 0.0, 0.0, 0.0};
        const double alpha{1.0 / eigenvalue};
        const double tolerance{(std::isfinite(InInput.Tolerance) && (InInput.Tolerance > 0.0)) ? InInput.Tolerance
                                                                                               : 1.0e-6};

        double lambda[6]{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        double previous[6]{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        double residual{1.0e300};
        std::uint32_t iterations{0U};
        const std::uint32_t maxIterations{InInput.MaxIterations > 0U ? InInput.MaxIterations : 1024U};
        for (std::uint32_t iteration = 0U; iteration < maxIterations; ++iteration)
        {
            ++iterations;
            const double momentum{
                (iteration == 0U) ? 0.0 : (static_cast<double>(iteration) / static_cast<double>(iteration + 3U))};
            double y[6]{};
            for (int index = 0; index < 6; ++index)
            {
                y[index] = lambda[index] + (momentum * (lambda[index] - previous[index]));
            }

            ContactEquilibriumResult scratch{};
            residual = Evaluate(contacts, used, target, y, &scratch, nullptr);
            const double current[6]{scratch.TotalForceX,
                                    scratch.TotalForceY,
                                    scratch.TotalForceZ,
                                    scratch.TotalTorqueX,
                                    scratch.TotalTorqueY,
                                    scratch.TotalTorqueZ};
            for (int index = 0; index < 6; ++index)
            {
                previous[index] = lambda[index];
                // 对偶是**最大化**：q 的梯度是 A·x − b，不是 b − A·x。
                lambda[index] = y[index] + alpha * (current[index] - target[index]);
            }
            if (!std::isfinite(residual) || (residual <= tolerance))
            {
                break;
            }
        }

        double coneResidual{0.0};
        residual = Evaluate(contacts, used, target, lambda, &result, &coneResidual);
        result.Iterations = iterations;
        result.ConeResidual = coneResidual;
        if (!std::isfinite(residual) || !std::isfinite(coneResidual))
        {
            result.Flags |= static_cast<std::uint32_t>(EquilibriumFlag::NonFinite);
        }
        else if (residual > tolerance)
        {
            result.Flags |= static_cast<std::uint32_t>(EquilibriumFlag::NotConverged);
        }
        if (coneResidual > tolerance)
        {
            result.Flags |= static_cast<std::uint32_t>(EquilibriumFlag::Infeasible);
        }
        return result;
    }
}  // namespace Cbl::Kernel::Contacts
