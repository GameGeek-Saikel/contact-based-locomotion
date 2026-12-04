// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

#include <Cbl/Core/Drive/Loads.h>

#include <algorithm>
#include <cmath>

namespace Cbl::Kernel::Drive
{
    bool BuildPlantLoads(const PlantLoadMapping& InMapping, Contacts::PlantLoad (&OutLoads)[MaxLimbs]) noexcept
    {
        for (Contacts::PlantLoad& load : OutLoads)
        {
            load = Contacts::PlantLoad{};
        }
        if (InMapping.Budget == nullptr || InMapping.LimbOfProbe == nullptr || InMapping.ProbeCount == 0U)
        {
            return false;
        }
        bool anyLoaded{false};
        const Contacts::ContactBudget& budget{*InMapping.Budget};
        const std::uint32_t pointCount{std::min(budget.PointCount, Contacts::MaxBudgetPoints)};
        for (std::uint32_t index{0U}; index < pointCount; ++index)
        {
            const Contacts::BudgetPoint& point{budget.Points[index]};
            if (point.GateOpen == 0U)
            {
                continue;
            }
            const std::uint32_t probe{point.Key.ProbeIndex};
            if (probe >= InMapping.ProbeCount)
            {
                continue;
            }
            const std::uint32_t limb{InMapping.LimbOfProbe[probe]};
            if (limb >= MaxLimbs)
            {
                continue;
            }
            OutLoads[limb].NormalSumNewtons += static_cast<double>(point.NormalForceRaw) * Contacts::ForceQuantum;
            OutLoads[limb].Loaded = 1U;
            anyLoaded = true;
        }
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            OutLoads[limb].MuStatic = std::max(0.0, InMapping.MuStatic);
            OutLoads[limb].MuKinetic = std::max(0.0, InMapping.MuKinetic);
            OutLoads[limb].Sliding = ((InMapping.SlidingMask >> limb) & 1U) != 0U ? 1U : 0U;
        }
        return anyLoaded;
    }
}  // namespace Cbl::Kernel::Drive
