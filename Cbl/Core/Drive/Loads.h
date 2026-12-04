// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Loads.h
 * @brief Host contact budget -> per-limb drive loads.
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Contacts/Cone.h>
#include <Cbl/Core/Drive/Plant.h>

namespace Cbl::Kernel::Drive
{
    /** Probe-to-limb mapping plus the friction values that turn a contact budget into plant loads. */
    struct PlantLoadMapping
    {
        /** Contact budget of this tick; its points are already sorted by contact key. */
        const Contacts::ContactBudget* Budget{nullptr};

        /** Limb channel per probe index, 0..MaxLimbs-1; probes above the count are ignored. */
        const std::uint8_t* LimbOfProbe{nullptr};

        /** Length of @ref LimbOfProbe. */
        std::uint32_t ProbeCount{0U};

        /** Static friction coefficient of the active medium. */
        double MuStatic{1.0};

        /** Kinetic friction coefficient of the active medium. */
        double MuKinetic{1.0};

        /** Bit per limb: the plant slides this tick. */
        std::uint32_t SlidingMask{0U};

        /** Explicit padding. */
        std::uint32_t Reserved{0U};
    };

    /** @brief Aggregate the gate-open budget points into per-limb plant loads. */
    [[nodiscard]] bool BuildPlantLoads(const PlantLoadMapping& InMapping,
                                       Contacts::PlantLoad (&OutLoads)[MaxLimbs]) noexcept;
}  // namespace Cbl::Kernel::Drive
