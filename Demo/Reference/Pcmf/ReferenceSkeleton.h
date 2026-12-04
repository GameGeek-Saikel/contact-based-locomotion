// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReferenceSkeleton.h
 * @brief Reference biped skeleton for the PCMF preview and its tests.
 *
 * This is demo/reference data, not part of the generic PCMF layer. The bind layout is
 * authored for the PcmfLab preview; a product host supplies its own skeleton instead.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Skeleton.h>

namespace Cbl::PcmfReference
{
    namespace Pcmf = Cbl::Pcmf;

    /**
     * @brief Build the neutral biped reference skeleton.
     *
     * @return An 18-joint, 2-limb skeleton in the kernel frame (X/Y horizontal, Z up).
     */
    [[nodiscard]] Pcmf::Skeleton MakeReferenceSkeleton() noexcept;
}  // namespace Cbl::PcmfReference
