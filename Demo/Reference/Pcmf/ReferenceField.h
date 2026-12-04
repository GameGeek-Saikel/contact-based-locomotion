// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReferenceField.h
 * @brief Reference biped field: procedural walk, jog, run, turn, and strafe primitives.
 *
 * This is demo/reference data, not part of the generic PCMF layer. The builder owns the
 * humanoid gait table and converts it into generic \c FieldPrimitiveData entries before
 * handing the field to \c Cbl::Pcmf::Field.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Field.h>
#include <Cbl/Animation/Pcmf/Skeleton.h>

namespace Cbl::PcmfReference
{
    namespace Pcmf = Cbl::Pcmf;

    /**
     * @brief Build the procedural reference field for \p InSkeleton.
     *
     * The 20 authored primitives cover walk, jog, run, stop, turn, and strafe families.
     * Phase-key count is clamped to [2, \c MaxFieldPhaseKeys].
     *
     * @param InSkeleton Bind skeleton the field poses are built for.
     * @param InSettings Top-k, softmax, and phase-key settings.
     * @param OutField Receives the built field; reset when the build fails.
     * @return true when the field is built.
     */
    [[nodiscard]] bool BuildReferenceField(const Pcmf::Skeleton& InSkeleton,
                                           const Pcmf::FieldSettings& InSettings,
                                           Pcmf::Field& OutField) noexcept;
}  // namespace Cbl::PcmfReference
