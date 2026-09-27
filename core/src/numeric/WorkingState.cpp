// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file WorkingState.cpp
 * @brief 工位层的非内联实现。
 */

#include <cbl/numeric/WorkingState.h>

#include <cmath>

namespace Cbl::Kernel::Numeric
{
    double GetSpeed(const WorkingState& InWorking) noexcept
    {
        return std::sqrt((InWorking.VelocityX * InWorking.VelocityX) + (InWorking.VelocityY * InWorking.VelocityY) +
                         (InWorking.VelocityZ * InWorking.VelocityZ));
    }
}  // namespace Cbl::Kernel::Numeric
