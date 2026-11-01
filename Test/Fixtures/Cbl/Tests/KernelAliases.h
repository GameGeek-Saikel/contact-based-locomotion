// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file KernelAliases.h
 * @brief Cbl::Tests 到内核各子命名空间的别名。
 *
 * 开头的空命名空间声明是必须的：别名要求目标命名空间已声明，而本头文件会被放在内核头文件之前。
 */

#pragma once

namespace Cbl::Kernel::Contacts
{
}

namespace Cbl::Kernel::Coupling
{
}

namespace Cbl::Kernel::Data
{
}

namespace Cbl::Kernel::Ecs
{
}

namespace Cbl::Kernel::Locomotion
{
}

namespace Cbl::Kernel::Math
{
}

namespace Cbl::Kernel::Physics
{
}

namespace Cbl::Kernel::Replay
{
}

namespace Cbl::Kernel::Time
{
}

namespace Cbl::Tests
{
    namespace Contacts = Cbl::Kernel::Contacts;

    namespace Coupling = Cbl::Kernel::Coupling;

    namespace Data = Cbl::Kernel::Data;

    namespace Ecs = Cbl::Kernel::Ecs;

    namespace Locomotion = Cbl::Kernel::Locomotion;

    namespace Math = Cbl::Kernel::Math;

    namespace Physics = Cbl::Kernel::Physics;

    namespace Replay = Cbl::Kernel::Replay;

    namespace Time = Cbl::Kernel::Time;
}  // namespace Cbl::Tests
