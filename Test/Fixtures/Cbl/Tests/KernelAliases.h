// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file KernelAliases.h
 * @brief 测试命名空间 Cbl::Tests 到内核各子命名空间的别名。
 *
 * 测试不属于内核（Cbl::Tests 与 Cbl::Kernel 平行），因此内核类型在测试里必须写全限定名。
 * 内核类型在测试里出现频率极高，写全限定名会让断言行被命名空间淹没，所以这里把内核的
 * 子命名空间逐个取短名。别名只作用于测试侧，不改变内核的任何声明。
 *
 * 这些别名同时也是命名空间边界的显式记录：测试文件里出现的 @c Physics:: 一定是
 * @c Cbl::Kernel::Physics，不会因为包含顺序而解析到别的东西。
 *
 * 为什么先写一组空命名空间：别名要求目标命名空间**已经声明**，而本头文件会被放在内核
 * 头文件之前（这样它不依赖任何包含顺序）。空声明只是把命名空间开出来，真正的声明由内核
 * 头文件在后面补上——命名空间可重开，语义不变。
 */

#pragma once

namespace Cbl::Kernel::Contacts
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
    /** 内核接触与求解层。 */
    namespace Contacts = Cbl::Kernel::Contacts;

    /** 内核 ECS 契约层。 */
    namespace Ecs = Cbl::Kernel::Ecs;

    /** 内核授权与仲裁层。 */
    namespace Locomotion = Cbl::Kernel::Locomotion;

    /** 内核定量数学层。 */
    namespace Math = Cbl::Kernel::Math;

    /** 内核物理积分层。 */
    namespace Physics = Cbl::Kernel::Physics;

    /** 内核回放与哈希层。 */
    namespace Replay = Cbl::Kernel::Replay;

    /** 内核时间与调度层。 */
    namespace Time = Cbl::Kernel::Time;
}  // namespace Cbl::Tests
