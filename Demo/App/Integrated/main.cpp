// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file main.cpp
 * @brief 3D 测试场景 Demo 的入口。
 */

#include <Integrated/Core/CommandLine.h>
#include <Integrated/Core/DemoRunner.h>

namespace Cbl::Demo
{
    int RunIntegrated(int argc, char** argv)
    {
        Cbl::Demo::Core::CommandLine Options{};
        if (!Cbl::Demo::Core::ParseCommandLine(argc, argv, Options))
        {
            return 0;
        }

        return Cbl::Demo::Core::RunDemo(Options);
    }
}  // namespace Cbl::Demo
