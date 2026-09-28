// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file main.cpp
 * @brief 3D 测试场景 Demo 的入口。
 *
 * 装配与主循环在 Core/DemoRunner 中；命令行解析在 Core/CommandLine 中。
 */

#include <Core/CommandLine.h>
#include <Core/DemoRunner.h>

int main(int argc, char** argv)
{
    Cbl::Demo::Core::CommandLine Options{};
    if (!Cbl::Demo::Core::ParseCommandLine(argc, argv, Options))
    {
        return 0;
    }

    return Cbl::Demo::Core::RunDemo(Options);
}
