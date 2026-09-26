// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DemoRunner.h
 * @brief 3D 测试场景的装配与主循环。
 */

#pragma once

#include <Core/CommandLine.h>

#include <cstdint>

namespace Cbl::Demo::Core
{
    /**
     * 按命令行参数建立并运行测试场景。
     *
     * @param InOptions 命令行参数。
     * @return 进程退出码；0 表示成功。
     */
    [[nodiscard]] int32_t RunDemo(const CommandLine& InOptions);
}  // namespace Cbl::Demo::Core
