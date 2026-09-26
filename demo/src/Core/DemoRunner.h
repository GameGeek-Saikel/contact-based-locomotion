// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file DemoRunner.h
// @brief 3D 测试场景的装配与主循环。

#pragma once

#include <Core/CommandLine.h>

#include <cstdint>

namespace Cbl::Demo::Core
{
/// 按命令行参数建立并运行测试场景。
///
/// @param InOptions 命令行参数。
/// @return 进程退出码；0 表示成功。
[[nodiscard]] int32_t RunDemo(const CommandLine& InOptions);
}  // namespace Cbl::Demo::Core
