# Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
#
# @file test/CMakeLists.txt
# @brief 工程框架与 3D 测试场景的测试目标。

add_executable(CBLFrameworkTests
    framework/FrameworkSanityTest.cpp
)

cbl_apply_host_settings(CBLFrameworkTests)
cbl_link_googletest(CBLFrameworkTests)
