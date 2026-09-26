# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file test/CMakeLists.txt
# @brief 工程框架与 3D 测试场景的测试目标。

add_executable(CBLFrameworkTests
    framework/FrameworkSanityTest.cpp
)

cbl_apply_host_settings(CBLFrameworkTests)
cbl_link_googletest(CBLFrameworkTests)
