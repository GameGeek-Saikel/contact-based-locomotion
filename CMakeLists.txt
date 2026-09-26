# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file CMakeLists.txt
# @brief CBL 顶层构建脚本：工程框架、测试与 3D 测试场景。
#
# 当前阶段只搭工程框架与测试所需的 3D 场景，locomotion 内核尚未实现。

cmake_minimum_required(VERSION 3.24)

project(CBL
    VERSION 0.1.0
    DESCRIPTION "Contact-Based Locomotion (engine-agnostic core + 3D test scene)"
    HOMEPAGE_URL "https://github.com/Saikel-Orado-Liu/contact-based-locomotion"
    LANGUAGES C CXX
)

# ===== 全局语言设置 =====
# 手册 2.1：以 ISO/IEC 14882:2020（C++20）为准，禁用编译器扩展，不使用 Modules。
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "构建类型" FORCE)
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

# ===== 选项 =====
option(CBL_WARNINGS_AS_ERRORS "把编译器警告视为错误（手册 8.8）" ON)
option(CBL_DISABLE_EXCEPTIONS "在库目标上关闭 C++ 异常（手册 5.1）" ON)
option(CBL_BUILD_TESTS "构建测试" ON)
option(CBL_BUILD_DEMO "构建 3D 测试场景 Demo" ON)
option(CBL_CHECK_HEADER_SELF_CONTAINMENT
    "为每个头文件生成只包含它的探针源文件并编译（手册 2.2.1）" OFF)

# ===== 第三方依赖地址 =====
# 默认使用 HTTPS；受限网络下可用 scripts/build.ps1 -SshGit 切到 SSH 地址。
set(CBL_GOOGLETEST_REPOSITORY "https://github.com/google/googletest.git" CACHE STRING "GoogleTest 仓库地址")
set(CBL_GOOGLETEST_TAG "v1.18.0" CACHE STRING "GoogleTest 版本标签")
set(CBL_SDL3_REPOSITORY "https://github.com/libsdl-org/SDL.git" CACHE STRING "SDL3 仓库地址")
set(CBL_SDL3_TAG "release-3.4.16" CACHE STRING "SDL3 版本标签")
set(CBL_GLM_REPOSITORY "https://github.com/g-truc/glm.git" CACHE STRING "glm 仓库地址")
set(CBL_GLM_TAG "1.0.3" CACHE STRING "glm 版本标签")
set(CBL_STB_REPOSITORY "https://github.com/nothings/stb.git" CACHE STRING "stb 仓库地址")
set(CBL_STB_TAG "2c980bb59875b0d32144a71867fbdebb2f77cd20" CACHE STRING "stb 提交")
set(CBL_IMGUI_REPOSITORY "https://github.com/ocornut/imgui.git" CACHE STRING "Dear ImGui 仓库地址")
set(CBL_IMGUI_TAG "v1.92.9b" CACHE STRING "Dear ImGui 版本标签")
set(CBL_CGLTF_REPOSITORY "https://github.com/jkuhlmann/cgltf.git" CACHE STRING "cgltf 仓库地址")
set(CBL_CGLTF_TAG "v1.15" CACHE STRING "cgltf 版本标签")

# 手册 5.1：库目标不使用 C++ 异常。此处移除平台默认的 /EHsc，改由各目标显式声明异常模型，
# 既让库真正关闭异常，又避免 /EHsc 与 /EHs-c- 并存时产生 D9025 覆盖警告。
if(MSVC AND CBL_DISABLE_EXCEPTIONS)
    string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
endif()

include(CBLHelpers)

if(CBL_BUILD_TESTS)
    enable_testing()
    add_subdirectory(test)
endif()

if(CBL_BUILD_DEMO)
    add_subdirectory(demo)
endif()
