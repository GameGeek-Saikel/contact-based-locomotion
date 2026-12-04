# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file CMakeLists.txt
# @brief CBL 顶层构建脚本：内核、动画运行时、测试与 3D 测试场景。
#
# 源码根即本文件所在目录；Build/ 只放构建辅助与生成物。

# 3.24 是本工程对外声明的工具链下限（README 同口径），也是 CMakePresets.json 的 schema 版本下限：
# presets 固定用 schema 版本 5（CMake 3.24 起支持），不用需要 CMake 3.25 的版本 6，
# 两者一起改动才能保证声明的下限诚实。
cmake_minimum_required(VERSION 3.24)

project(CBL
    VERSION 0.1.0
    DESCRIPTION "Contact-Based Locomotion (engine-agnostic core + 3D test scene)"
    HOMEPAGE_URL "https://github.com/GameGeek-Saikel/contact-based-locomotion"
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

# 顶层 CMakeLists 位于仓库根（CMake 的约定：源码根 = 顶层项目文件所在目录）。
# Build/ 存放构建系统辅助（CMake 模块、包模板、脚本）与全部生成物。
# 函数体里的 CMAKE_CURRENT_LIST_DIR 指向调用方，因此这里显式给出 CBL_BUILD_DIR，
# 避免在 Cbl/ 里调用 helper 时被解析成 Cbl/。
set(CBL_BUILD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Build")

list(APPEND CMAKE_MODULE_PATH "${CBL_BUILD_DIR}/CMake")

# ===== 选项 =====
option(CBL_WARNINGS_AS_ERRORS "把编译器警告视为错误（手册 8.8）" ON)
option(CBL_DISABLE_EXCEPTIONS "在库目标上关闭 C++ 异常（手册 5.1）" ON)
option(CBL_BUILD_TESTS "构建测试" ON)
option(CBL_GTEST_PER_CASE "把每个 GoogleTest 用例注册成独立 CTest 项（默认每个测试目标一项）" OFF)
option(CBL_BUILD_DEMO "构建 3D 测试场景 Demo" ON)
option(CBL_CHECK_HEADER_SELF_CONTAINMENT
    "为每个头文件生成只包含它的探针源文件并编译（手册 2.2.1）" OFF)
option(CBL_BUILD_KERNEL "构建引擎无关内核库（CBLKernel）" ON)
option(CBL_BUILD_ANIMATION "构建引擎无关动画运行时（CBLAnimation）" ON)
option(CBL_BUILD_PCMF "构建 Cbl 库内的物理耦合运动场（PCMF）" ON)
option(CBL_BUILD_BENCH "构建内核微基准（CBLKernelBench，需要 CBL_BUILD_KERNEL）" OFF)
option(CBL_BUILD_PHYSICS_LAB "构建纯物理 headless 测试 Demo（需要 CBL_BUILD_KERNEL）" ON)
option(CBL_INSTALL "导出 CBL 的 CMake 包配置，供宿主 find_package(CBL) 消费" ON)
option(CBL_DISABLE_RTTI "在内核目标上关闭 RTTI（手册 5.2）" ON)
option(CBL_STRICT_FP "在内核目标上钉死浮点纪律：关闭 FMA 收缩与快速数学" ON)

# ===== 第三方依赖地址 =====
# 默认使用 HTTPS；受限网络下可用 Build\build.bat -SshGit 切到 SSH 地址。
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
set(CBL_CNL_REPOSITORY "https://github.com/johnmcfarlane/cnl.git" CACHE STRING "CNL 仓库地址")
set(CBL_CNL_TAG "7b6172f3d657147964079e91d078302d853419c5" CACHE STRING "CNL 提交（该库无对应发布标签）")
set(CBL_XXHASH_REPOSITORY "https://github.com/Cyan4973/xxHash.git" CACHE STRING "xxHash 仓库地址")
set(CBL_XXHASH_TAG "v0.8.4" CACHE STRING "xxHash 版本标签")
set(CBL_GLAD_REPOSITORY "https://github.com/Dav1dde/glad.git" CACHE STRING "glad 仓库地址")
set(CBL_GLAD_TAG "v0.1.36" CACHE STRING "glad 生成器版本标签")

# 手册 5.1：库目标不使用 C++ 异常。此处移除平台默认的 /EHsc，改由各目标显式声明异常模型，
# 既让库真正关闭异常，又避免 /EHsc 与 /EHs-c- 并存时产生 D9025 覆盖警告。
if(MSVC AND CBL_DISABLE_EXCEPTIONS)
    string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
endif()

# 包导出（CBLConfig.cmake / CBLTargets.cmake）由 Cbl/CMakeLists.txt 生成，因为导出集里既有内核
# 也有动画/协同桥。关掉内核时那份导出根本不会被创建，CBL_INSTALL=ON 会静默什么都不装。
if(CBL_INSTALL AND NOT CBL_BUILD_KERNEL)
    message(FATAL_ERROR "CBL_INSTALL=ON 需要 CBL_BUILD_KERNEL=ON：CMake 包配置与导出集由 Cbl/ 生成。"
        " 只装动画运行时请用 -DCBL_INSTALL=OFF，或补上内核（-DCBL_BUILD_KERNEL=ON）。")
endif()

include(CBLHelpers)
include(CBLDependencies)

# enable_testing 必须在 core 之前：内核会把静态约束检查注册成一条测试。
if(CBL_BUILD_TESTS)
    enable_testing()
endif()

if(CBL_BUILD_ANIMATION)
    add_subdirectory(Demo/Reference/Animation)
endif()

if(CBL_BUILD_KERNEL)
    add_subdirectory(Cbl)
elseif(CBL_BUILD_PCMF)
    message(FATAL_ERROR "CBL_BUILD_PCMF=ON 需要 CBL_BUILD_KERNEL=ON：PCMF 使用协同层契约。")
endif()

if(CBL_BUILD_ANIMATION AND CBL_BUILD_KERNEL)
    add_subdirectory(Demo/Reference/Bridge)
endif()

if(CBL_BUILD_KERNEL)

    # 无引擎的 per-animation 驱动宿主：加载新格式资产并跑固定步，不链接 SDL/PCMF。
    add_subdirectory(Demo/App/DriveCoreHost)

    # 参考牵引模型：内部对比实验台使用的唯一非内核实现，公开 Demo 三层不链接它。
    # 它只依赖内核接口，不依赖引擎，也不是架构证据。
    add_subdirectory(Demo/Reference/Locomotion)

    # 宿主参考几何适配器：内核的参考适配器，放在 Demo/Reference/Host 下（不安装、不发布）。
    # 由 CBL_BUILD_KERNEL 而非 CBL_BUILD_DEMO 门控——宿主一致性套件、验收套件与基准都要用它，
    # 而 CI 的 tests 作业是 CBL_BUILD_DEMO=OFF。
    add_subdirectory(Demo/Reference/Host/Geometry)

    # 无引擎宿主后端：同一门控理由——它把内核接进自带场景，但不依赖窗口与 GPU，
    # 因此 Test/Demo 与基准可以在 CBL_BUILD_DEMO=OFF 的构建里跑同一条闭环。
    add_subdirectory(Demo/Reference/Host/Backend)
endif()

if(CBL_BUILD_KERNEL AND CBL_BUILD_PHYSICS_LAB)
    add_subdirectory(Demo/App/PhysicsLab)
endif()

if(CBL_BUILD_PCMF)
    # PCMF 参考数据（双足骨架 + 程序化场）属于 Demo/Reference，由测试与 PcmfLab 共用。
    add_subdirectory(Demo/Reference/Pcmf)
    add_subdirectory(Demo/App/PcmfLab)
endif()

if(CBL_BUILD_TESTS)
    add_subdirectory(Test)
endif()

if(CBL_BUILD_DEMO)
    add_subdirectory(Demo)
endif()

if(CBL_BUILD_BENCH)
    add_subdirectory(Benchmarks)
endif()
