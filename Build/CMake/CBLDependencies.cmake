# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file CBLDependencies.cmake
# @brief 内核依赖白名单：CNL（定点算术）与 xxHash（稳定哈希）。
#
# 两者都是宽松许可的第三方实现，按《CBL 内核依赖与复用规范》纳入内核白名单：
# 能用经过认证的库就不自己写。上游源码一律在配置期拉取、版本以 tag 或 commit 钉死；
# 仓库不复制上游代码，升级只需要改 CMakeLists.txt 里的地址与版本。

include(FetchContent)
include(GNUInstallDirs)

# CNL 是头文件库，上游工程会连带配置它自己的测试；只取源码，不把它的子目录加进构建。
FetchContent_Declare(cnl
    GIT_REPOSITORY ${CBL_CNL_REPOSITORY}
    GIT_TAG        ${CBL_CNL_TAG}
    SOURCE_SUBDIR  include
)
# xxHash 的根目录没有 CMakeLists.txt（上游用 Makefile），因此不会被加进构建。
FetchContent_Declare(xxhash
    GIT_REPOSITORY ${CBL_XXHASH_REPOSITORY}
    GIT_TAG        ${CBL_XXHASH_TAG}
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(cnl xxhash)

# CNL：定标整数与弹性定标整数。构建树与安装树使用不同的包含根。
add_library(CBL_Cnl INTERFACE)
add_library(CBL::Cnl ALIAS CBL_Cnl)
set_target_properties(CBL_Cnl PROPERTIES EXPORT_NAME Cnl)
target_include_directories(CBL_Cnl SYSTEM INTERFACE
    "$<BUILD_INTERFACE:${cnl_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/Cbl/vendor/cnl>"
)

# xxHash：XXH64。内核只用它做状态哈希与回放校验，不使用 std::hash。
add_library(CBL_XxHash INTERFACE)
add_library(CBL::XxHash ALIAS CBL_XxHash)
set_target_properties(CBL_XxHash PROPERTIES EXPORT_NAME XxHash)
target_include_directories(CBL_XxHash SYSTEM INTERFACE
    "$<BUILD_INTERFACE:${xxhash_SOURCE_DIR}>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/Cbl/vendor/xxHash>"
)

# 依赖目标定义在本文件（顶层目录），安装规则必须与之同目录，因此放在这里。
if(CBL_INSTALL)
    install(TARGETS CBL_Cnl CBL_XxHash EXPORT CBLTargets)
    install(DIRECTORY "${cnl_SOURCE_DIR}/include/" DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Cbl/vendor/cnl")
    install(FILES
        "${xxhash_SOURCE_DIR}/xxhash.h"
        "${xxhash_SOURCE_DIR}/xxh3.h"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Cbl/vendor/xxHash")
    # 许可全文随安装树一起分发：Boost 1.0 要求「源代码副本必须附带许可证」，
    # BSD-2-Clause 要求保留版权声明与许可文本。安装树里只有头文件，这里补上对应文本。
    install(FILES "${cnl_SOURCE_DIR}/LICENSE_1_0.txt" DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Cbl/vendor/cnl")
    install(FILES "${xxhash_SOURCE_DIR}/LICENSE" DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Cbl/vendor/xxHash")
endif()
