# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file CBLDependencies.cmake
# @brief 内核依赖白名单：CNL（定点算术）与 xxHash（稳定哈希）。
#
# 两者都是宽松许可的第三方实现，按《CBL 内核依赖与复用规范》纳入内核白名单：
# 能用经过认证的库就不自己写。源码按 glad 的先例入库到 ThirdParty/，
# 因此构建不需要联网，也不依赖宿主环境里是否装过它们。

include(GNUInstallDirs)

set(CBL_VENDOR_DIR "${CMAKE_CURRENT_LIST_DIR}/../ThirdParty" CACHE INTERNAL "内核第三方源码目录")

if(NOT EXISTS "${CBL_VENDOR_DIR}/cnl/include/cnl/scaled_integer.h")
    message(FATAL_ERROR "缺少 ThirdParty/cnl（CNL 定点库），请确认依赖已入库。")
endif()
if(NOT EXISTS "${CBL_VENDOR_DIR}/xxHash/xxhash.h")
    message(FATAL_ERROR "缺少 ThirdParty/xxHash（xxHash 哈希库），请确认依赖已入库。")
endif()

# CNL：定标整数与弹性定标整数。构建树与安装树使用不同的包含根。
add_library(CBL_Cnl INTERFACE)
add_library(CBL::Cnl ALIAS CBL_Cnl)
set_target_properties(CBL_Cnl PROPERTIES EXPORT_NAME Cnl)
target_include_directories(CBL_Cnl SYSTEM INTERFACE
    "$<BUILD_INTERFACE:${CBL_VENDOR_DIR}/cnl/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/Cbl/vendor/cnl>"
)

# xxHash：XXH64。内核只用它做状态哈希与回放校验，不使用 std::hash。
add_library(CBL_XxHash INTERFACE)
add_library(CBL::XxHash ALIAS CBL_XxHash)
set_target_properties(CBL_XxHash PROPERTIES EXPORT_NAME XxHash)
target_include_directories(CBL_XxHash SYSTEM INTERFACE
    "$<BUILD_INTERFACE:${CBL_VENDOR_DIR}/xxHash>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/Cbl/vendor/xxHash>"
)

# 依赖目标定义在本文件（顶层目录），安装规则必须与之同目录，因此放在这里。
if(CBL_INSTALL)
    install(TARGETS CBL_Cnl CBL_XxHash EXPORT CBLTargets)
    install(DIRECTORY "${CBL_VENDOR_DIR}/cnl/include/" DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Cbl/vendor/cnl")
    install(FILES
        "${CBL_VENDOR_DIR}/xxHash/xxhash.h"
        "${CBL_VENDOR_DIR}/xxHash/xxh3.h"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Cbl/vendor/xxHash")
    # 许可全文随安装树一起分发：Boost 1.0 要求「源代码副本必须附带许可证」，
    # BSD-2-Clause 要求保留版权声明与许可文本。安装树里只有头文件，这里补上对应文本。
    install(FILES "${CBL_VENDOR_DIR}/cnl/LICENSE_1_0.txt" DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Cbl/vendor/cnl")
    install(FILES "${CBL_VENDOR_DIR}/xxHash/LICENSE.txt" DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Cbl/vendor/xxHash")
endif()
