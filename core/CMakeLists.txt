# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file core/CMakeLists.txt
# @brief 引擎无关内核库：规范化状态、量化、时间、积分与 ECS 契约。

# 头文件与实现同目录：每个模块的 .h 与 .cpp 并排放置，搬走一个功能只需要移动一个目录。
# 包含根是本源码目录（core/），因此构建期与安装期写的是同一行 #include <cbl/...>。
add_library(CBLKernel STATIC
    cbl/Abi/CblAbi.cpp
    cbl/Contacts/Budget.cpp
    cbl/Contacts/Peer.cpp
    cbl/Contacts/Slide.cpp
    cbl/Contacts/Solve.cpp
    cbl/Contacts/Support.cpp
    cbl/Ecs/SystemContract.cpp
    cbl/Locomotion/Authority.cpp
    cbl/Math/FixedMath.cpp
    cbl/Math/Quantization.cpp
    cbl/Physics/EnergyBudget.cpp
    cbl/Physics/FixedIntegrator.cpp
    cbl/Physics/Integrator.cpp
    cbl/Physics/StateOps.cpp
    cbl/Replay/HashBytes.cpp
    cbl/Replay/StateHash.cpp
    cbl/Time/StepSchedule.cpp
    cbl/Time/TickClock.cpp
)
add_library(CBL::Kernel ALIAS CBLKernel)
set_target_properties(CBLKernel PROPERTIES EXPORT_NAME Kernel)

# 包含根与依赖收敛到一个接口目标，供库、测试与头文件自包含探针共用。
add_library(CBLKernelSettings INTERFACE)
set_target_properties(CBLKernelSettings PROPERTIES EXPORT_NAME KernelSettings)
target_include_directories(CBLKernelSettings INTERFACE
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
)
target_compile_features(CBLKernelSettings INTERFACE cxx_std_20)
target_link_libraries(CBLKernelSettings INTERFACE CBL::Cnl CBL::XxHash)

# 公开头会暴露 CNL 的定标整数类型，因此依赖必须向外传播。
cbl_apply_kernel_settings(CBLKernel)
target_link_libraries(CBLKernel PUBLIC CBLKernelSettings)

# 手册 2.2.1：每个公开头文件都要能单独包含并通过编译。
if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLKernelHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}" CBLKernelSettings)
endif()

cbl_add_kernel_constraint_check(CBLKernel)

if(CBL_INSTALL)
    # 接口目标没有产物，单独安装且不指定安装目录。
    install(TARGETS CBLKernelSettings EXPORT CBLTargets)
    install(TARGETS CBLKernel
        EXPORT CBLTargets
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
    )
    # 头与实现同目录，因此这里必须只挑头文件：安装树里不应出现 .cpp。
    install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/cbl/"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/cbl"
        FILES_MATCHING PATTERN "*.h"
        PATTERN "*.hpp"
        PATTERN "*.hxx"
        PATTERN "*.inl")

    include(CMakePackageConfigHelpers)
    set(CBL_CONFIG_INSTALL_DIR "${CMAKE_INSTALL_LIBDIR}/cmake/CBL")
    configure_package_config_file(
        "${CMAKE_SOURCE_DIR}/cmake/CBLConfig.cmake.in"
        "${CMAKE_CURRENT_BINARY_DIR}/CBLConfig.cmake"
        INSTALL_DESTINATION "${CBL_CONFIG_INSTALL_DIR}"
    )
    write_basic_package_version_file(
        "${CMAKE_CURRENT_BINARY_DIR}/CBLConfigVersion.cmake"
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY SameMajorVersion
    )
    install(EXPORT CBLTargets NAMESPACE CBL:: DESTINATION "${CBL_CONFIG_INSTALL_DIR}")
    install(FILES
        "${CMAKE_CURRENT_BINARY_DIR}/CBLConfig.cmake"
        "${CMAKE_CURRENT_BINARY_DIR}/CBLConfigVersion.cmake"
        DESTINATION "${CBL_CONFIG_INSTALL_DIR}")
endif()
