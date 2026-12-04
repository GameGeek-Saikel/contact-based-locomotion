# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Cbl/CMakeLists.txt
# @brief 引擎无关内核库：规范化状态、量化、时间、积分与 ECS 契约。

# 头文件与实现同目录：每个模块的 .h 与 .cpp 并排放置，搬走一个功能只需要移动一个目录。
# 包含根是本源码目录（Cbl/），因此构建期与安装期写的是同一行 #include <Cbl/...>。
add_library(CBLKernel STATIC
    Abi/CblAbi.cpp
    Abi/CblDriveAbi.cpp
    Core/Contacts/Budget.cpp
    Core/Contacts/Cone.cpp
    Core/Contacts/Equilibrium.cpp
    Core/Contacts/Peer.cpp
    Core/Contacts/Slide.cpp
    Core/Contacts/Solve.cpp
    Core/Contacts/Support.cpp
    Core/Drive/Bank.cpp
    Core/Drive/Curve.cpp
    Core/Drive/Directive.cpp
    Core/Drive/Energy.cpp
    Core/Drive/Loads.cpp
    Core/Drive/Plant.cpp
    Core/Drive/Resolve.cpp
    Core/Drive/ResolvedRow.cpp
    Core/Drive/Step.cpp
    Core/Drive/Support.cpp
    Core/Drive/TransitionBrake.cpp
    Ecs/SystemContract.cpp
    Core/Locomotion/Authority.cpp
    Core/Locomotion/Facing.cpp
    Core/Locomotion/ForcedMomentum.cpp
    Core/Locomotion/InputMerge.cpp
    Math/FixedMath.cpp
    Math/Quantization.cpp
    Core/Physics/EnergyDelta.cpp
    Core/Physics/FixedIntegrator.cpp
    Core/Physics/Integrator.cpp
    Core/Physics/StateOps.cpp
    Core/Replay/HashBytes.cpp
    Core/Replay/StateHash.cpp
    Core/Time/StepSchedule.cpp
    Core/Time/TickClock.cpp
)
add_library(CBL::Kernel ALIAS CBLKernel)
set_target_properties(CBLKernel PROPERTIES EXPORT_NAME Kernel)

# 包含根与依赖收敛到一个接口目标，供库、测试与头文件自包含探针共用。
add_library(CBLKernelSettings INTERFACE)
set_target_properties(CBLKernelSettings PROPERTIES EXPORT_NAME KernelSettings)
target_include_directories(CBLKernelSettings INTERFACE
    "$<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}>"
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
        CBLKernelHeaderProbes "${CMAKE_SOURCE_DIR}/Cbl" CBLKernelSettings Cbl)
endif()

cbl_add_kernel_constraint_check(CBLKernel)

# The coupling layer is a sibling layer, not a kernel subsystem: it owns the motion
# contract, plan slots, prediction/correction, and ledgers, and is built separately.
add_subdirectory(Coupling)

if(CBL_BUILD_PCMF)
    add_subdirectory(Animation)
endif()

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
    install(DIRECTORY "${CMAKE_SOURCE_DIR}/Cbl/"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Cbl"
        FILES_MATCHING PATTERN "*.h"
        PATTERN "Coupling" EXCLUDE
        PATTERN "Animation" EXCLUDE
        PATTERN "*.hpp"
        PATTERN "*.hxx"
        PATTERN "*.inl")

    include(CMakePackageConfigHelpers)
    set(CBL_CONFIG_INSTALL_DIR "${CMAKE_INSTALL_LIBDIR}/CMake/CBL")
    configure_package_config_file(
        "${CBL_BUILD_DIR}/CMake/CBLConfig.cmake.in"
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
