# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file core/CMakeLists.txt
# @brief 引擎无关内核库：规范化状态、量化、时间、积分与 ECS 契约。

add_library(CBLKernel STATIC
    src/authority/AuthorityGrant.cpp
    src/capi/CblAbi.cpp
    src/contact/ContactBudget.cpp
    src/contact/ImpulseSolve.cpp
    src/contact/PeerCoupling.cpp
    src/contact/Slide.cpp
    src/contact/SupportFrame.cpp
    src/consistency/HashBytes.cpp
    src/consistency/StateHash.cpp
    src/ecs/SystemTable.cpp
    src/fixed/FixedMath.cpp
    src/fixed/Quantization.cpp
    src/impulse/EnergyBudget.cpp
    src/impulse/FixedIntegrator.cpp
    src/impulse/Integrator.cpp
    src/numeric/WorkingState.cpp
    src/state/StateOps.cpp
    src/time/StepSchedule.cpp
    src/time/TickClock.cpp
)
add_library(CBL::Kernel ALIAS CBLKernel)
set_target_properties(CBLKernel PROPERTIES EXPORT_NAME Kernel)

# 包含根与依赖收敛到一个接口目标，供库、测试与头文件自包含探针共用。
add_library(CBLKernelSettings INTERFACE)
set_target_properties(CBLKernelSettings PROPERTIES EXPORT_NAME KernelSettings)
target_include_directories(CBLKernelSettings INTERFACE
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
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
        CBLKernelHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}/include" CBLKernelSettings)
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
    install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/" DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")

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
