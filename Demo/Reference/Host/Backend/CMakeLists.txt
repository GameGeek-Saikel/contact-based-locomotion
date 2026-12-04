# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Demo/Reference/Host/Backend/CMakeLists.txt
# @brief Demo 无引擎宿主后端：把内核接进自带 3D 测试场景，无窗口、无 GPU、无引擎。
#
# 独立于 CBL_BUILD_DEMO 的同一理由：CI 的 tests 作业与 sanitizers 作业用
# -DCBL_BUILD_DEMO=OFF（Demo 需要 SDL 与 OpenGL），而 Test/Demo 与基准必须在**不构建 Demo**
# 的前提下跑同一条内核闭环。它由 CBL_BUILD_KERNEL 门控，因为它依赖内核与几何适配器。

if(NOT TARGET CBL::Kernel)
    message(FATAL_ERROR "CBL::HostBackend 需要 CBL_BUILD_KERNEL=ON（后端依赖内核）。")
endif()

if(NOT TARGET CBL::HostGeometry)
    message(FATAL_ERROR "CBL::HostBackend 需要 CBL::HostGeometry（后端复用参考几何适配器）。")
endif()

add_library(CBLHostBackend STATIC
    DemoHostCharacter.cpp
    HostInput.cpp
)
add_library(CBL::HostBackend ALIAS CBLHostBackend)
set_target_properties(CBLHostBackend PROPERTIES EXPORT_NAME HostBackend)

cbl_apply_host_settings(CBLHostBackend)
# 包含根是仓库根：消费者写 <Demo/Reference/Host/Backend/...>，与 <Demo/Reference/Host/Geometry/...> 同级。
target_include_directories(CBLHostBackend PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}>"
)
target_link_libraries(CBLHostBackend PUBLIC CBL::Kernel CBL::HostGeometry CBL::ReferenceImpulse)

# 手册 2.2.1：每个公开头文件都要能单独包含并通过编译。
if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLHostBackendHeaderProbes "${CMAKE_SOURCE_DIR}/Demo/Reference/Host/Backend" CBLHostBackend Demo/Reference/Host/Backend)
endif()
