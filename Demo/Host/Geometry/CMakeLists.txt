# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Demo/Host/Geometry/CMakeLists.txt
# @brief 参考几何适配器：无 GPU、无第三方，供 Demo、宿主一致性套件与基准共用。
#
# 独立于 CBL_BUILD_DEMO 的原因：CI 的 tests 作业与 sanitizers 作业都用 -DCBL_BUILD_DEMO=OFF
# （Demo 需要 SDL 与 OpenGL），而 Test/Host、Test/Acceptance 与 bench 必须在**不构建 Demo**
# 的前提下拿到同一份适配器。它由 CBL_BUILD_KERNEL 门控，因为它依赖内核的接触契约。

if(NOT TARGET CBL::Kernel)
    message(FATAL_ERROR "CBL::HostGeometry 需要 CBL_BUILD_KERNEL=ON（适配器依赖内核接触契约）。")
endif()

add_library(CBLHostGeometry STATIC
    ReferenceCharacter.cpp
    ReferenceGeometry.cpp
)
add_library(CBL::HostGeometry ALIAS CBLHostGeometry)
set_target_properties(CBLHostGeometry PROPERTIES EXPORT_NAME HostGeometry)

cbl_apply_host_settings(CBLHostGeometry)
# 头与实现同目录，包含根是 Demo/，消费者以 <Host/Geometry/...> 引用。
target_include_directories(CBLHostGeometry PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/Demo>"
)
target_link_libraries(CBLHostGeometry PUBLIC CBL::Kernel)

# 手册 2.2.1：每个公开头文件都要能单独包含并通过编译。
if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLHostGeometryHeaderProbes "${CMAKE_SOURCE_DIR}/Demo/Host/Geometry" CBLHostGeometry Host/Geometry)
endif()
