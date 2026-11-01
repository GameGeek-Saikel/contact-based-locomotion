# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

# 纯物理 Lab：无 SDL、无 OpenGL、无 Anim。
add_library(CBLPhysicsLabCore STATIC
    Core/PhysicsLab.cpp
)
add_library(CBL::PhysicsLabCore ALIAS CBLPhysicsLabCore)

cbl_apply_host_settings(CBLPhysicsLabCore)
target_include_directories(CBLPhysicsLabCore PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/Demo>"
)
target_link_libraries(CBLPhysicsLabCore PUBLIC CBL::Kernel CBL::HostGeometry CBL::HostBackend)

add_executable(CBLPhysicsLab
    Core/PhysicsLabMain.cpp
)
cbl_apply_host_settings(CBLPhysicsLab)
target_link_libraries(CBLPhysicsLab PRIVATE CBL::PhysicsLabCore)

# 纯物理 Lab 的构建期约束：不能把动画或图形宿主偷偷带进来。
cbl_assert_link_closure_excludes(CBLPhysicsLab CBL::Animation CBL::MotionCoupling CBLDemo CBLDemoCommon)
cbl_assert_link_closure_excludes(CBLPhysicsLabCore CBL::Animation CBL::MotionCoupling CBLDemo CBLDemoCommon)

if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLPhysicsLabHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}/Core" CBLPhysicsLabCore PhysicsLab/Core)
endif()
