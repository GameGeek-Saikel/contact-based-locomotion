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
    "$<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/Demo/App>"
)
target_link_libraries(CBLPhysicsLabCore PUBLIC CBL::Kernel CBL::HostGeometry CBL::HostBackend)

# 纯物理 Lab 的构建期约束：不能把动画或图形宿主偷偷带进来。
cbl_assert_link_closure_excludes(CBLPhysicsLabCore CBL::Animation CBL::MotionCoupling CBLDemo)

# 产品自带的测试：链接本产品的 Core，注册进同一份 CTest 清单。
# 放在产品目录而不是 Test/，是为了让 Test/ 只依赖发布库与 Adapters/——否则
# 「Demo 目录里的东西」会成为整个测试树的上游依赖。
if(CBL_BUILD_TESTS)
    add_executable(CBLPhysicsLabTests
        Tests/PhysicsLabTests.cpp
    )
    target_link_libraries(CBLPhysicsLabTests PRIVATE CBL::PhysicsLabCore)
    cbl_apply_host_settings(CBLPhysicsLabTests)
    cbl_link_googletest(CBLPhysicsLabTests)
    add_test(NAME CBLPhysicsLabTests COMMAND CBLPhysicsLabTests)
    set_tests_properties(CBLPhysicsLabTests PROPERTIES LABELS "physics")
endif()

if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLPhysicsLabHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}/Core" CBLPhysicsLabCore PhysicsLab/Core)
endif()
