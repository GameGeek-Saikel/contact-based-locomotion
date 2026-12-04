# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Animation/CMakeLists.txt
# @brief 引擎无关动画运行时：Motion Matching、脚锁、地面重基与根运动账本。

add_library(CBLAnimation STATIC
    Database.cpp
    FootAnchor.cpp
    FootGrounding.cpp
    FootLock.cpp
    GroundRebase.cpp
    Pose.cpp
    RootMotion.cpp
    Runtime.cpp
    Search.cpp
    Skeleton.cpp
    Trajectory.cpp
)
add_library(CBL::Animation ALIAS CBLAnimation)
set_target_properties(CBLAnimation PROPERTIES EXPORT_NAME Animation)

set(CBL_ANIMATION_INCLUDE_ROOT "${CMAKE_SOURCE_DIR}/Demo/Reference")
target_compile_features(CBLAnimation PUBLIC cxx_std_20)
target_include_directories(CBLAnimation PUBLIC
    "$<BUILD_INTERFACE:${CBL_ANIMATION_INCLUDE_ROOT}>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
)
cbl_apply_host_settings(CBLAnimation)
if(MSVC)
    target_compile_definitions(CBLAnimation PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()

if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLAnimationHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}" CBLAnimation Animation)
endif()

if(CBL_INSTALL AND CBL_BUILD_KERNEL)
    install(TARGETS CBLAnimation
        EXPORT CBLTargets
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
    )
    install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Animation"
        FILES_MATCHING PATTERN "*.h"
        PATTERN "*.hpp"
        PATTERN "*.hxx"
        PATTERN "*.inl")
endif()
