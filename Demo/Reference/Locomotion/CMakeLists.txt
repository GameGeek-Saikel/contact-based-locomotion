# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Demo/Reference/Locomotion/CMakeLists.txt
# @brief Reference-only traction model used by the host backend for comparison gait.
#
# This library holds a host force model that predates the drive rows. The host backend links it to
# build a comparison gait; the pure-physics layer uses the kernel rows. It is not evidence for the
# architecture, and the kernel does not contain it.

if(NOT TARGET CBL::Kernel)
    message(FATAL_ERROR "CBL::ReferenceImpulse needs CBL_BUILD_KERNEL=ON.")
endif()

add_library(CBLReferenceImpulse STATIC
    ImpulseProfile.cpp
    LocomotionPattern.cpp
)
add_library(CBL::ReferenceImpulse ALIAS CBLReferenceImpulse)

cbl_apply_host_settings(CBLReferenceImpulse)
target_include_directories(CBLReferenceImpulse PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}>"
)
target_link_libraries(CBLReferenceImpulse PUBLIC CBL::Kernel)

if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLReferenceImpulseHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}" CBLReferenceImpulse Demo/Reference/Locomotion)
endif()
