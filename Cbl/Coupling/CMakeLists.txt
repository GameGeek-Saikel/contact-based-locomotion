# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Cbl/Coupling/CMakeLists.txt
# @brief Coupling layer: motion contract, one-tick latch, motion scheduler, and ledgers.

add_library(CBLCoupling STATIC
    Contract.cpp
    Coupling.cpp
    Scheduler.cpp
    MotionScheduler.cpp
)
add_library(CBL::Coupling ALIAS CBLCoupling)
set_target_properties(CBLCoupling PROPERTIES EXPORT_NAME Coupling)

target_compile_features(CBLCoupling PUBLIC cxx_std_20)
target_include_directories(CBLCoupling PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
)
target_link_libraries(CBLCoupling PUBLIC CBLKernelSettings PRIVATE CBL::Kernel)
cbl_apply_kernel_settings(CBLCoupling)

if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLCouplingHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}" CBLKernelSettings Cbl/Coupling)
endif()

if(CBL_INSTALL)
    install(TARGETS CBLCoupling
        EXPORT CBLTargets
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
    )
    install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Cbl/Coupling"
        FILES_MATCHING PATTERN "*.h")
endif()
