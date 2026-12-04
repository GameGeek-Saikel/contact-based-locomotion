# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Bridge/CMakeLists.txt
# @brief 动画运行时与内核协同层之间的量化桥。

if(NOT TARGET CBL::Animation OR NOT TARGET CBL::Kernel)
    message(FATAL_ERROR "CBL::MotionCoupling 需要 CBL::Animation 与 CBL::Kernel。")
endif()

add_library(CBLMotionCoupling STATIC MotionCoupling.cpp)
add_library(CBL::MotionCoupling ALIAS CBLMotionCoupling)
set_target_properties(CBLMotionCoupling PROPERTIES EXPORT_NAME MotionCoupling)
target_compile_features(CBLMotionCoupling PUBLIC cxx_std_20)
target_include_directories(CBLMotionCoupling PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/Demo/Reference>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
)
target_link_libraries(CBLMotionCoupling PUBLIC CBL::Animation CBL::Kernel CBL::Coupling)
cbl_apply_host_settings(CBLMotionCoupling)

if(CBL_INSTALL AND TARGET CBL::Kernel)
    install(TARGETS CBLMotionCoupling
        EXPORT CBLTargets
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
    )
    install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Bridge"
        FILES_MATCHING PATTERN "*.h")
endif()
