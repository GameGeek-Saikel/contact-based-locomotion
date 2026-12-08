# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Cbl/Animation/CMakeLists.txt
# @brief Animation layer: the physics-coupled motion field (PCMF).

add_library(CBLPcmf STATIC
    Pcmf/Skeleton.cpp
    Pcmf/Field.cpp
    Pcmf/Pattern.cpp
    Pcmf/Phase.cpp
    Pcmf/Planner.cpp
    Pcmf/LegIk.cpp
    Pcmf/Solve.cpp
    Pcmf/Pcmf.cpp
)
add_library(CBL::Pcmf ALIAS CBLPcmf)
set_target_properties(CBLPcmf PROPERTIES EXPORT_NAME Pcmf)

target_compile_features(CBLPcmf PUBLIC cxx_std_20)
target_include_directories(CBLPcmf PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
)
# The animation layer consumes the motion contract. The coupling target currently
# carries the fixed-point math helpers as a link-only dependency, so the effective
# closure includes CBLKernel; the kernel itself never links this animation backend.
target_link_libraries(CBLPcmf PUBLIC CBL::Coupling)
cbl_apply_kernel_settings(CBLPcmf)

if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLPcmfHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}" CBLPcmf Cbl/Animation)
endif()

if(CBL_INSTALL)
    install(TARGETS CBLPcmf
        EXPORT CBLTargets
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
    )
    install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/Cbl/Animation"
        FILES_MATCHING PATTERN "*.h")
endif()
