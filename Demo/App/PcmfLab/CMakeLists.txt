# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Demo/App/PcmfLab/CMakeLists.txt
# @brief Host-side minimal PCML loop; no window, GPU, or engine dependency.

add_library(CBLPcml STATIC
    ContactForce.cpp
    ContactGrounding.cpp
    GroundContact.cpp
    Pcml.cpp
    # Host-side bake of the per-animation profile, binding, and tuning into the drive bank.
    "${CMAKE_SOURCE_DIR}/Demo/Kit/Config/DriveBankLoader.cpp"
)
# The showcase terrain builder is host-side demo data; Pcml stays headless and builds
# with CBL_BUILD_DEMO=OFF.
target_sources(CBLPcml PRIVATE "${CMAKE_SOURCE_DIR}/Demo/App/Showcase/TerrainWorld.cpp")
add_library(CBL::Pcml ALIAS CBLPcml)
set_target_properties(CBLPcml PROPERTIES EXPORT_NAME Pcml)

target_compile_features(CBLPcml PUBLIC cxx_std_20)
target_include_directories(CBLPcml PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
)
target_link_libraries(CBLPcml PUBLIC CBL::Pcmf CBL::Coupling CBL::Kernel)
# The preview loop owns the reference field build; the library is demo/reference data.
target_link_libraries(CBLPcml PUBLIC CBL::PcmfReference CBL::HostGeometry CBL::HostBackend)
# The loop loads the shipped demo assets by default; callers may override the directory.
target_compile_definitions(CBLPcml PRIVATE CBL_DEMO_ASSET_DIR="${CMAKE_SOURCE_DIR}/Demo/Assets")
cbl_apply_host_settings(CBLPcml)
