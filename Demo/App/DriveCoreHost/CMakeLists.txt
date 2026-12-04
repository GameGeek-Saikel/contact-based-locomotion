# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

add_executable(CBLDriveCoreHost
    main.cpp
    "${CMAKE_SOURCE_DIR}/Demo/Kit/Config/DriveBankLoader.cpp"
)

target_link_libraries(CBLDriveCoreHost PRIVATE CBL::Kernel)
target_include_directories(CBLDriveCoreHost PRIVATE "${CMAKE_SOURCE_DIR}")
target_compile_definitions(CBLDriveCoreHost PRIVATE
    CBL_DRIVE_ASSETS_DIR="${CMAKE_SOURCE_DIR}/Demo/Assets/Config"
)
cbl_apply_host_settings(CBLDriveCoreHost)

if(CBL_BUILD_TESTS)
    add_test(NAME CBLDriveCoreHostSmoke COMMAND CBLDriveCoreHost)
endif()
