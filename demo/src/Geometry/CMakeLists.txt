# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file demo/src/Geometry/CMakeLists.txt
# @brief 参考几何适配器：无 GPU / 无第三方，供 Demo 与 test/host 共用。
#
# 单独成目标的原因：clang 门禁与 CI 的 tests 作业都用 -DCBL_BUILD_DEMO=OFF（Demo 需要 SDL/OpenGL），
# 而宿主一致性套件（test/host）必须在**不构建 Demo** 的前提下拿到同一份适配器。因此适配器不挂在
# CBLDemo 目标下，而是独立静态库；CBLDemo 需要时链接它。

if(NOT TARGET CBL::Kernel)
    message(FATAL_ERROR "CBLReferenceGeometry 需要 CBL_BUILD_KERNEL=ON（适配器依赖内核接触契约）。")
endif()

add_library(CBLReferenceGeometry STATIC
    ReferenceCharacter.cpp
    ReferenceGeometry.cpp
)

cbl_apply_host_settings(CBLReferenceGeometry)
target_include_directories(CBLReferenceGeometry PUBLIC "${CMAKE_SOURCE_DIR}/demo/src")
target_link_libraries(CBLReferenceGeometry PUBLIC CBL::Kernel)
