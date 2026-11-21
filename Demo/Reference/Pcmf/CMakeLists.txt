# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Demo/Reference/Pcmf/CMakeLists.txt
# @brief PCMF reference data: biped skeleton and procedural field, kept out of Cbl.
#
# This library is demo/reference data. The engine-agnostic PCMF layer (CBL::Pcmf) only
# sees generic skeletons and FieldPrimitiveData; it never links this target.

if(NOT TARGET CBL::Pcmf)
    message(FATAL_ERROR "CBL::PcmfReference 需要 CBL_BUILD_PCMF=ON（参考场构建在通用 PCMF 之上）。")
endif()

add_library(CBLPcmfReference STATIC
    ReferenceField.cpp
    ReferenceSkeleton.cpp
)
add_library(CBL::PcmfReference ALIAS CBLPcmfReference)
set_target_properties(CBLPcmfReference PROPERTIES EXPORT_NAME PcmfReference)

# 包含根是仓库根：消费者写 <Demo/Reference/Pcmf/PcmfReference.h>。
target_compile_features(CBLPcmfReference PUBLIC cxx_std_20)
target_include_directories(CBLPcmfReference PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}>"
)
target_link_libraries(CBLPcmfReference PUBLIC CBL::Pcmf)
cbl_apply_kernel_settings(CBLPcmfReference)

# 手册 2.2.1：每个公开头文件都要能单独包含并通过编译。
if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLPcmfReferenceHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}" CBLPcmfReference Demo/Reference/Pcmf)
endif()
