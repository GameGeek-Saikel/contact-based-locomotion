# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file bench/CMakeLists.txt
# @brief 内核微基准可执行文件：不安装、不进导出集，仅本地测量。

# 基准依赖内核目标；独立打开 CBL_BUILD_BENCH 时给出明确报错而不是链接期失败。
if(NOT TARGET CBL::Kernel)
    message(FATAL_ERROR "CBL_BUILD_BENCH=ON 需要 CBL_BUILD_KERNEL=ON（基准链接 CBL::Kernel）。")
endif()

add_executable(CBLKernelBench
    KernelBench.cpp
)

# 基准属于宿主侧工具：沿用现有 helper，保留异常模型（std::thread / std::vector）。
cbl_apply_host_settings(CBLKernelBench)
target_link_libraries(CBLKernelBench PRIVATE CBL::Kernel)
