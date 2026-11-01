# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Bench/CMakeLists.txt
# @brief 内核微基准可执行文件：不安装、不进导出集，仅本地测量。

# 基准依赖内核目标；独立打开 CBL_BUILD_BENCH 时给出明确报错而不是链接期失败。
if(NOT TARGET CBL::Kernel)
    message(FATAL_ERROR "CBL_BUILD_BENCH=ON 需要 CBL_BUILD_KERNEL=ON（基准链接 CBL::Kernel）。")
endif()

add_executable(CBLKernelBench
    ContactLoadBench.cpp
    HostBackendBench.cpp
    KernelBench.cpp
)

# 基准属于宿主侧工具：沿用现有 helper，保留异常模型（std::thread / std::vector）。
cbl_apply_host_settings(CBLKernelBench)
target_link_libraries(CBLKernelBench PRIVATE CBL::Kernel)

# 接触负载基准复用宿主参考几何适配器（Demo/Host/Geometry）；宿主侧闭环基准还复用无引擎宿主后端。
if(TARGET CBL::HostGeometry AND TARGET CBL::HostBackend)
    target_link_libraries(CBLKernelBench PRIVATE CBL::HostGeometry CBL::HostBackend)
else()
    message(FATAL_ERROR "CBLKernelBench 需要 CBL::HostGeometry 与 CBL::HostBackend（CBL_BUILD_KERNEL=ON）。")
endif()

# 动画运行时微基准：独立于内核基准，链接 CBL::Animation；默认只打印不硬失败。
if(TARGET CBL::Animation)
    add_executable(CBLAnimationBench AnimationBench.cpp)
    target_compile_features(CBLAnimationBench PRIVATE cxx_std_20)
    target_include_directories(CBLAnimationBench PRIVATE "${CMAKE_SOURCE_DIR}/Test/Fixtures")
    target_link_libraries(CBLAnimationBench PRIVATE CBL::Animation)
    cbl_apply_host_settings(CBLAnimationBench)
    add_test(NAME CBLAnimationBench COMMAND CBLAnimationBench)
    set_tests_properties(CBLAnimationBench PROPERTIES LABELS "bench" TIMEOUT 300)
endif()

# 接触负载 smoke：默认**从不失败**，只在显式 --enforce-contact-gate 且实测 > 3× 预算时返回非零。
# 这是有意为之：CI 机器噪声大，硬门槛会把「机器慢」误报成「代码退化」。
add_test(NAME CBLKernelBenchContact COMMAND CBLKernelBench --contact-only)
set_tests_properties(CBLKernelBenchContact PROPERTIES LABELS "bench" TIMEOUT 600)

# 宿主侧闭环 smoke：同样默认**从不失败**，只打印 A-1..A-4 实测值供归档比对。
add_test(NAME CBLKernelBenchHost COMMAND CBLKernelBench --host-only)
set_tests_properties(CBLKernelBenchHost PROPERTIES LABELS "bench" TIMEOUT 600)
