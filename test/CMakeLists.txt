# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file test/CMakeLists.txt
# @brief 工程框架与 3D 测试场景的测试目标。

add_executable(CBLFrameworkTests
    framework/FrameworkSanityTest.cpp
)

cbl_apply_host_settings(CBLFrameworkTests)
cbl_link_googletest(CBLFrameworkTests)

# 内核测试：依赖可用性、数据架构、误差预算与一致性（后续阶段继续扩充）。
if(CBL_BUILD_KERNEL)
    add_executable(CBLKernelTests
        authority/AuthorityArbitrationTest.cpp
        contact/ContactBudgetTest.cpp
        contact/ContactContractTest.cpp
        contact/ImpulseSolveTest.cpp
        contact/PeerCouplingTest.cpp
        contact/PodPaddingTest.cpp
        contact/SlideTest.cpp
        contact/SupportFrameTest.cpp
        consistency/ErrorBudgetTest.cpp
        consistency/FixedGoldenVectorTest.cpp
        consistency/GoldenVectorTest.cpp
        consistency/NoSpeedGainTest.cpp
        consistency/ReplayTest.cpp
        consistency/RollbackTest.cpp
        consistency/TickRateMatrixTest.cpp
        ecs/ComponentSchemaTest.cpp
        ecs/ConformanceKitTest.cpp
        ecs/SystemTableTest.cpp
        fixed/FixedMathTest.cpp
        fixed/QuantizationTest.cpp
        framework/KernelDependencyTest.cpp
        impulse/EnergyBudgetTest.cpp
        impulse/FixedIntegratorTest.cpp
        impulse/IntegratorTest.cpp
        impulse/IntegratorTermsTest.cpp
        state/CanonicalStateTest.cpp
        time/StepScheduleTest.cpp
        time/TickClockTest.cpp
    )

    # 测试替身世界（support/）走测试目录的包含根。
    target_include_directories(CBLKernelTests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(CBLKernelTests PRIVATE CBL::Kernel)
    cbl_apply_host_settings(CBLKernelTests)
    cbl_link_googletest(CBLKernelTests)
endif()
