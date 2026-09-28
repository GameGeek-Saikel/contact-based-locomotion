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
        capi/CblAbiTest.cpp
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
        host/AdversarialGeometryTest.cpp
        host/AnalyticScenariosTest.cpp
        host/ContactReplayTest.cpp
        host/ConventionConsistencyTest.cpp
        host/InvariantEndToEndTest.cpp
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

    # 宿主一致性套件（test/host）复用参考几何适配器（demo/src/Geometry）。
    if(TARGET CBLReferenceGeometry)
        target_link_libraries(CBLKernelTests PRIVATE CBLReferenceGeometry)
    else()
        message(FATAL_ERROR "test/host 需要 CBLReferenceGeometry（CBL_BUILD_KERNEL=ON）。")
    endif()
    cbl_apply_host_settings(CBLKernelTests)
    cbl_link_googletest(CBLKernelTests)

    # M0 退出门槛验收套件（M0-B / B7）：搜索器攻击（§7.5 / S6）、§12.1 连跳三档与
    # 20/60/64/128 tps 一致性、§18 的其余条目与 §5.2 D1–D5。独立目标，既有 300 条不受影响。
    add_executable(CBLAcceptanceTests
        acceptance/BunnyHopTest.cpp
        acceptance/RobustnessTest.cpp
        acceptance/SearcherAttackTest.cpp
        acceptance/SpecAcceptanceTest.cpp
    )
    target_include_directories(CBLAcceptanceTests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(CBLAcceptanceTests PRIVATE CBL::Kernel CBLReferenceGeometry)
    cbl_apply_host_settings(CBLAcceptanceTests)
    cbl_link_googletest(CBLAcceptanceTests)

    # C ABI 纯 C 编译单元烟雾测试：必须由 C 编译器编译，证明 CblAbi.h 是合法 C。
    #
    # 单独小目标的原因：/permissive- 之类的 C++ 专属开关在 C 编译下会触发 MSVC 的
    # D9002 命令行告警（配合 /WX 直接失败），因此这里只加 C 侧需要的开关。
    add_executable(CBLCAbiCSmoke capi/cbl_abi_c_test.c)
    set_target_properties(CBLCAbiCSmoke PROPERTIES
        C_STANDARD 11
        C_STANDARD_REQUIRED ON
        C_EXTENSIONS OFF
        LINKER_LANGUAGE CXX
    )
    target_link_libraries(CBLCAbiCSmoke PRIVATE CBL::Kernel)
    if(MSVC)
        target_compile_options(CBLCAbiCSmoke PRIVATE /W4 /utf-8)
        if(CBL_WARNINGS_AS_ERRORS)
            target_compile_options(CBLCAbiCSmoke PRIVATE /WX)
        endif()
    else()
        target_compile_options(CBLCAbiCSmoke PRIVATE -Wall -Wextra -Wpedantic)
        if(CBL_WARNINGS_AS_ERRORS)
            target_compile_options(CBLCAbiCSmoke PRIVATE -Werror)
        endif()
    endif()
    add_test(NAME CBLCAbiCSmoke COMMAND CBLCAbiCSmoke)
    set_tests_properties(CBLCAbiCSmoke PROPERTIES LABELS "kernel;capi")
endif()
