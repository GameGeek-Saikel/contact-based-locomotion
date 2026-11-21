# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Test/CMakeLists.txt
# @brief 工程框架与 3D 测试场景的测试目标。

add_executable(CBLFrameworkTests
    Framework/FrameworkSanityTest.cpp
)

cbl_apply_host_settings(CBLFrameworkTests)
cbl_link_googletest(CBLFrameworkTests "framework")

# PCMF 动画层测试：只依赖 Cbl 的动画/协同层，不链接 SDL/glTF/渲染。
if(TARGET CBL::Pcmf)
    add_executable(CBLPcmfTests
        Pcmf/PcmfTests.cpp
    )
    target_link_libraries(CBLPcmfTests PRIVATE CBL::Pcmf CBL::PcmfReference)
    cbl_apply_host_settings(CBLPcmfTests)
    cbl_link_googletest(CBLPcmfTests "pcmf")
endif()

# PCML 宿主回环（纯动画预览）测试：不链接 SDL。
if(TARGET CBL::Pcml)
    add_executable(CBLPcmlTests
        Demo/PcmlTest.cpp
    )
    target_link_libraries(CBLPcmlTests PRIVATE CBL::Pcml)
    cbl_apply_host_settings(CBLPcmlTests)
    cbl_link_googletest(CBLPcmlTests "pcml")
endif()

# 协同层调度测试：只依赖协同层契约与调度器，不链接引擎/动画。
if(TARGET CBL::Coupling)
    add_executable(CBLMotionCouplingTests
        Coupling/MotionSchedulerTest.cpp
    )
    target_link_libraries(CBLMotionCouplingTests PRIVATE CBL::Coupling)
    cbl_apply_host_settings(CBLMotionCouplingTests)
    cbl_link_googletest(CBLMotionCouplingTests "coupling")
endif()

# 动画运行时测试：只依赖 CBL::Animation，不链接 SDL/glTF/渲染。
if(TARGET CBL::Animation)
    add_executable(CBLAnimationTests
        Animation/AnimationTests.cpp
        Animation/FootAnchorTest.cpp
        Animation/FootGroundingTest.cpp
    )
    target_include_directories(CBLAnimationTests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/Fixtures")
    target_link_libraries(CBLAnimationTests PRIVATE CBL::Animation)
    if(TARGET CBL::MotionCoupling)
        target_sources(CBLAnimationTests PRIVATE Animation/CouplingBridgeTest.cpp)
        target_link_libraries(CBLAnimationTests PRIVATE CBL::MotionCoupling)
    endif()
    cbl_apply_host_settings(CBLAnimationTests)
    if(MSVC)
        target_compile_definitions(CBLAnimationTests PRIVATE _CRT_SECURE_NO_WARNINGS)
    endif()
    cbl_link_googletest(CBLAnimationTests "animation")
endif()

# §5.2 D5 的配置期形式：内核测试目标（含其全部传递依赖）不得链接任何引擎 / 图形库。
# 运行期观测不到「没有链接某个库」，所以这条构建事实只能钉在配置期：链接闭包里一旦出现
# 引擎 / 图形库目标，配置直接失败，而不是等到某个平台上因为多了一个库而静默改变行为。
function(cbl_assert_no_engine_dependency InTarget)
    set(forbidden "sdl" "glad" "glfw" "imgui" "glm" "vulkan" "opengl" "directx" "d3d" "demo")
    set(pending "")
    get_target_property(direct_links ${InTarget} LINK_LIBRARIES)
    if(direct_links)
        list(APPEND pending ${direct_links})
    endif()
    set(visited "")
    while(pending)
        list(POP_FRONT pending current)
        if(current IN_LIST visited)
            continue()
        endif()
        list(APPEND visited "${current}")
        if(NOT TARGET "${current}")
            continue()
        endif()
        string(TOLOWER "${current}" lower)
        foreach(token IN LISTS forbidden)
            if(lower MATCHES "${token}")
                message(FATAL_ERROR
                    "内核测试目标 ${InTarget} 的链接闭包里出现了引擎 / 图形库目标：${current}（规范 §5.2 D5）。")
            endif()
        endforeach()
        get_target_property(inherited ${current} INTERFACE_LINK_LIBRARIES)
        if(inherited)
            list(APPEND pending ${inherited})
        endif()
    endwhile()
endfunction()

# 内核测试：依赖可用性、数据架构、误差预算与一致性（后续阶段继续扩充）。
if(CBL_BUILD_KERNEL)
    # ===== 测试替身（fixtures）=====
    # 公共测试替身放在 Test/Fixtures 下，只暴露**一个**包含根，
    # 因此所有消费者一律写 <Cbl/Tests/...>，不再出现 <support/...>、<Host/...>、
    # <Acceptance/...> 这类按目录编出来的假包名。
    add_library(CBLTestFixtures INTERFACE)
    add_library(CBL::TestFixtures ALIAS CBLTestFixtures)
    target_include_directories(CBLTestFixtures INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/Fixtures")
    target_link_libraries(CBLTestFixtures INTERFACE CBL::Kernel)

    add_executable(CBLKernelTests
        Authority/AuthorityArbitrationTest.cpp
        Capi/CblAbiTest.cpp
        Contact/ContactBudgetTest.cpp
        Contact/ContactContractTest.cpp
        Contact/EquilibriumSolverTest.cpp
        Contact/ImpulseSolveTest.cpp
        Contact/PeerCouplingTest.cpp
        Contact/PodPaddingTest.cpp
        Contact/SlideTest.cpp
        Contact/SupportFrameTest.cpp
        Consistency/ErrorBudgetTest.cpp
        Consistency/GoldenVectorTest.cpp
        Consistency/NoSpeedGainTest.cpp
        Consistency/ReplayTest.cpp
        Consistency/RollbackTest.cpp
        Consistency/TickRateMatrixTest.cpp
        Coupling/CouplingContractTest.cpp
        Coupling/CouplingTest.cpp
        Data/LdfTest.cpp
        Demo/FootAnchorSlipTest.cpp
        Demo/GroundFollowTest.cpp
        Demo/HostBackendTest.cpp
        Ecs/ComponentSchemaTest.cpp
        Ecs/ConformanceKitTest.cpp
        Ecs/SystemTableTest.cpp
        Fixed/FixedMathTest.cpp
        Fixed/QuantizationTest.cpp
        Framework/KernelDependencyTest.cpp
        Host/AdversarialGeometryTest.cpp
        Host/AnalyticScenariosTest.cpp
        Host/ContactReplayTest.cpp
        Host/ConventionConsistencyTest.cpp
        Host/InvariantEndToEndTest.cpp
        Impulse/EnergyBudgetTest.cpp
        Impulse/ForcedMomentumTest.cpp
        Impulse/IntegratorTest.cpp
        Impulse/IntegratorTermsTest.cpp
        Kernel/KernelHardeningTest.cpp
        Locomotion/ImpulseProfileTest.cpp
        Locomotion/InputMergeTest.cpp
        Locomotion/LocomotionPatternTest.cpp
        Morphology/HexapodTest.cpp
        State/CanonicalStateTest.cpp
        Time/StepScheduleTest.cpp
        Time/TickClockTest.cpp
    )

    # 测试替身与宿主参考几何适配器（Demo/Reference/Host/Geometry）：两者都是内核测试的私有依赖。
    target_link_libraries(CBLKernelTests PRIVATE CBL::TestFixtures CBL::Coupling)
    # Test/Fixtures 的宿主场景装配依赖参考几何适配器；Test/Demo 的端到端套件还依赖无引擎宿主后端。
    if(TARGET CBL::HostBackend)
        target_link_libraries(CBLTestFixtures INTERFACE CBL::HostGeometry CBL::HostBackend)
    else()
        message(FATAL_ERROR "Test/Fixtures 的宿主场景装配需要 CBL::HostGeometry 与 CBL::HostBackend（CBL_BUILD_KERNEL=ON）。")
    endif()
    cbl_assert_no_engine_dependency(CBLKernelTests)
    cbl_apply_host_settings(CBLKernelTests)
    cbl_link_googletest(CBLKernelTests "kernel")

    # M0 退出门槛验收套件（M0-B / B7）：搜索器攻击（§7.5 / S6）、§12.1 连跳三档与
    # 20/60/64/128 tps 一致性、§18 的其余条目与 §5.2 D1–D5。独立目标，既有 300 条不受影响。
    add_executable(CBLAcceptanceTests
        Acceptance/BunnyHopTest.cpp
        Acceptance/RobustnessTest.cpp
        Acceptance/SearcherAttackTest.cpp
        Acceptance/SpecAcceptanceTest.cpp
    )
    target_link_libraries(CBLAcceptanceTests PRIVATE CBL::TestFixtures)
    cbl_assert_no_engine_dependency(CBLAcceptanceTests)
    cbl_apply_host_settings(CBLAcceptanceTests)
    cbl_link_googletest(CBLAcceptanceTests "acceptance")

    # 测试清单守卫：CTest 每目标只有一项，套件被删除/改名不会让构建或测试变红。
    # 这里读各目标真实的 --gtest_list_tests 输出，要求关键门禁套件仍然存在。
    add_test(NAME GtestSuites
        COMMAND "${CMAKE_COMMAND}"
            "-DCBL_GTEST_BINARIES=$<TARGET_FILE:CBLKernelTests>|$<TARGET_FILE:CBLAcceptanceTests>"
            "-DCBL_REQUIRED_SUITES=InputMerge|ImpulseProfile|LocomotionPattern|ForcedMomentum|FootAnchorSlip|HostBackend|HostAdversarial|HostAnalytic|HostReplay|HostConvention|HostInvariant|CouplingContract|GoldenVector|BunnyHop|Robustness|SearcherAttack|SpecAcceptance"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/CMake/CheckGtestSuites.cmake"
    )
    set_tests_properties(GtestSuites PROPERTIES LABELS "kernel;constraints")

    # 跨平台位一致性的外部证据：定点黄金向量单独成一个 CTest 项，三平台同名。
    # 用例名是类型化套件：GoldenVector/FixedPoint（TYPED_TEST 的类型后缀进入套件名）。
    add_test(NAME GoldenVectorFixedPoint COMMAND CBLKernelTests --gtest_filter=GoldenVector/FixedPoint.*)
    set_tests_properties(GoldenVectorFixedPoint PROPERTIES LABELS "kernel;constraints")

    # C ABI 纯 C 编译单元烟雾测试：必须由 C 编译器编译，证明 CblAbi.h 是合法 C。
    #
    # 单独小目标的原因：/permissive- 之类的 C++ 专属开关在 C 编译下会触发 MSVC 的
    # D9002 命令行告警（配合 /WX 直接失败），因此这里只加 C 侧需要的开关。
    add_executable(CBLCAbiCSmoke Capi/cbl_abi_c_test.c)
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
