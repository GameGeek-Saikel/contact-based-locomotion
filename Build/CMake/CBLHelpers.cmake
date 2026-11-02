# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file CBLHelpers.cmake
# @brief CBL 目标的统一编译设置。

# 套用语言标准与警告门禁，不涉及异常模型。
#
# @param InTarget 目标名。
function(cbl_apply_base_settings InTarget)
    target_compile_features(${InTarget} PUBLIC cxx_std_20)
    set_target_properties(${InTarget} PROPERTIES
        CXX_EXTENSIONS OFF
        CXX_STANDARD 20
        CXX_STANDARD_REQUIRED ON
        POSITION_INDEPENDENT_CODE ON
    )

    if(MSVC)
        target_compile_options(${InTarget} PRIVATE /W4 /permissive- /utf-8 /Zc:__cplusplus)
        if(CBL_WARNINGS_AS_ERRORS)
            target_compile_options(${InTarget} PRIVATE /WX)
        endif()
    else()
        target_compile_options(${InTarget} PRIVATE -Wall -Wextra -Wpedantic)
        if(CBL_WARNINGS_AS_ERRORS)
            target_compile_options(${InTarget} PRIVATE -Werror)
        endif()
    endif()
endfunction()

# 库目标设置：警告门禁 + 关闭 C++ 异常（手册 5.1）。
#
# @param InTarget 目标名。
function(cbl_apply_library_settings InTarget)
    cbl_apply_base_settings(${InTarget})

    if(CBL_DISABLE_EXCEPTIONS)
        if(MSVC)
            target_compile_options(${InTarget} PRIVATE /EHs-c-)
        else()
            target_compile_options(${InTarget} PRIVATE -fno-exceptions)
        endif()
    endif()
endfunction()

# 宿主侧目标设置：警告门禁 + 保留异常模型。
#
# 测试、Demo 与工具属于宿主侧，标准库与 GoogleTest 需要异常展开语义；
# 只有内核库目标按手册 5.1 关闭异常。
#
# @param InTarget 目标名。
function(cbl_apply_host_settings InTarget)
    cbl_apply_base_settings(${InTarget})

    if(MSVC)
        target_compile_options(${InTarget} PRIVATE /EHsc)
    endif()
endfunction()

# 声明并取得 GoogleTest，仅供测试目标链接。
#
# @param InTarget 测试目标名。
function(cbl_link_googletest InTarget)
    include(FetchContent)

    FetchContent_Declare(googletest
        GIT_REPOSITORY ${CBL_GOOGLETEST_REPOSITORY}
        GIT_TAG        ${CBL_GOOGLETEST_TAG}
        GIT_SHALLOW    TRUE
    )

    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)

    FetchContent_MakeAvailable(googletest)

    # 顶层在 CBL_DISABLE_EXCEPTIONS=ON 时移除了默认的 /EHsc，第三方 GoogleTest 需显式恢复。
    if(MSVC AND CBL_DISABLE_EXCEPTIONS)
        foreach(GTestTarget gtest gtest_main)
            if(TARGET ${GTestTarget})
                target_compile_options(${GTestTarget} PRIVATE /EHsc)
            endif()
        endforeach()
    endif()

    target_include_directories(${InTarget} SYSTEM PRIVATE ${gtest_SOURCE_DIR}/include)
    target_link_libraries(${InTarget} PRIVATE GTest::gtest_main)

    include(GoogleTest)
    gtest_discover_tests(${InTarget})
endfunction()

#[[ 头文件自包含检查（手册 2.2.1）

    为目录下每个头文件生成一个「只包含它」的探针源文件并编译，
    用来验证头文件不依赖任何额外的包含顺序或前置声明。

    @param InTarget         生成的 OBJECT 目标名。
    @param InHeaderRoot     头文件根目录：探针按该目录 glob 头文件。
    @param InIncludePrefix  可选。探针 #include 的目录前缀（不带尾斜杠），用于包含根
                            高于头文件根的场合，例如 Cbl 或 Host/Geometry。
    @param InSettingsTarget 承载包含目录与编译定义的接口目标。
#]]
function(cbl_add_header_self_containment_check InTarget InHeaderRoot InSettingsTarget)
    # 第四个参数可选：探针里 #include 的前缀，缺省表示包含根就是头文件根。
    set(include_prefix "${ARGV3}")
    # 前缀按目录形式传入（不带尾斜杠），这里补上，避免拼成 CblAbi/... 这种错路径。
    if(include_prefix)
        set(include_prefix "${include_prefix}/")
    endif()
    # 扩展名必须与仓库实际使用的头文件一致：只 glob *.h 会让 .hpp/.inl/.hxx 悄悄逃过检查。
    # file(GLOB_RECURSE) 接受多个模式，逐个列出比事后补漏可靠。
    file(GLOB_RECURSE headers CONFIGURE_DEPENDS
        "${InHeaderRoot}/*.h"
        "${InHeaderRoot}/*.hpp"
        "${InHeaderRoot}/*.hxx"
        "${InHeaderRoot}/*.inl"
    )
    if(NOT headers)
        message(WARNING "cbl_add_header_self_containment_check: ${InHeaderRoot} 下没有头文件。")
        return()
    endif()

    set(probe_dir "${CMAKE_CURRENT_BINARY_DIR}/${InTarget}")
    file(MAKE_DIRECTORY "${probe_dir}")

    set(probes "")
    foreach(header IN LISTS headers)
        file(RELATIVE_PATH relative "${InHeaderRoot}" "${header}")
        string(REPLACE "/" "_" probe_name "${relative}")
        string(REPLACE "." "_" probe_name "${probe_name}")
        set(probe "${probe_dir}/probe_${probe_name}.cpp")
        file(WRITE "${probe}" "#include <${include_prefix}${relative}>\n")

        # 探针是配置期生成的，编译器不会为它记录头文件依赖，
        # 因此显式声明 OBJECT_DEPENDS，否则改动头文件不会触发重新检查。
        set_source_files_properties("${probe}" PROPERTIES OBJECT_DEPENDS "${header}")

        list(APPEND probes "${probe}")
    endforeach()

    add_library(${InTarget} OBJECT ${probes})
    cbl_apply_host_settings(${InTarget})
    target_link_libraries(${InTarget} PRIVATE ${InSettingsTarget})

    list(LENGTH probes probe_count)
    message(STATUS "头文件自包含检查: ${InTarget} 覆盖 ${probe_count} 个头文件")
endfunction()

# 链接闭包依赖断言：沿 LINK_LIBRARIES 与 INTERFACE_LINK_LIBRARIES 遍历，命中禁止项即失败。
#
# 只看直接链接不够：设置目标以 INTERFACE 形态传播出去的依赖同样进最终链接，漏掉它等于
# 白名单可以被一条间接路径绕开。
#
# @param InTarget 目标名。
# @param ...      禁止出现在链接闭包里的目标名（大小写不敏感，支持 CBL::X 形式）。
function(cbl_assert_link_closure_excludes InTarget)
    if(NOT TARGET "${InTarget}")
        message(FATAL_ERROR "cbl_assert_link_closure_excludes: target not found: ${InTarget}")
    endif()
    set(forbidden ${ARGN})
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
            string(TOLOWER "${token}" forbidden_lower)
            if(lower STREQUAL forbidden_lower OR lower MATCHES "(^|::)${forbidden_lower}($|::)")
                message(FATAL_ERROR
                    "${InTarget} 的链接闭包里出现禁止依赖：${current}（禁止项 ${token}）。")
            endif()
        endforeach()
        get_target_property(inherited ${current} INTERFACE_LINK_LIBRARIES)
        if(inherited)
            list(APPEND pending ${inherited})
        endif()
    endwhile()
endfunction()

# 内核目标设置：警告门禁 + 关闭异常 + 关闭 RTTI + 浮点纪律。
#
# 手册 5.1 / 5.2：内核不使用 C++ 异常与 RTTI。
# 浮点纪律：FMA 收缩是跨平台结果不一致的头号来源，因此显式关闭收缩与快速数学，
# 只保留 IEEE-754 的逐操作语义。
#
# @param InTarget 目标名。
function(cbl_apply_kernel_settings InTarget)
    cbl_apply_library_settings(${InTarget})

    if(CBL_DISABLE_RTTI)
        if(MSVC)
            target_compile_options(${InTarget} PRIVATE /GR-)
        else()
            target_compile_options(${InTarget} PRIVATE -fno-rtti)
        endif()
    endif()

    if(CBL_STRICT_FP)
        if(MSVC)
            target_compile_options(${InTarget} PRIVATE /fp:precise)
        else()
            target_compile_options(${InTarget} PRIVATE -ffp-contract=off -fno-fast-math)
        endif()
    endif()

    # 严格别名：内核的 C ABI 门面（Cbl/Abi/CblAbi.cpp）用布局冻结的零拷贝重解释
    # （CblCollisionSnapshot ↔ CollisionSnapshotT<64, 512>）以避免逐接触 38 KB 拷贝。
    # 按标准，通过「另一种类型的左值」访问对象落在严格别名规则之外（只有 char/byte 例外），
    # 在 -O2 + -fstrict-aliasing 下理论上可被误优化；显式关闭该优化把「理论上」变成「确定不动」。
    # 代价仅是放弃基于类型别名的优化，远小于静态布局映射被误编译的风险。
    #
    # 判据按**编译器 ID** 而不是 CMake 的 MSVC 变量：clang-cl 会把 MSVC 置为真（前端仿真），
    # 但它走的是 LLVM 的 TBAA，同样需要关；真正的 cl.exe 不做同类别名优化，不加也不接受该开关。
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${InTarget} PRIVATE -fno-strict-aliasing)
    endif()
endfunction()

# 内核约束门禁：校验链接依赖落在白名单内，并注册静态检查测试。
#
# 白名单只有经认证的第三方实现（CNL、xxHash）与内核自身的设置目标；
# 其他依赖必须先进入 Docs/ReuseAndDependencies.md 的白名单。
#
# 只看目标自身的 LINK_LIBRARIES 不够：CBLKernelSettings 是 INTERFACE 目标，它 PUBLIC 传播出去的
# 接口依赖（INTERFACE_LINK_LIBRARIES）同样会进最终链接。在设置目标上挂一个新的第三方依赖就能整条
# 绕过白名单，因此这里沿 INTERFACE_LINK_LIBRARIES 做一次可达性遍历，把传递依赖一并校验。
# 生成器表达式（$<...>）解析不出目标名，同样按白名单之外的依赖拒绝——宁可让人显式确认一次。
#
# @param InTarget 内核目标名。
function(cbl_add_kernel_constraint_check InTarget)
    get_target_property(KernelLinks ${InTarget} LINK_LIBRARIES)
    if(KernelLinks)
        # 直接依赖与传递依赖分开记录：报错时能指出依赖是从哪条路进来的。
        set(link_candidates "${KernelLinks}")
        set(inherited_links "")
        set(pending_links "${KernelLinks}")
        while(pending_links)
            list(POP_FRONT pending_links current_link)
            if(NOT TARGET "${current_link}")
                continue()
            endif()
            get_target_property(current_interface_links ${current_link} INTERFACE_LINK_LIBRARIES)
            if(NOT current_interface_links)
                continue()
            endif()
            foreach(interface_link IN LISTS current_interface_links)
                if(NOT interface_link IN_LIST link_candidates)
                    list(APPEND link_candidates "${interface_link}")
                    list(APPEND inherited_links "${interface_link}")
                    list(APPEND pending_links "${interface_link}")
                endif()
            endforeach()
        endwhile()

        foreach(KernelLink IN LISTS link_candidates)
            if(NOT KernelLink MATCHES "^(CBLKernelSettings|CBL::Cnl|CBL::XxHash|CBL_Cnl|CBL_XxHash)$")
                if(KernelLink IN_LIST inherited_links)
                    message(FATAL_ERROR "内核目标 ${InTarget} 的设置目标传递引入了白名单之外的依赖: ${KernelLink}")
                else()
                    message(FATAL_ERROR "内核目标 ${InTarget} 引入了白名单之外的依赖: ${KernelLink}")
                endif()
            endif()
        endforeach()
    endif()

    if(CBL_BUILD_TESTS)
        add_test(NAME KernelConstraints
            COMMAND "${CMAKE_COMMAND}"
                "-DCBL_KERNEL_ROOT=${CMAKE_CURRENT_SOURCE_DIR}"
                -P "${CBL_BUILD_DIR}/CMake/CheckKernelConstraints.cmake"
        )
        set_tests_properties(KernelConstraints PROPERTIES LABELS "kernel;constraints")

        # 源码模式扫描：本地可执行的静态守卫清单（[[nodiscard]] void、死常量，见
        # Build/lint-source-patterns.ps1）。编译侧本地还有 Build/build-clang.ps1（clang-cl + GNU 严格集）；
        # 这条与 KernelConstraints 一起把"本地过、CI 炸"的静态盲区前移。CI 三个系统的 runner 都自带 pwsh。
        #
        # 运行时优先 pwsh（PowerShell 7）：启动快、跨平台同源。脚本本身不依赖 PS7 专属语法，
        # 因此没有 pwsh 的机器退回系统自带的 powershell.exe 也能跑（CI 三个系统的 runner 都自带 pwsh）。
        # 变量名带版本后缀是有意的：旧缓存里可能存着另一条路径，换名可避免复用。
        if(DEFINED CBL_PWSH_EXECUTABLE AND NOT EXISTS "${CBL_PWSH_EXECUTABLE}")
            unset(CBL_PWSH_EXECUTABLE CACHE)
        endif()
        if(DEFINED CBL_PWSH7_EXECUTABLE AND NOT EXISTS "${CBL_PWSH7_EXECUTABLE}")
            unset(CBL_PWSH7_EXECUTABLE CACHE)
        endif()
        find_program(CBL_PWSH7_EXECUTABLE NAMES pwsh)
        if(NOT CBL_PWSH7_EXECUTABLE)
            find_program(CBL_PWSH7_EXECUTABLE NAMES powershell
                PATHS "$ENV{SystemRoot}/System32/WindowsPowerShell/v1.0" NO_DEFAULT_PATH)
        endif()
        if(NOT CBL_PWSH7_EXECUTABLE OR NOT EXISTS "${CBL_PWSH7_EXECUTABLE}")
            message(FATAL_ERROR "未找到 pwsh/powershell：SourcePatterns 源码模式门禁无法注册。"
                " 安装 PowerShell 7（winget install --id Microsoft.PowerShell），或用 -DCBL_BUILD_TESTS=OFF 关闭测试注册。")
        endif()
        add_test(NAME SourcePatterns
            COMMAND "${CBL_PWSH7_EXECUTABLE}" -NoProfile -ExecutionPolicy Bypass
                -File "${CBL_BUILD_DIR}/lint-source-patterns.ps1"
                -Root "${CMAKE_SOURCE_DIR}"
        )
        set_tests_properties(SourcePatterns PROPERTIES LABELS "kernel;constraints")
    endif()
endfunction()
