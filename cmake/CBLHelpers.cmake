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
    @param InHeaderRoot     头文件根目录，探针以该目录为包含根。
    @param InSettingsTarget 承载包含目录与编译定义的接口目标。
#]]
function(cbl_add_header_self_containment_check InTarget InHeaderRoot InSettingsTarget)
    file(GLOB_RECURSE headers CONFIGURE_DEPENDS "${InHeaderRoot}/*.h")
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
        file(WRITE "${probe}" "#include <${relative}>\n")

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
