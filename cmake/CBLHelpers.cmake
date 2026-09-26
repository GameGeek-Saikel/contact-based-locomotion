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
