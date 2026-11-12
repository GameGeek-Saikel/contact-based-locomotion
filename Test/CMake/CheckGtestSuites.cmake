# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file CheckGtestSuites.cmake
# @brief 断言测试目标里仍然存在关键套件（cmake -P 运行，三平台无需额外依赖）。
#
# CTest 的注册粒度是“每个测试目标一项”，套件名因此不再出现在 CTest 清单里；
# 一个套件被删除或改名时，构建与测试都会照常全绿。这里读各目标真实的
# --gtest_list_tests 输出再比对，把“门禁静默消失”变成一次明确的失败。

if(NOT DEFINED CBL_GTEST_BINARIES OR NOT DEFINED CBL_REQUIRED_SUITES)
    message(FATAL_ERROR "CheckGtestSuites：缺少 -DCBL_GTEST_BINARIES / -DCBL_REQUIRED_SUITES")
endif()

string(REPLACE "|" ";" binaries "${CBL_GTEST_BINARIES}")
string(REPLACE "|" ";" required "${CBL_REQUIRED_SUITES}")

set(available "")
foreach(binary IN LISTS binaries)
    if(NOT EXISTS "${binary}")
        message(FATAL_ERROR "检查套件清单时测试目标不存在：${binary}")
    endif()
    execute_process(
        COMMAND "${binary}" --gtest_list_tests
        OUTPUT_VARIABLE listing
        ERROR_VARIABLE listing_errors
        RESULT_VARIABLE listing_result
    )
    if(NOT listing_result EQUAL 0)
        message(FATAL_ERROR "无法列出套件：${binary}（退出码 ${listing_result}）：${listing_errors}")
    endif()
    string(APPEND available "${listing}\n")
endforeach()

set(missing "")
foreach(suite IN LISTS required)
    # gtest 的套件行形如 `InputMerge.`；参数化/类型化套件形如 `GoldenVector/FixedPoint.`。
    string(REGEX MATCH "(^|\n)${suite}([./])" found "${available}")
    if(NOT found)
        list(APPEND missing "${suite}")
    endif()
endforeach()

if(missing)
    message(FATAL_ERROR "缺少测试套件：${missing}")
endif()

message(STATUS "测试套件清单完整（${CBL_REQUIRED_SUITES}）。")
