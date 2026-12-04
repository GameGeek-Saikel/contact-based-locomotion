# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file CheckKernelConstraints.cmake
# @brief 内核静态约束检查：以 cmake -P 运行，三平台无需额外依赖。
#
# 检查项来自《C++ 开发手册》与《CBL 内核数据架构》：
# 关闭异常与 RTTI、确定性（不读挂钟、不用随机源与 std::hash）、
# 不使用非标准扩展、不引入白名单之外的库、文件头与头文件防护。
# 单行规则如需豁免，在该行写 "// CBL-ALLOW: <理由>"。

if(NOT DEFINED CBL_KERNEL_ROOT)
    message(FATAL_ERROR "CBL_KERNEL_ROOT 未定义")
endif()

# 扩展名覆盖仓库实际使用的头文件与源文件：少列一个扩展名，那批文件就会整批逃过下面的检查。
# 头与实现同在 Cbl/ 下，因此一个根目录配多个扩展名即可覆盖全部内核源码。
file(GLOB_RECURSE kernel_sources
    "${CBL_KERNEL_ROOT}/*.h"
    "${CBL_KERNEL_ROOT}/*.hpp"
    "${CBL_KERNEL_ROOT}/*.hxx"
    "${CBL_KERNEL_ROOT}/*.inl"
    "${CBL_KERNEL_ROOT}/*.cpp"
    "${CBL_KERNEL_ROOT}/*.cc"
    "${CBL_KERNEL_ROOT}/*.cxx"
    "${CBL_KERNEL_ROOT}/*.c")

# The PCMF animation layer lives under Cbl/ but is floating-point and uses trig by design;
# the fixed-point kernel constraints do not apply to it. It has its own build/tests and is
# never linked into the kernel target.
list(FILTER kernel_sources EXCLUDE REGEX "/Cbl/Animation/")

list(LENGTH kernel_sources source_count)
if(source_count EQUAL 0)
    message(FATAL_ERROR "内核源文件为空：${CBL_KERNEL_ROOT}")
endif()

# 关键字模式统一加标识符边界，避免 retry / catchup 之类的误报。
set(forbidden_patterns
    "(^|[^A-Za-z_0-9])throw([ \t]|\\()"
    "(^|[^A-Za-z_0-9])try[ \t]*\\{"
    "(^|[^A-Za-z_0-9])catch[ \t]*\\("
    "(^|[^A-Za-z_0-9])dynamic_cast"
    "(^|[^A-Za-z_0-9])typeid[ \t]*\\("
    "(^|[^A-Za-z_0-9])long[ \t]+double"
    "(^|[^A-Za-z_0-9])using[ \t]+namespace"
    "(^|[^A-Za-z_0-9])std::hash"
    "(^|[^A-Za-z_0-9])std::rand"
    "(^|[^A-Za-z_0-9])std::random"
    "(^|[^A-Za-z_0-9])system_clock"
    "__int128"
    "__builtin_"
    "__attribute__"
    "(^|[^A-Za-z_0-9])time[ \t]*\\("
    "(^|[^A-Za-z_0-9])sin[ \t]*\\("
    "(^|[^A-Za-z_0-9])cos[ \t]*\\("
    "(^|[^A-Za-z_0-9])tan[ \t]*\\("
    "(^|[^A-Za-z_0-9])exp[ \t]*\\("
    "(^|[^A-Za-z_0-9])log[ \t]*\\("
    "(^|[^A-Za-z_0-9])pow[ \t]*\\("
    "(^|[^A-Za-z_0-9])atan[ \t]*\\("
    # 同族但躲开了上面前缀边界的名字：exp2 / log2 只是换了个底，与 exp / log 同样不保证逐位一致。
    "(^|[^A-Za-z_0-9])exp2[ \t]*\\("
    "(^|[^A-Za-z_0-9])log2[ \t]*\\("
    "(^|[^A-Za-z_0-9])expm1[ \t]*\\("
    "(^|[^A-Za-z_0-9])log1p[ \t]*\\("
    # hypot / cbrt 只承诺「近似正确」，跨 C 库可差 1 ulp；量化前的最后一位因此不可复现。
    # 需要模长时写 sqrt(x*x + y*y)：sqrt 由 IEEE-754 规定为正确舍入。
    "(^|[^A-Za-z_0-9])hypot[ \t]*\\("
    "(^|[^A-Za-z_0-9])cbrt[ \t]*\\("
    "#include[ \t]*[<\"]glm/"
    "#include[ \t]*<iostream>"
)

set(violations "")

foreach(source IN LISTS kernel_sources)
    file(READ "${source}" raw)

    # 文件头：仓库统一 SPDX 三行头。
    if(NOT raw MATCHES "^// CBL - Contact-Based Locomotion")
        list(APPEND violations "${source}: 缺少仓库文件头")
    endif()

    # 头文件扩展名同样要全覆盖：漏掉的扩展名会连带跳过 #pragma once 检查。
    if(source MATCHES "\\.(h|hpp|hxx|inl)$")
        if(NOT raw MATCHES "#pragma once")
            list(APPEND violations "${source}: 头文件缺少 #pragma once")
        endif()
    endif()

    # 需要检查的是代码本体：先剔除整行豁免，再剔除注释。
    #
    # 必须按「整行」用正则剔除，不能先把 \n 换成 ; 再逐项过滤：CMake 的列表在 ; 处也会切分，
    # 于是含分号的语句行被切成多段，带标记的尾段被丢掉、语句本体却留了下来——豁免静默失效。
    # 而含 CBL-ALLOW 的语句行几乎都以 ; 结尾，这条路径一旦走错，豁免机制就只是碰巧生效。
    if(NOT raw MATCHES "\n$")
        string(APPEND raw "\n")
    endif()
    string(REGEX REPLACE "[^\n]*CBL-ALLOW:[^\n]*\n" "" code_lines "${raw}")

    string(REGEX REPLACE "/\\*([^*]|\\*+[^*/])*\\*+/" "" code "${code_lines}")
    string(REGEX REPLACE "//[^\n]*" "" code "${code}")

    foreach(pattern IN LISTS forbidden_patterns)
        string(REGEX MATCH "${pattern}" hit "${code}")
        if(NOT hit STREQUAL "")
            list(APPEND violations "${source}: 命中禁用模式 ${pattern}")
        endif()
    endforeach()

    # 额外规则：std::numeric_limits 不允许出现在比较表达式里（<、>、<=、>=）。
    #
    # 理由：这类比较极易"因类型范围而恒真/恒假"，GCC 用 -Werror=type-limits 直接拒绝编译，
    # 而 MSVC 不报——属于"本地过、CI 炸"的典型盲区。与 lowest()/max() 的相等判断不受影响。
    # 合法的饱和/溢出检查请在那一行写 "// CBL-ALLOW: <理由>" 豁免。
    string(REPLACE "\n" ";" code_lines_list "${code}")
    foreach(code_line IN LISTS code_lines_list)
        if(NOT code_line MATCHES "std::numeric_limits")
            continue()
        endif()
        # 先剥掉模板参数（两遍以覆盖一层嵌套），剩下的 < > 才可能是比较运算符。
        string(REGEX REPLACE "[A-Za-z_][A-Za-z_0-9:]*[ \\t]*<[^<>]*>" "" stripped "${code_line}")
        string(REGEX REPLACE "[A-Za-z_][A-Za-z_0-9:]*[ \\t]*<[^<>]*>" "" stripped "${stripped}")
        if(stripped MATCHES "[^<>=!-][<>]=?([^<>=]|$)")
            string(STRIP "${code_line}" pretty)
            list(APPEND violations "${source}: std::numeric_limits 出现在比较表达式中：${pretty}")
        endif()
    endforeach()
endforeach()

if(violations)
    foreach(violation IN LISTS violations)
        message(SEND_ERROR "${violation}")
    endforeach()
    message(FATAL_ERROR "内核约束检查失败：${source_count} 个文件中存在违规。")
endif()

message(STATUS "内核约束检查通过：${source_count} 个文件。")
