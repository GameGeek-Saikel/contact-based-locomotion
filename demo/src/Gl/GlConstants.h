// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file GlConstants.h
// @brief 补齐 <GL/gl.h> 未提供、OpenGL 1.5 及更高版本才引入的常量。
//
// Windows 自带的 <GL/gl.h> 只覆盖 OpenGL 1.1。这里按 OpenGL 官方头文件的
// 拼写与取值补齐本项目用到的常量。此处的宏是外部 C API 的既有契约，
// 不对应本项目的自有常量，因此不受「用 constexpr 替代宏」这一编码规则约束。

#pragma once

#ifndef GL_ARRAY_BUFFER
#  define GL_ARRAY_BUFFER 0x8892
#endif

#ifndef GL_ELEMENT_ARRAY_BUFFER
#  define GL_ELEMENT_ARRAY_BUFFER 0x8893
#endif

#ifndef GL_STREAM_DRAW
#  define GL_STREAM_DRAW 0x88E0
#endif

#ifndef GL_STATIC_DRAW
#  define GL_STATIC_DRAW 0x88E4
#endif

#ifndef GL_DYNAMIC_DRAW
#  define GL_DYNAMIC_DRAW 0x88E8
#endif

#ifndef GL_FRAGMENT_SHADER
#  define GL_FRAGMENT_SHADER 0x8B30
#endif

#ifndef GL_VERTEX_SHADER
#  define GL_VERTEX_SHADER 0x8B31
#endif

#ifndef GL_COMPILE_STATUS
#  define GL_COMPILE_STATUS 0x8B81
#endif

#ifndef GL_LINK_STATUS
#  define GL_LINK_STATUS 0x8B82
#endif

#ifndef GL_INFO_LOG_LENGTH
#  define GL_INFO_LOG_LENGTH 0x8B84
#endif

#ifndef GL_MULTISAMPLE
#  define GL_MULTISAMPLE 0x809D
#endif

#ifndef GL_TEXTURE0
#  define GL_TEXTURE0 0x84C0
#endif

#ifndef GL_CLAMP_TO_EDGE
#  define GL_CLAMP_TO_EDGE 0x812F
#endif

#ifndef GL_MIRRORED_REPEAT
#  define GL_MIRRORED_REPEAT 0x8370
#endif

#ifndef GL_RGBA8
#  define GL_RGBA8 0x8058
#endif

#ifndef GL_SRGB8_ALPHA8
#  define GL_SRGB8_ALPHA8 0x8C43
#endif

#ifndef GL_FRAMEBUFFER_SRGB
#  define GL_FRAMEBUFFER_SRGB 0x8DB9
#endif
