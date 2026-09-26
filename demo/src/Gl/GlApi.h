// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file GlApi.h
// @brief OpenGL 3.3 core 入口点的薄加载层。
//
// Windows 的 <GL/gl.h> 只暴露 OpenGL 1.1，1.5 以上的入口点必须在运行时取得。
// 这里用一张 X 宏表集中声明、定义并加载全部所需入口点，避免函数指针与
// 加载代码三处不同步。

#pragma once

#include <Gl/GlConstants.h>

#include <cstddef>

#if defined(_WIN32)
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#endif

#include <GL/gl.h>

#if defined(_WIN32)
#  define CBL_GL_API APIENTRY
#else
#  define CBL_GL_API
#endif

namespace Cbl::Demo::Gl
{
/// <GL/gl.h> 未定义、OpenGL 1.5 以上才引入的整型别名。
using Sizeiptr = std::ptrdiff_t;
using Intptr = std::ptrdiff_t;
using Char = char;

/// 全量入口点表：Ret 返回类型，Name 去掉 gl 前缀的名字，Args 形参表。
#define CBL_GL_FUNCTION_LIST(X)                                                                          \
    X(void, Clear, (GLbitfield Mask))                                                                    \
    X(void, ClearColor, (GLfloat Red, GLfloat Green, GLfloat Blue, GLfloat Alpha))                       \
    X(void, Viewport, (GLint X, GLint Y, GLsizei Width, GLsizei Height))                                 \
    X(void, Enable, (GLenum Capability))                                                                 \
    X(void, Disable, (GLenum Capability))                                                                \
    X(void, DepthFunc, (GLenum Function))                                                                \
    X(void, CullFace, (GLenum Mode))                                                                     \
    X(void, FrontFace, (GLenum Mode))                                                                    \
    X(void, BlendFunc, (GLenum SourceFactor, GLenum DestinationFactor))                                   \
    X(void, PolygonMode, (GLenum Face, GLenum Mode))                                                      \
    X(void, Finish, (void))                                                                              \
    X(GLenum, GetError, (void))                                                                          \
    X(const GLubyte*, GetString, (GLenum Name))                                                          \
    X(void, GetIntegerv, (GLenum Name, GLint* OutData))                                                   \
    X(void, GetFloatv, (GLenum Name, GLfloat* OutData))                                                   \
    X(void, PixelStorei, (GLenum Name, GLint Value))                                                      \
    X(void, ReadPixels,                                                                                   \
      (GLint X, GLint Y, GLsizei Width, GLsizei Height, GLenum Format, GLenum Type, void* Pixels))         \
    X(GLuint, CreateShader, (GLenum Type))                                                               \
    X(void, ShaderSource, (GLuint Shader, GLsizei Count, const Char* const* String, const GLint* Length))  \
    X(void, CompileShader, (GLuint Shader))                                                              \
    X(void, GetShaderiv, (GLuint Shader, GLenum Name, GLint* OutParams))                                  \
    X(void, GetShaderInfoLog, (GLuint Shader, GLsizei BufferSize, GLsizei* OutLength, Char* OutLog))       \
    X(void, DeleteShader, (GLuint Shader))                                                               \
    X(GLuint, CreateProgram, (void))                                                                     \
    X(void, AttachShader, (GLuint Program, GLuint Shader))                                                \
    X(void, DetachShader, (GLuint Program, GLuint Shader))                                                \
    X(void, LinkProgram, (GLuint Program))                                                               \
    X(void, GetProgramiv, (GLuint Program, GLenum Name, GLint* OutParams))                                \
    X(void, GetProgramInfoLog, (GLuint Program, GLsizei BufferSize, GLsizei* OutLength, Char* OutLog))     \
    X(void, DeleteProgram, (GLuint Program))                                                             \
    X(void, UseProgram, (GLuint Program))                                                                \
    X(GLint, GetUniformLocation, (GLuint Program, const Char* Name))                                      \
    X(void, Uniform1i, (GLint Location, GLint Value))                                                     \
    X(void, Uniform1f, (GLint Location, GLfloat Value))                                                   \
    X(void, Uniform3fv, (GLint Location, GLsizei Count, const GLfloat* Value))                             \
    X(void, Uniform4fv, (GLint Location, GLsizei Count, const GLfloat* Value))                             \
    X(void, UniformMatrix3fv, (GLint Location, GLsizei Count, GLboolean Transpose, const GLfloat* Value))  \
    X(void, UniformMatrix4fv, (GLint Location, GLsizei Count, GLboolean Transpose, const GLfloat* Value))  \
    X(void, GenBuffers, (GLsizei Count, GLuint* OutBuffers))                                              \
    X(void, BindBuffer, (GLenum Target, GLuint Buffer))                                                   \
    X(void, BufferData, (GLenum Target, Sizeiptr Size, const void* Data, GLenum Usage))                    \
    X(void, BufferSubData, (GLenum Target, Intptr Offset, Sizeiptr Size, const void* Data))                \
    X(void, DeleteBuffers, (GLsizei Count, const GLuint* Buffers))                                        \
    X(void, GenVertexArrays, (GLsizei Count, GLuint* OutArrays))                                          \
    X(void, BindVertexArray, (GLuint Array))                                                              \
    X(void, DeleteVertexArrays, (GLsizei Count, const GLuint* Arrays))                                    \
    X(void, EnableVertexAttribArray, (GLuint Index))                                                       \
    X(void, DisableVertexAttribArray, (GLuint Index))                                                      \
    X(void, VertexAttribPointer,                                                                          \
      (GLuint Index, GLint Size, GLenum Type, GLboolean Normalized, GLsizei Stride, const void* Pointer))  \
    X(void, DrawElements, (GLenum Mode, GLsizei Count, GLenum Type, const void* Indices))                  \
    X(void, DrawArrays, (GLenum Mode, GLint First, GLsizei Count))                                         \
    X(void, GenTextures, (GLsizei Count, GLuint* OutTextures))                                            \
    X(void, DeleteTextures, (GLsizei Count, const GLuint* Textures))                                       \
    X(void, BindTexture, (GLenum Target, GLuint Texture))                                                  \
    X(void, ActiveTexture, (GLenum Texture))                                                               \
    X(void, TexImage2D,                                                                                    \
      (GLenum Target, GLint Level, GLint InternalFormat, GLsizei Width, GLsizei Height, GLint Border,       \
       GLenum Format, GLenum Type, const void* Pixels))                                                    \
    X(void, TexParameteri, (GLenum Target, GLenum Name, GLint Value))                                      \
    X(void, GenerateMipmap, (GLenum Target))

#define CBL_DECLARE_GL_FUNCTION(Ret, Name, Args) extern Ret(CBL_GL_API* Gl##Name) Args;
CBL_GL_FUNCTION_LIST(CBL_DECLARE_GL_FUNCTION)
#undef CBL_DECLARE_GL_FUNCTION

/// 通过 SDL_GL_GetProcAddress 加载全部入口点。
///
/// @return 全部入口点取得成功返回 true；任一缺失返回 false 并输出缺失名单。
/// @pre 当前线程必须已有一个处于 current 状态的 OpenGL 上下文。
[[nodiscard]] bool LoadGlFunctions();
}  // namespace Cbl::Demo::Gl
