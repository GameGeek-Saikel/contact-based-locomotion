// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file GlApi.cpp
// @brief OpenGL 入口点加载层的定义与实现。

#include <Gl/GlApi.h>

#include <SDL3/SDL.h>

#include <cstdio>

namespace Cbl::Demo::Gl
{
#define CBL_DEFINE_GL_FUNCTION(Ret, Name, Args) Ret(CBL_GL_API* Gl##Name) Args = nullptr;
CBL_GL_FUNCTION_LIST(CBL_DEFINE_GL_FUNCTION)
#undef CBL_DEFINE_GL_FUNCTION

namespace
{
/// 从当前上下文取得单个入口点。
template <typename TFunction>
bool LoadEntry(const char* InName, TFunction& OutFunction) noexcept
{
    OutFunction = reinterpret_cast<TFunction>(SDL_GL_GetProcAddress(InName));
    return OutFunction != nullptr;
}
}  // namespace

bool LoadGlFunctions()
{
    bool bAllLoaded{true};

#define CBL_LOAD_GL_FUNCTION(Ret, Name, Args)                         if (!LoadEntry("gl" #Name, Gl##Name))                             {                                                                     std::fprintf(stderr, "缺少 OpenGL 入口点: gl%s\n", #Name);         bAllLoaded = false;                                           }
    CBL_GL_FUNCTION_LIST(CBL_LOAD_GL_FUNCTION)
#undef CBL_LOAD_GL_FUNCTION

    return bAllLoaded;
}
}  // namespace Cbl::Demo::Gl
