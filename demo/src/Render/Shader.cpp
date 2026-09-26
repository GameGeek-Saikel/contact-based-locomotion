// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Shader.cpp
// @brief GLSL 着色器程序的实现。

#include <Render/Shader.h>

#include <Gl/GlApi.h>

#include <cstdio>
#include <vector>

namespace Cbl::Demo::Render
{
namespace
{
/// 读取并输出着色器编译/链接日志。
void ReportLog(uint32_t InObject, bool bIsProgram, const char* InStageName)
{
    int32_t LogLength{0};
    if (bIsProgram)
    {
        Gl::GlGetProgramiv(InObject, GL_INFO_LOG_LENGTH, &LogLength);
    }
    else
    {
        Gl::GlGetShaderiv(InObject, GL_INFO_LOG_LENGTH, &LogLength);
    }

    if (LogLength <= 1)
    {
        std::fprintf(stderr, "%s 失败，但未提供日志。\n", InStageName);
        return;
    }

    std::vector<Gl::Char> Log(static_cast<size_t>(LogLength), '\0');
    if (bIsProgram)
    {
        Gl::GlGetProgramInfoLog(InObject, LogLength, nullptr, Log.data());
    }
    else
    {
        Gl::GlGetShaderInfoLog(InObject, LogLength, nullptr, Log.data());
    }

    std::fprintf(stderr, "%s 失败:\n%s\n", InStageName, Log.data());
}
}  // namespace

Shader::~Shader()
{
    if (Program != 0)
    {
        Gl::GlDeleteProgram(Program);
    }
}

uint32_t Shader::CompileStage(uint32_t InStage, const char* InSource) noexcept
{
    const uint32_t Handle{Gl::GlCreateShader(InStage)};
    Gl::GlShaderSource(Handle, 1, &InSource, nullptr);
    Gl::GlCompileShader(Handle);

    int32_t Status{0};
    Gl::GlGetShaderiv(Handle, GL_COMPILE_STATUS, &Status);
    if (Status == GL_FALSE)
    {
        ReportLog(Handle, false, InStage == GL_VERTEX_SHADER ? "顶点着色器编译" : "片段着色器编译");
        Gl::GlDeleteShader(Handle);
        return 0;
    }
    return Handle;
}

bool Shader::Build(const char* InVertexSource, const char* InFragmentSource) noexcept
{
    const uint32_t VertexStage{CompileStage(GL_VERTEX_SHADER, InVertexSource)};
    if (VertexStage == 0)
    {
        return false;
    }

    const uint32_t FragmentStage{CompileStage(GL_FRAGMENT_SHADER, InFragmentSource)};
    if (FragmentStage == 0)
    {
        Gl::GlDeleteShader(VertexStage);
        return false;
    }

    Program = Gl::GlCreateProgram();
    Gl::GlAttachShader(Program, VertexStage);
    Gl::GlAttachShader(Program, FragmentStage);
    Gl::GlLinkProgram(Program);

    Gl::GlDetachShader(Program, VertexStage);
    Gl::GlDetachShader(Program, FragmentStage);
    Gl::GlDeleteShader(VertexStage);
    Gl::GlDeleteShader(FragmentStage);

    int32_t LinkStatus{0};
    Gl::GlGetProgramiv(Program, GL_LINK_STATUS, &LinkStatus);
    if (LinkStatus == GL_FALSE)
    {
        ReportLog(Program, true, "着色器链接");
        Gl::GlDeleteProgram(Program);
        Program = 0;
        return false;
    }

    // 新程序的位置与旧程序无关，必须清空缓存。
    UniformLocations.clear();
    return true;
}

void Shader::Use() const noexcept
{
    Gl::GlUseProgram(Program);
}

bool Shader::IsValid() const noexcept
{
    return Program != 0;
}

int32_t Shader::FindUniform(const char* InName) const noexcept
{
    if ((Program == 0) || (InName == nullptr))
    {
        return -1;
    }

    const auto Found{UniformLocations.find(InName)};
    if (Found != UniformLocations.end())
    {
        return Found->second;
    }

    const int32_t Location{Gl::GlGetUniformLocation(Program, InName)};
    UniformLocations.emplace(InName, Location);
    return Location;
}

void Shader::SetMatrix4(const char* InName, const Math::Mat4& InValue) const noexcept
{
    const int32_t Location{FindUniform(InName)};
    if (Location >= 0)
    {
        Gl::GlUniformMatrix4fv(Location, 1, GL_FALSE, glm::value_ptr(InValue));
    }
}

void Shader::SetVector3(const char* InName, float InX, float InY, float InZ) const noexcept
{
    const int32_t Location{FindUniform(InName)};
    if (Location >= 0)
    {
        const float Values[3]{InX, InY, InZ};
        Gl::GlUniform3fv(Location, 1, Values);
    }
}

void Shader::SetMatrix4Array(const char* InName, int32_t InCount, const float* InData) const noexcept
{
    if ((InCount <= 0) || (InData == nullptr))
    {
        return;
    }

    const int32_t Location{FindUniform(InName)};
    if (Location >= 0)
    {
        Gl::GlUniformMatrix4fv(Location, InCount, GL_FALSE, InData);
    }
}
}  // namespace Cbl::Demo::Render
