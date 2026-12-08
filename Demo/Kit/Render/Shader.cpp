// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Shader.cpp
 * @brief GLSL 着色器程序的实现。
 */

#include <Demo/Kit/Render/Shader.h>

#include <glad/glad.h>

#include <cstdio>
#include <vector>

namespace
{
    void ReportLog(uint32_t InObject, bool IsProgram, const char* InStageName)
    {
        int32_t LogLength{0};
        if (IsProgram)
        {
            glGetProgramiv(InObject, GL_INFO_LOG_LENGTH, &LogLength);
        }
        else
        {
            glGetShaderiv(InObject, GL_INFO_LOG_LENGTH, &LogLength);
        }

        if (LogLength <= 1)
        {
            std::fprintf(stderr, "%s failed without a log.\n", InStageName);
            return;
        }

        std::vector<GLchar> Log(static_cast<size_t>(LogLength), '\0');
        if (IsProgram)
        {
            glGetProgramInfoLog(InObject, LogLength, nullptr, Log.data());
        }
        else
        {
            glGetShaderInfoLog(InObject, LogLength, nullptr, Log.data());
        }

        std::fprintf(stderr, "%s failed:\n%s\n", InStageName, Log.data());
    }
}  // namespace

namespace Cbl::Demo::Render
{

    Shader::~Shader()
    {
        if (Program != 0)
        {
            glDeleteProgram(Program);
        }
    }

    uint32_t Shader::CompileStage(uint32_t InStage, const char* InSource) noexcept
    {
        const uint32_t Handle{glCreateShader(InStage)};
        glShaderSource(Handle, 1, &InSource, nullptr);
        glCompileShader(Handle);

        int32_t Status{0};
        glGetShaderiv(Handle, GL_COMPILE_STATUS, &Status);
        if (Status == GL_FALSE)
        {
            ReportLog(Handle, false, InStage == GL_VERTEX_SHADER ? "顶点着色器编译" : "片段着色器编译");
            glDeleteShader(Handle);
            return 0;
        }
        return Handle;
    }

    bool Shader::Build(const char* InVertexSource, const char* InFragmentSource) noexcept
    {
        // A rebuild replaces the live program. Delete the previous one first; assigning over
        // Program leaked the old GL object every time a scene was re-initialized.
        if (Program != 0)
        {
            glDeleteProgram(Program);
            Program = 0;
        }
        UniformLocations.clear();

        const uint32_t VertexStage{CompileStage(GL_VERTEX_SHADER, InVertexSource)};
        if (VertexStage == 0)
        {
            return false;
        }

        const uint32_t FragmentStage{CompileStage(GL_FRAGMENT_SHADER, InFragmentSource)};
        if (FragmentStage == 0)
        {
            glDeleteShader(VertexStage);
            return false;
        }

        Program = glCreateProgram();
        glAttachShader(Program, VertexStage);
        glAttachShader(Program, FragmentStage);
        glLinkProgram(Program);

        glDetachShader(Program, VertexStage);
        glDetachShader(Program, FragmentStage);
        glDeleteShader(VertexStage);
        glDeleteShader(FragmentStage);

        int32_t LinkStatus{0};
        glGetProgramiv(Program, GL_LINK_STATUS, &LinkStatus);
        if (LinkStatus == GL_FALSE)
        {
            ReportLog(Program, true, "着色器链接");
            glDeleteProgram(Program);
            Program = 0;
            return false;
        }

        // 新程序的位置与旧程序无关，必须清空缓存。
        UniformLocations.clear();
        return true;
    }

    void Shader::Use() const noexcept
    {
        glUseProgram(Program);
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

        const int32_t Location{glGetUniformLocation(Program, InName)};
        UniformLocations.emplace(InName, Location);
        return Location;
    }

    void Shader::SetMatrix4(const char* InName, const Math::Mat4& InValue) const noexcept
    {
        const int32_t Location{FindUniform(InName)};
        if (Location >= 0)
        {
            glUniformMatrix4fv(Location, 1, GL_FALSE, glm::value_ptr(InValue));
        }
    }

    void Shader::SetVector3(const char* InName, float InX, float InY, float InZ) const noexcept
    {
        const int32_t Location{FindUniform(InName)};
        if (Location >= 0)
        {
            const float Values[3]{InX, InY, InZ};
            glUniform3fv(Location, 1, Values);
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
            glUniformMatrix4fv(Location, InCount, GL_FALSE, InData);
        }
    }
}  // namespace Cbl::Demo::Render
