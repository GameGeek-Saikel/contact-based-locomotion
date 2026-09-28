// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Shader.h
 * @brief GLSL 着色器程序的 RAII 封装。
 */

#pragma once

#include <Math/Types.h>

#include <cstdint>
#include <string>
#include <unordered_map>

namespace Cbl::Demo::Render
{
    /**
     * 由顶点与片段源码编译链接而成的着色器程序。
     *
     * uniform 位置带缓存：glGetUniformLocation 是字符串查询，
     * 若每帧调用会成为可观的开销。
     */
    class Shader
    {
    public:
        Shader() = default;
        ~Shader();

        Shader(const Shader&) = delete;
        Shader& operator=(const Shader&) = delete;
        Shader(Shader&&) = delete;
        Shader& operator=(Shader&&) = delete;

        /**
         * 编译并链接着色器；失败时把日志写入 stderr。
         *
         * @param InVertexSource   顶点着色器源码。
         * @param InFragmentSource 片段着色器源码。
         * @return 成功返回 true。
         */
        [[nodiscard]] bool Build(const char* InVertexSource, const char* InFragmentSource) noexcept;

        /** 绑定该程序。 */
        void Use() const noexcept;

        /** @return 是否已成功链接。 */
        [[nodiscard]] bool IsValid() const noexcept;

        /** 上传 4x4 矩阵 uniform。 */
        void SetMatrix4(const char* InName, const Math::Mat4& InValue) const noexcept;

        /** 上传三维向量 uniform。 */
        void SetVector3(const char* InName, float InX, float InY, float InZ) const noexcept;

        /**
         * 上传定长 mat4 数组 uniform。
         *
         * @param InName  数组名，取首元素位置。
         * @param InCount 元素个数。
         * @param InData  连续的 16 * InCount 个浮点。
         */
        void SetMatrix4Array(const char* InName, int32_t InCount, const float* InData) const noexcept;

    private:
        /** 编译单个着色器阶段；失败返回 0。 */
        [[nodiscard]] static uint32_t CompileStage(uint32_t InStage, const char* InSource) noexcept;

        /** 取 uniform 位置，命中缓存则直接返回。 */
        [[nodiscard]] int32_t FindUniform(const char* InName) const noexcept;

        uint32_t Program{0};

        // uniform 位置缓存；mutable 以支持在 const 上传函数中惰性填充。
        mutable std::unordered_map<std::string, int32_t> UniformLocations;
    };
}  // namespace Cbl::Demo::Render
