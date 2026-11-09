// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootProbeFit.h
 * @brief 从蒙皮网格拟合足部子碰撞盒：接触层唯一的足部几何来源。
 *
 * 足部盒由**绑定姿势的模型空间包围盒**给出，盒局部轴就是模型轴，因此绑定姿势下盒底
 * 正好落在脚底平面上；盒心再换算到骨骼局部空间，每帧左乘骨骼矩阵即可让盒刚性跟随
 * 脚的位置与朝向。用包围球会让盒底探到脚底下方，用骨骼局部轴对齐盒会让盒体虚胖，
 * 两者都会让接触层比可见几何更早接地。
 *
 * 该函数是纯数据计算：不查询场景、不依赖窗口，Demo 与测试可以对同一份资产复现。
 */

#pragma once

#include <Demo/Asset/GltfAsset.h>

#include <Demo/Kit/Math/Types.h>

#include <cstdint>

namespace Cbl::Demo::Animation
{
    /** 一个足部子碰撞盒的拟合结果。 */
    struct FootProbeFit
    {
        /** 绑定的骨骼节点；\c -1 表示未绑定，其余字段无效。 */
        std::int32_t BoneNode{-1};

        /** 盒心在骨骼局部空间的位置，单位 m；写入 \c DemoContactProbe::LocalOffset。 */
        Math::Vec3 LocalCenter{};

        /** 盒心在绑定姿势模型空间的位置，单位 m；装配期用它算盒底高度。 */
        Math::Vec3 ModelCenter{};

        /** 逐轴半长（盒局部轴 = 模型轴），单位 m。 */
        Math::Vec3 HalfExtents{};

        /** 盒局部轴到骨骼局部空间的姿态（逆绑定矩阵的旋转部分）。 */
        Math::Quat LocalRotation{1.0F, 0.0F, 0.0F, 0.0F};

        /** 三轴半长均为正且找到足够权重顶点。 */
        bool Valid{false};
    };

    /**
     * @brief 用蒙皮网格在绑定姿势的模型空间拟合一块足部定向盒。
     *
     * 只取权重落在这根骨骼上（≥ 0.5）的顶点。盒心换算到骨骼局部空间用的是 glTF 蒙皮
     * 定义里的逆绑定矩阵本身：写成 \c inverse(逆绑定矩阵) 会得到绑定全局矩阵，再乘当前
     * 骨骼矩阵等于多乘一次，检测体会跑到脚外面去。
     *
     * @param InAsset 资产。
     * @param InBoneNode 骨骼节点下标；越界或不在蒙皮关节表里时返回无效结果。
     * @return 拟合结果；\c Valid 为 false 时其余字段保持默认值。
     */
    [[nodiscard]] FootProbeFit FitFootProbeBox(const Asset::GltfAsset& InAsset, std::int32_t InBoneNode) noexcept;
}  // namespace Cbl::Demo::Animation
