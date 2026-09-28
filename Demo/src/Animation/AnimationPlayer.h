// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AnimationPlayer.h
 * @brief 骨骼动画求值：采样通道、解算节点全局变换、产出关节矩阵。
 */

#pragma once

#include <Asset/GltfAsset.h>

#include <Math/Types.h>

#include <cstdint>
#include <vector>

namespace Cbl::Demo::Animation
{
    /**
     * 单个角色的骨骼动画求值器。
     *
     * 每帧在绑定姿势之上覆盖当前动画的通道，自根向下解出节点全局变换，
     * 再与逆绑定矩阵相乘得到可直接上传的关节矩阵。
     *
     * @note 不持有资产所有权；资产必须在播放器生命周期内保持有效。
     * @note 本类不是线程安全的，只在主线程使用。
     */
    class AnimationPlayer
    {
    public:
        /** 绑定资产并复位到绑定姿势。 */
        void Initialize(const Asset::GltfAsset& InAsset) noexcept;

        /** 选择动画；传入 -1 表示停留在绑定姿势。 */
        void SetClip(int32_t InClipIndex) noexcept;

        /** 直接设置播放时间，自动回绕到 [0, 时长)。 */
        void SetTime(float InTimeSeconds) noexcept;

        /** 按秒推进播放时间；超出时长后循环回绕。 */
        void Advance(float InDeltaSeconds) noexcept;

        /**
         * 求值当前姿势并写出关节矩阵。
         *
         * @param OutJointMatrices 关节矩阵，顺序与 GltfAsset::Skin::JointNodes 一致。
         */
        void Evaluate(std::vector<Math::Mat4>& OutJointMatrices) noexcept;

        /** @return 当前播放时间，单位秒。 */
        [[nodiscard]] float GetTime() const noexcept;

        /** @return 当前动画时长，单位秒。 */
        [[nodiscard]] float GetDuration() const noexcept;

        /** @return 最近一次 Evaluate 解出的全部节点全局变换，索引与资产节点一致。 */
        [[nodiscard]] const std::vector<Math::Mat4>& GetNodeGlobals() const noexcept;

    private:
        /** 复位到绑定姿势。 */
        void ResetToBindPose() noexcept;

        /** 把当前动画的全部通道采样到节点 TRS 上。 */
        void ApplyCurrentClip() noexcept;

        /** 由节点 TRS 组合局部矩阵，并解算全部节点的全局矩阵。 */
        void ResolveAllGlobals() noexcept;

        /** 由全局矩阵与逆绑定矩阵产出关节矩阵。 */
        void BuildJointMatrices(std::vector<Math::Mat4>& OutJointMatrices) noexcept;

        /** 解析单个节点的全局变换，结果记忆化以避免重复遍历。 */
        [[nodiscard]] Math::Mat4 ResolveGlobal(int32_t InNode) noexcept;

        const Asset::GltfAsset* BoundAsset{nullptr};
        int32_t ClipIndex{-1};
        float Time{0.0F};

        std::vector<Asset::NodeTrs> Nodes;
        std::vector<Math::Mat4> Locals;
        std::vector<Math::Mat4> Globals;
        std::vector<uint8_t> Resolved;
    };
}  // namespace Cbl::Demo::Animation
