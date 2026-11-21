// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AnimationPlayer.h
 * @brief 骨骼动画求值：采样通道、解算节点全局变换、产出关节矩阵。
 */

#pragma once

#include <Demo/Asset/GltfAsset.h>

#include <Demo/Kit/Math/Types.h>

#include <cstdint>
#include <vector>

namespace Cbl::Demo::Animation
{
    /**
     * 每帧从绑定姿势重建，仅覆盖动画通道给出的 TRS 分量。
     *
     * @note 不持有资产所有权；资产必须在播放器生命周期内保持有效。
     * @note 非线程安全，只在主线程使用。
     */
    class AnimationPlayer
    {
    public:
        /** 绑定资产并复位到绑定姿势。 */
        void Initialize(const Asset::GltfAsset& InAsset) noexcept;

        /**
         * @brief 选择动画并指定循环方式。
         *
         * 循环片段在时长处回绕；一次性片段在末帧停住，不会折回首帧。一次性片段
         * （Sprint_Enter/Exit、Turn 等）的末帧姿势必须能被采样到。
         *
         * @param InClipIndex 动画下标；-1 表示停留在绑定姿势。
         * @param InLooping true = 循环；false = 一次性。
         */
        void SetClip(int32_t InClipIndex, bool InLooping) noexcept;

        /** 选择动画；按名称中的 `Loop` 猜测循环方式，无法判断时按一次性处理。 */
        void SetClip(int32_t InClipIndex) noexcept;

        /** 直接设置播放时间；循环片段回绕到 [0, 时长)，一次性片段夹到 [0, 时长]。 */
        void SetTime(float InTimeSeconds) noexcept;

        /** 按秒推进播放时间；循环片段回绕，一次性片段停在末帧。 */
        void Advance(float InDeltaSeconds) noexcept;

        /** @return 当前片段是否循环。 */
        [[nodiscard]] bool IsLooping() const noexcept;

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

        /** @return 当前动画下标；未选中时为 −1。 */
        [[nodiscard]] int32_t GetClipIndex() const noexcept;

        /**
         * @brief 取某个关节在**人物根空间**的平移（不受模型矩阵影响）。
         *
         * 用途：把足端探针挂到实际的足骨位置。@ref GetNodeGlobals 给的是模型空间绝对变换，
         * 直接拿来当探针偏移会把模型自身的位置算两次。
         *
         * @param InNode 节点下标。
         * @param OutTranslation 输出平移，单位 m；节点无效时清零。
         * @return 节点有效时为 true。
         */
        [[nodiscard]] bool GetJointLocalTranslation(int32_t InNode, Math::Vec3& OutTranslation) const noexcept;

        /** @return 最近一次 Evaluate 解出的全部节点全局变换，索引与资产节点一致。 */
        [[nodiscard]] const std::vector<Math::Mat4>& GetNodeGlobals() const noexcept;

        /** @brief 取某节点的本地 TRS（当前姿势）；节点无效时返回绑定姿势。 */
        [[nodiscard]] bool GetNodeLocalTransform(std::int32_t InNode, Asset::NodeTrs& OutTransform) const noexcept;

        /**
         * @brief 用外部姿态（完整节点 TRS）覆盖当前姿势并解算一次。
         *
         * 动画运行时的最终 local pose 走这一条路径写回；不得与 Evaluate 混用同一帧。
         */
        void ApplyLocalTransforms(const std::vector<Asset::NodeTrs>& InTransforms,
                                  std::vector<Math::Mat4>& OutJointMatrices) noexcept;

        /**
         * @brief 给**根关节**加一个模型空间平移并重新解算（物理→动画回程，规范 §9.7 的根骨竖直偏移）。
         *
         * 必须在 @ref Evaluate 之后调用：直接改根关节的本地平移、重新解算全局变换并重建
         * @p OutJointMatrices，因此**渲染、接触探针、包含形状**三条路径读到的都是同一份姿势。
         * 平移只作用于姿势，**绝不写回内核 @c CanonicalState**（否则双重施加）。
         *
         * @param InOffsetModelSpace 模型空间（Y 上）平移，单位 m。
         * @param OutJointMatrices 重建后的关节矩阵。
         */
        void AddRootOffset(const Math::Vec3& InOffsetModelSpace, std::vector<Math::Mat4>& OutJointMatrices) noexcept;

        /**
         * @brief 取某节点的**本地旋转**（相对父节点的姿势旋转）。
         *
         * @param InNode 节点下标。
         * @param OutRotation 输出：本地旋转；节点无效时置单位四元数。
         * @return 节点有效时为 true。
         */
        [[nodiscard]] bool GetNodeLocalRotation(int32_t InNode, Math::Quat& OutRotation) const noexcept;

        /**
         * @brief 给某个节点**写本地旋转**并重新解算（物理→动画回程的第二个应用点，规范 §9.7 的逐子体 IK）。
         *
         * 与 @ref AddRootOffset **同一套 resolve 路径**：改 @c Nodes[InNode].Rotation、重新解算全部全局变换、
         * 重建 @p OutJointMatrices，因此渲染 / 接触探针 / 包含形状读到的仍是同一份姿势。它只作用于**姿势**，
         * 绝不写回内核 @c CanonicalState；节点无效或四元数退化时原样返回（不做部分修改）。
         *
         * @param InNode 节点下标。
         * @param InRotation 期望的本地旋转（会在内部归一化）。
         * @param OutJointMatrices 重建后的关节矩阵。
         */
        void SetNodeLocalRotation(int32_t InNode,
                                  const Math::Quat& InRotation,
                                  std::vector<Math::Mat4>& OutJointMatrices) noexcept;

        /**
         * @brief 开始一批节点写入：批内 @ref SetNodeLocalRotation **不解算**，直到 @ref EndBatch。
         *
         * 规范 §2.1 的「一个渲染帧内**只做一趟**姿态求值」：逐子体 IK 会写 4 条腿 × 2 个关节，
         * 逐次解算等于把整棵树重解 8 次。批处理把"写"与"解算"分开，解算只在 @ref EndBatch 做一次。
         * 批内 @ref GetNodeGlobals 仍是**批前**的姿势（调用方按该姿势求解），这正是批处理的语义。
         */
        void BeginBatch() noexcept;

        /** @brief 结束一批节点写入并解算一次（未开始批时是空操作）。 */
        void EndBatch(std::vector<Math::Mat4>& OutJointMatrices) noexcept;

        /** @return 骨架的根关节节点下标；没有骨架时为 −1。 */
        [[nodiscard]] int32_t GetRootJointNode() noexcept;

        /** @brief 把全部节点复位到绑定姿势（不解算）；配合批处理可一次写完整帧姿势。 */
        void ResetToBindPose() noexcept;

        /**
         * @brief 给某个节点**写本地平移**并重新解算。
         *
         * 与 @ref SetNodeLocalRotation 同一套路径；批处理中只写节点，解算留到 @ref EndBatch。
         */
        void SetNodeLocalTranslation(int32_t InNode,
                                     const Math::Vec3& InTranslation,
                                     std::vector<Math::Mat4>& OutJointMatrices) noexcept;

    private:
        void ApplyCurrentClip() noexcept;

        void ResolveAllGlobals() noexcept;

        void BuildJointMatrices(std::vector<Math::Mat4>& OutJointMatrices) noexcept;

        /** 解析单个节点的全局变换，结果记忆化以避免重复遍历。 */
        [[nodiscard]] Math::Mat4 ResolveGlobal(int32_t InNode) noexcept;

        const Asset::GltfAsset* BoundAsset{nullptr};
        int32_t ClipIndex{-1};
        float Time{0.0F};
        /** true = 在时长处回绕；false = 一次性片段停在末帧。 */
        bool Looping{false};

        /** 根关节缓存：−2 = 未解析、−1 = 无骨架。 */
        int32_t RootJointNode{-2};

        std::vector<Asset::NodeTrs> Nodes;
        std::vector<Math::Mat4> Locals;
        std::vector<Math::Mat4> Globals;
        std::vector<uint8_t> Resolved;

        /** 批处理嵌套深度；> 0 时节点写入不解算（规范 §2.1 的单趟姿态求值）。 */
        std::uint32_t BatchDepth{0U};
    };
}  // namespace Cbl::Demo::Animation
