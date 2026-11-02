// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Search.h
 * @brief 36 维特征、代价、确定性搜索与 AABB 加速。
 *
 * 搜索是纯函数：不写数据库、不写姿态，只读查询、当前姿态历史与帧特征。
 */

#pragma once

#include <Animation/Database.h>
#include <Animation/Pose.h>
#include <Animation/Types.h>

#include <array>
#include <cstdint>

namespace Cbl::Anim
{
    struct QueryFeatures
    {
        std::array<float, MotionFeatureCount> Values{};
        bool Valid{false};
        float BodyHeight{1.8F};
    };

    class MotionSearch
    {
    public:
        /** 从查询 + 最终姿态历史提取 36 维查询特征。 */
        [[nodiscard]] QueryFeatures ExtractQueryFeatures(const MotionDatabase& InDatabase,
                                                         const MotionQuery& InQuery,
                                                         const Pose& InPose,
                                                         const PoseHistory& InHistory,
                                                         float InDeltaSeconds) const noexcept;

        /** 搜索最佳候选；遍历顺序与 tie-break 固定。 */
        [[nodiscard]] SearchResult Search(const MotionDatabase& InDatabase,
                                          const MotionQuery& InQuery,
                                          const QueryFeatures& InQueryFeatures,
                                          std::uint32_t InCurrentFrame,
                                          const SearchConfig& InConfig) const noexcept;

        /** 计算单帧代价（含环境罚）；公开供测试与诊断。 */
        [[nodiscard]] float ComputeCost(const MotionDatabase& InDatabase,
                                        const MotionQuery& InQuery,
                                        const QueryFeatures& InQueryFeatures,
                                        std::uint32_t InFrame,
                                        const SearchConfig& InConfig) const noexcept;

        /** 计算单个特征块的下界（归一化后的平方距离，不含环境项）。 */
        [[nodiscard]] float ComputeBoxLowerBound(const MotionDatabase& InDatabase,
                                                 const QueryFeatures& InQueryFeatures,
                                                 const FeatureBox& InBox,
                                                 const SearchConfig& InConfig) const noexcept;

    private:
        /**
         * @brief 归一化后的每维权重与标准差。
         *
         * 搜索每帧都要用它们，但二者只取决于数据库与配置，因此每次 Search 只建一次。
         * Active 是权重为正的维度下标（升序），让逐帧循环跳过被关闭的维度而不引入分支，
         * 且保持与逐维遍历相同的浮点求和顺序。
         */
        struct FeatureScales
        {
            std::array<float, MotionFeatureCount> Weight{};
            std::array<float, MotionFeatureCount> StdDev{};
            std::array<std::uint32_t, MotionFeatureCount> Active{};
            std::uint32_t ActiveCount{0U};

            [[nodiscard]] static FeatureScales Build(const MotionDatabase& InDatabase,
                                                     const SearchConfig& InConfig) noexcept;
        };

        /** 候选过滤所需的当前帧上下文；逐候选查表是热路径上的重复工作。 */
        struct CandidateContext
        {
            std::uint32_t CurrentFrame{0U};
            /** 当前帧所属片段；无有效当前帧时等于 ClipCount（不会与任何候选片段相等）。 */
            std::uint32_t CurrentClip{0U};
            std::uint32_t CurrentClipFrameCount{0U};
        };

        [[nodiscard]] static CandidateContext MakeCandidateContext(const MotionDatabase& InDatabase,
                                                                   std::uint32_t InCurrentFrame) noexcept;

        [[nodiscard]] bool IsCandidateAllowed(const MotionDatabase& InDatabase,
                                              std::uint32_t InFrame,
                                              const CandidateContext& InContext,
                                              const SearchConfig& InConfig) const noexcept;

        [[nodiscard]] float ComputeCostWithScales(const MotionDatabase& InDatabase,
                                                  const MotionQuery& InQuery,
                                                  const QueryFeatures& InQueryFeatures,
                                                  std::uint32_t InFrame,
                                                  const SearchConfig& InConfig,
                                                  const FeatureScales& InScales) const noexcept;

        [[nodiscard]] float ComputeBoxLowerBoundWithScales(const QueryFeatures& InQueryFeatures,
                                                           const FeatureBox& InBox,
                                                           const FeatureScales& InScales) const noexcept;

        [[nodiscard]] float ComputeEnvironmentCost(const MotionDatabase& InDatabase,
                                                   const MotionQuery& InQuery,
                                                   const QueryFeatures& InQueryFeatures,
                                                   std::uint32_t InFrame,
                                                   const SearchConfig& InConfig) const noexcept;

        [[nodiscard]] float ComputeLongHorizonCost(const MotionDatabase& InDatabase,
                                                   const MotionQuery& InQuery,
                                                   const QueryFeatures& InQueryFeatures,
                                                   std::uint32_t InFrame,
                                                   const SearchConfig& InConfig) const noexcept;
    };
}  // namespace Cbl::Anim
