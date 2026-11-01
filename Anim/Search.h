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

#include <Anim/Database.h>
#include <Anim/Pose.h>
#include <Anim/Types.h>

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
        [[nodiscard]] bool IsCandidateAllowed(const MotionDatabase& InDatabase,
                                              const QueryFeatures& InQueryFeatures,
                                              std::uint32_t InFrame,
                                              std::uint32_t InCurrentFrame,
                                              const SearchConfig& InConfig) const noexcept;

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
