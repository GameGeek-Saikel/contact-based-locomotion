// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Skeleton.h
 * @brief 动画骨架：关节层级、绑定局部 TRS、足链与模拟骨。
 *
 * 骨骼数据与资产格式解耦；glTF 适配器只负责填这张表。层级顺序在构建期一次性求出，
 * 运行时姿态求值只按父子序遍历，不做递归或动态查找。
 */

#pragma once

#include <Animation/Math.h>

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace Cbl::Anim
{
    inline constexpr std::int32_t InvalidJoint{-1};

    class Skeleton;

    struct Joint
    {
        std::string Name;

        std::int32_t Parent{InvalidJoint};

        Transform BindLocal{};
    };

    /**
     * @brief 一条腿/足链。Toe 与 Heel 用于脚锁双点判定，Ankle 用于 IK 末端。
     *
     * @note 足链是形态中立的数据：人形两条、四足四条、多足更多；运行时不写死左右。
     */
    struct FootDefinition
    {
        std::string Name;

        std::int32_t Hip{InvalidJoint};

        std::int32_t Knee{InvalidJoint};

        std::int32_t Ankle{InvalidJoint};

        std::int32_t Toe{InvalidJoint};

        std::int32_t Heel{InvalidJoint};

        /** 绑定姿势下踝关节到脚底参考点的模型空间偏移；用于没有趾/跟骨时的回退。 */
        Vec3 SoleOffset{};

        /** 单脚接触判定高度带，单位 m。 */
        float ContactHeight{0.03F};
    };

    /**
     * @brief 踝关节局部空间里的两个鞋底点：球部与跟部。
     *
     * 两个点都在绑定姿势的同一鞋底平面上，运行时随踝旋转。脚滑判据、接触点选择与
     * 地面重基必须读同一对点；各自用关节位置加 @c SoleOffset 会得到一高一低的两个
     * 伪接触点。
     */
    struct FootSoleFrame
    {
        bool Valid{false};
        Vec3 ToeLocal{};
        Vec3 HeelLocal{};
    };

    /** @return 该足的鞋底点（踝局部空间）；缺趾/跟骨时 @c Valid 为 false。 */
    [[nodiscard]] FootSoleFrame ComputeFootSoleFrame(const Skeleton& InSkeleton, const FootDefinition& InFoot) noexcept;

    class Skeleton
    {
    public:
        std::vector<Joint> Joints;
        std::vector<FootDefinition> Feet;
        std::int32_t RootJoint{InvalidJoint};
        std::int32_t SimulatedBone{InvalidJoint};
        std::int32_t HipJoint{InvalidJoint};

        void Clear() noexcept;

        /** @return 关节非空、父索引合法、根唯一且足链完整时为 true。 */
        [[nodiscard]] bool IsValid() const noexcept;

        [[nodiscard]] std::int32_t FindJoint(std::string_view InName) const noexcept;

        /** 计算并缓存父子序；非法层级返回 false。 */
        [[nodiscard]] bool BuildParentOrder() noexcept;

        /** @return 已缓存的父子序；未构建时为空。 */
        [[nodiscard]] const std::vector<std::int32_t>& GetParentOrder() const noexcept;

        /** @return 关节的绑定全局变换（按父子序组合）；未构建时为绑定局部。 */
        [[nodiscard]] Transform GetBindGlobal(std::int32_t InJoint) const noexcept;

        /** @return 足参考点是否完整（Hip/Knee/Ankle 均有效）。 */
        [[nodiscard]] bool IsFootValid(const FootDefinition& InFoot) const noexcept;

    private:
        std::vector<std::int32_t> ParentOrder;
    };
}  // namespace Cbl::Anim
