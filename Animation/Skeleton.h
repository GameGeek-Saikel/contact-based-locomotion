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

#include <array>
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

        /**
         * @brief 鞋底接触点（**踝局部空间**，米）：由宿主从**可见网格**拟合出的鞋底盒底角点。
         *
         * 这是接地层唯一的几何真值：逐点支撑探针、竖直落位目标、脚锁/重基锚点、以及内核的
         * 足部碰撞盒都从它派生。@c SoleOffset 只是它在"宿主没给网格"时的历史回退量——两套
         * 口径并存时，逐脚 IK 把参考点放到地面上、可见鞋底却还悬着（坡上实测 1.7–2.5 cm，
         * 32° 侧向横移会正反馈地把鞋底推进坡面 16 cm）。
         */
        std::array<Vec3, 4U> SoleLocal{};

        /** @ref SoleLocal 的有效点数（0 = 未提供，回退到趾/跟两个鞋底点）。 */
        std::uint32_t SoleCount{0U};

        /** 单脚接触判定高度带，单位 m。 */
        float ContactHeight{0.03F};

        /**
         * @brief 鞋底半宽（米）：用于在鞋底中点两侧各加一个**侧向探针**，量支撑面的侧倾。
         *
         * 球部 / 跟部 / 鞋底中点三个探针是**共线**的，张不出平面；侧倾必须额外量。
         * 0 表示不加侧向探针（退回"侧倾完全由支撑法线给出"）。
         */
        float SoleHalfWidth{0.05F};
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
        /**
         * @brief 鞋底接触点（踝局部空间）：有鞋底盒时是**盒底四角**，否则退化为趾/跟两点。
         *
         * 四个点让"鞋底平面"有两个方向的梯度（俯仰 + 侧倾都是量出来的），不再需要额外
         * 侧向探针；也让坡面 / 踏面上的落位有真正的平面可用。
         */
        std::array<Vec3, 4U> Points{};

        std::uint32_t PointCount{0U};

        /**
         * @brief 鞋底足迹的**四角**（踝局部空间）：跨层判定用。
         *
         * 前三点的 max 会被"身后的上一级"占住——下台阶时趾尖探到下一级、脚跟探到上一级，
         * 于是报"不用落"，脚悬在下一级上方十几厘米。四角能直接量出**前低后高**的压差。
         */
        std::array<Vec3, 4U> Corners{};

        std::uint32_t CornerCount{0U};
    };

    /**
     * @brief 该足的鞋底点（踝局部空间）；缺趾/跟骨时 @c Valid 为 false。
     *
     * @param InUseMeshSole true = 优先用宿主从**蒙皮网格**拟合的鞋底足迹（@ref FootDefinition::SoleLocal），
     *        false = 强制回退到"趾/跟骨 + @c SoleOffset"。两种口径差 5–8 cm（网格鞋底比足骨低），
     *        只有**身体高度由位移层接管**的路径（融合档）能承受这个改变——动画子集的身体高度
     *        来自中心射线，参考点下移会直接变成整只脚穿透地面。
     */
    [[nodiscard]] FootSoleFrame ComputeFootSoleFrame(const Skeleton& InSkeleton,
                                                     const FootDefinition& InFoot,
                                                     bool InUseMeshSole = true) noexcept;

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
