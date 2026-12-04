// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MotionCoupling.h
 * @brief 协同层契约与动画运行时之间的纯函数桥：轴序、空间、量化与姿态修正。
 *
 * 桥只做换算；不含动画实现，也不写 Kernel 状态。
 *
 * 轴序：内核 (X, Y, Z) = 模型 (X, Z, Y)，内核 Z 向上。旋转方向因此相反：
 * 绕内核 +Z 的 θ 等于绕模型 +Y 的 −θ。
 */

#pragma once

#include <Animation/Pose.h>
#include <Animation/Types.h>

#include <Cbl/Coupling/Contract.h>
#include <Cbl/Coupling/Coupling.h>

namespace Cbl::Bridge
{
    /**
     * @brief 把动画报告折成协同层上行量（c AnimGaitState）。
     *
     * @param InReport 动画报告；脚锚点在 Anim 模型空间。
     * @param InQuery 同一 tick 查询；提供角色世界位置与朝向。
     * @param OutState 输出：8 通道量化快照。
     */
    void BuildAnimGaitState(const Anim::MotionReport& InReport,
                            const Anim::MotionQuery& InQuery,
                            Kernel::Coupling::AnimGaitState& OutState) noexcept;

    /**
     * @brief 内核上行契约 -> 规范 §9.13 的 `AnimGaitState` 白名单快照。
     *
     * `AnimGaitState` 是定长投影（仍走 1 tick 闩锁），供只看白名单量的参考求解路径使用。
     * 内核报告提供根骨偏差与质心投影；脚通道（相位/锚点/法线）来自同一 tick 的动画报告，
     * 因为内核契约只携带驱动模型的植物块，不再重复一份动画脚通道。
     *
     * @param InReport 内核上行契约。
     * @param InFeet 同一 tick 的动画报告，提供逐脚通道。
     * @param InQuery 同一 tick 的动画查询，用于把锚点换到内核世界坐标。
     * @param OutState 输出：8 通道量化快照。
     */
    void ProjectGaitState(const Kernel::Coupling::MotionReport& InReport,
                          const Anim::MotionReport& InFeet,
                          const Anim::MotionQuery& InQuery,
                          Kernel::Coupling::AnimGaitState& OutState) noexcept;
    /**
     * @brief 内核下行契约 → 动画查询（规范 §2.2 "求解 -> 动画"）。
     *
     * 转换契约共有的字段；宿主提示（播放率覆盖、距离匹配下限、转向方向）不属于协同契约，
     * 调用方在转换后自行填写。支撑面/轨迹/环境代理从世界坐标换回角色模型空间。
     */
    void BuildAnimationQuery(const Kernel::Coupling::MotionQuery& InQuery, Anim::MotionQuery& OutQuery) noexcept;

    /**
     * @brief 动画报告 → 内核上行契约（规范 §2.2 "动画 -> 求解"，1 tick 闩锁的输入）。
     *
     * 锚点/着力点/质心从模型空间换到世界再换轴；根位移是角色局部量，只换轴不换空间。
     */
    void BuildKernelMotionReport(const Anim::MotionReport& InReport,
                                 const Anim::MotionQuery& InQuery,
                                 Kernel::Coupling::MotionReport& OutReport) noexcept;

    /**
     * @brief 动画查询 → 内核下行契约（`BuildAnimationQuery` 的逆）。
     *
     * 供宿主把已有的动画查询接到协同层调度器（遥测/对账）；宿主提示字段不属于契约，
     * 不参与转换。
     *
     * @param InBodyPositionWorld 身体代理中心的世界坐标。动画查询的 @c Position 是模型
     *        原点（脚底），而协同契约的 @c Position 是求解层的身体状态位置；两者相差
     *        半个身高，必须分开传入。
     */
    void BuildKernelMotionQuery(const Anim::MotionQuery& InQuery,
                                const Anim::Vec3& InBodyPositionWorld,
                                Kernel::Coupling::MotionQuery& OutQuery) noexcept;

    /**
     * @brief 把内核系姿态修正写进根骨并重算全局变换。
     *
     * @param InAdjustment 账本输出（内核系）。
     * @param InOutPose 待修正的局部姿态。
     * @param InSkeleton 骨架；根骨无效时不修改姿态。
     */
    void ApplyPoseAdjustment(const Kernel::Coupling::PoseAdjustment& InAdjustment,
                             Anim::Pose& InOutPose,
                             const Anim::Skeleton& InSkeleton) noexcept;
}  // namespace Cbl::Bridge
