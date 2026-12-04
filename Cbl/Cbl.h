// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Cbl.h
 * @brief 内核公开 API 的总入口。
 */

#pragma once

// ---- Math：量子表、量化、定点算术与标量别名 ----
#include <Cbl/Math/FixedMath.h>
#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Math/Scalars.h>

// ---- Time：物理刷新率调度与 tick 时钟 ----
#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickClock.h>
#include <Cbl/Core/Time/TickConfig.h>

// ---- Physics：规范化状态、介质、能量预算、能量账本与两条积分器 ----
#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Physics/EnergyDelta.h>
#include <Cbl/Core/Physics/FixedIntegrator.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Physics/WorkingState.h>

// ---- Contacts：接触契约、快照、支撑、预算、求解、单一摩擦锥、对等耦合与包含层滑动 ----
#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Contacts/Cone.h>
#include <Cbl/Core/Contacts/Equilibrium.h>
#include <Cbl/Core/Contacts/HostConvention.h>
#include <Cbl/Core/Contacts/Peer.h>
#include <Cbl/Core/Contacts/ProbeRequest.h>
#include <Cbl/Core/Contacts/Slide.h>
#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Contacts/Types.h>

// ---- Drive: per-animation bank, directive, resolved rows, plants, signed curve, transition brake, fixed step ----
#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Core/Drive/Curve.h>
#include <Cbl/Core/Drive/Directive.h>
#include <Cbl/Core/Drive/Energy.h>
#include <Cbl/Core/Drive/Loads.h>
#include <Cbl/Core/Drive/Plant.h>
#include <Cbl/Core/Drive/Resolve.h>
#include <Cbl/Core/Drive/ResolvedRow.h>
#include <Cbl/Core/Drive/Step.h>
#include <Cbl/Core/Drive/TransitionBrake.h>

// ---- Locomotion：权威授权、朝向、输入归并与意图 ----
#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Locomotion/Facing.h>
#include <Cbl/Core/Locomotion/ForcedMomentum.h>
#include <Cbl/Core/Locomotion/InputMerge.h>
#include <Cbl/Core/Locomotion/InputSnapshot.h>
#include <Cbl/Core/Locomotion/Intent.h>

// ---- Coupling：协同层（运动契约 / 闩锁 / 计划槽 / 预测校正 / 姿态偏移账）----
#include <Cbl/Coupling/Contract.h>
#include <Cbl/Coupling/Coupling.h>
#include <Cbl/Coupling/FootSlip.h>
#include <Cbl/Coupling/MotionData.h>
#include <Cbl/Coupling/MotionScheduler.h>
#include <Cbl/Coupling/Scheduler.h>

// ---- Replay：稳定哈希与回放帧 ----
#include <Cbl/Core/Replay/HashBytes.h>
#include <Cbl/Core/Replay/ReplayFrame.h>
#include <Cbl/Core/Replay/StateHash.h>

// ---- Ecs：组件与系统契约 ----
#include <Cbl/Ecs/ComponentContract.h>
#include <Cbl/Ecs/SystemContract.h>
