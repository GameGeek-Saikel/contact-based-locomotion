/* CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
 * SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
 * SPDX-License-Identifier: MIT
 *
 * @file cbl_abi_c_test.c
 * @brief C ABI 的**纯 C** 编译单元烟雾测试：只包含 CblAbi.h 并调用它，证明头文件是合法 C。
 *
 * 这个文件必须由 **C 编译器**编译（不是 C++）。它只做「能编译 + 能调用」：版本/尺寸自检、
 * 空接触物理步的哈希、快照重置与写入接触。数值正确性由 C++ 侧的 CblAbiTest 负责。
 *
 * 任何一步失败以非零退出码结束，CMake/ctest 把它当成失败。
 */

#include <cbl/capi/CblAbi.h>

#include <stdio.h>
#include <string.h>

int main(void)
{
    CblStepInput input;
    CblStepResult result;
    CblCollisionSnapshot snapshot;
    CblContactHot hot;
    CblContactCold cold;
    ECblPushResult push;
    uint64_t hash;

    if ((cbl_get_abi_version() >> 16U) != (uint32_t)CBL_ABI_VERSION_MAJOR)
    {
        return 1;
    }
    if (cbl_check_abi_version(CBL_ABI_VERSION_CURRENT) != ECblStatus_Ok)
    {
        return 2;
    }
    if (cbl_get_struct_size(ECblStructKind_CanonicalState) != 48U)
    {
        return 3;
    }
    if (cbl_get_struct_size(ECblStructKind_Count) != 0U)
    {
        return 4;
    }
    if (cbl_default_snapshot_bytes() != (uint64_t)sizeof(CblCollisionSnapshot))
    {
        return 5;
    }
    if (cbl_snapshot_bytes(CBL_DEFAULT_MAX_ACTORS, CBL_DEFAULT_MAX_CONTACTS) != cbl_default_snapshot_bytes())
    {
        return 6;
    }

    memset(&input, 0, sizeof(input));
    memset(&result, 0, sizeof(result));
    input.struct_size = sizeof(input);
    result.struct_size = sizeof(result);
    input.Delta.Numerator = 1U;
    input.Delta.Denominator = 60U;
    input.Medium.Gravity = 9.81;
    if (cbl_step(&input, &result) != ECblStatus_Ok)
    {
        return 7;
    }

    hash = cbl_hash_state(&result.State, 0U);
    if (hash == 0U)
    {
        return 8;
    }
    (void)printf("cbl_abi_c_test: version=0x%08X step_hash=0x%016llX snapshot_bytes=%llu\n",
                 (unsigned)cbl_get_abi_version(),
                 (unsigned long long)hash,
                 (unsigned long long)cbl_default_snapshot_bytes());

    memset(&snapshot, 0, sizeof(snapshot));
    if (cbl_reset_snapshot(&snapshot) != ECblStatus_Ok)
    {
        return 9;
    }

    memset(&hot, 0, sizeof(hot));
    memset(&cold, 0, sizeof(cold));
    hot.Key.ProbeIndex = 1U;
    hot.NormalZ = 32767;
    hot.Penetration = 4194304;
    cold.Flags = (uint16_t)ECblSurfaceFlag_SupportCapable;
    if (cbl_push_actor_contact(&snapshot, 0U, &hot, &cold, &push) != ECblStatus_Ok)
    {
        return 10;
    }
    if (push != ECblPushResult_Added)
    {
        return 11;
    }
    if (cbl_hash_snapshot(&snapshot, 0U) == 0U)
    {
        return 12;
    }
    return 0;
}
