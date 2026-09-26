// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Mat4.cpp
// @brief 列主序 4x4 变换矩阵的实现。

#include <Math/Mat4.h>

#include <cmath>

namespace Cbl::Demo::Math
{
Mat4 Identity() noexcept
{
    Mat4 Result{};
    Result.Data[0] = 1.0F;
    Result.Data[5] = 1.0F;
    Result.Data[10] = 1.0F;
    Result.Data[15] = 1.0F;
    return Result;
}

Mat4 Perspective(float InVerticalFovRadians, float InAspectRatio, float InNearPlane, float InFarPlane) noexcept
{
    Mat4 Result{};
    const float FocalLength{1.0F / std::tan(InVerticalFovRadians * 0.5F)};

    Result.Data[0] = FocalLength / InAspectRatio;
    Result.Data[5] = FocalLength;
    Result.Data[10] = (InFarPlane + InNearPlane) / (InNearPlane - InFarPlane);
    Result.Data[11] = -1.0F;
    Result.Data[14] = (2.0F * InFarPlane * InNearPlane) / (InNearPlane - InFarPlane);
    return Result;
}

Mat4 LookAt(const Vec3& InEye, const Vec3& InTarget, const Vec3& InUp) noexcept
{
    const Vec3 Forward{Normalize(InTarget - InEye)};
    const Vec3 Side{Normalize(Cross(Forward, InUp))};
    const Vec3 Up{Cross(Side, Forward)};

    Mat4 Result{Identity()};
    Result.Data[0] = Side.X;
    Result.Data[4] = Side.Y;
    Result.Data[8] = Side.Z;
    Result.Data[1] = Up.X;
    Result.Data[5] = Up.Y;
    Result.Data[9] = Up.Z;
    Result.Data[2] = -Forward.X;
    Result.Data[6] = -Forward.Y;
    Result.Data[10] = -Forward.Z;
    Result.Data[12] = -Dot(Side, InEye);
    Result.Data[13] = -Dot(Up, InEye);
    Result.Data[14] = Dot(Forward, InEye);
    return Result;
}

Mat4 Multiply(const Mat4& InLeft, const Mat4& InRight) noexcept
{
    Mat4 Result{};
    for (int32_t Column{0}; Column < 4; ++Column)
    {
        for (int32_t Row{0}; Row < 4; ++Row)
        {
            float Accumulator{0.0F};
            for (int32_t Inner{0}; Inner < 4; ++Inner)
            {
                Accumulator += InLeft.Data[(Inner * 4) + Row] * InRight.Data[(Column * 4) + Inner];
            }
            Result.Data[(Column * 4) + Row] = Accumulator;
        }
    }
    return Result;
}

Mat4 FromTrs(const Vec3& InTranslation, const Quat& InRotation, const Vec3& InScale) noexcept
{
    const Quat Rotation{Normalize(InRotation)};

    const float XX{Rotation.X * Rotation.X};
    const float YY{Rotation.Y * Rotation.Y};
    const float ZZ{Rotation.Z * Rotation.Z};
    const float XY{Rotation.X * Rotation.Y};
    const float XZ{Rotation.X * Rotation.Z};
    const float YZ{Rotation.Y * Rotation.Z};
    const float WX{Rotation.W * Rotation.X};
    const float WY{Rotation.W * Rotation.Y};
    const float WZ{Rotation.W * Rotation.Z};

    Mat4 Result{};
    Result.Data[0] = (1.0F - (2.0F * (YY + ZZ))) * InScale.X;
    Result.Data[1] = (2.0F * (XY + WZ)) * InScale.X;
    Result.Data[2] = (2.0F * (XZ - WY)) * InScale.X;

    Result.Data[4] = (2.0F * (XY - WZ)) * InScale.Y;
    Result.Data[5] = (1.0F - (2.0F * (XX + ZZ))) * InScale.Y;
    Result.Data[6] = (2.0F * (YZ + WX)) * InScale.Y;

    Result.Data[8] = (2.0F * (XZ + WY)) * InScale.Z;
    Result.Data[9] = (2.0F * (YZ - WX)) * InScale.Z;
    Result.Data[10] = (1.0F - (2.0F * (XX + YY))) * InScale.Z;

    Result.Data[12] = InTranslation.X;
    Result.Data[13] = InTranslation.Y;
    Result.Data[14] = InTranslation.Z;
    Result.Data[15] = 1.0F;
    return Result;
}

Mat4 Inverse(const Mat4& InValue) noexcept
{
    const float* Source{InValue.Data};

    // 按余子式展开计算伴随矩阵，再除以行列式。
    float Cofactors[16]{};
    Cofactors[0] = (Source[5] * Source[10] * Source[15]) - (Source[5] * Source[11] * Source[14]) -
                   (Source[9] * Source[6] * Source[15]) + (Source[9] * Source[7] * Source[14]) +
                   (Source[13] * Source[6] * Source[11]) - (Source[13] * Source[7] * Source[10]);

    Cofactors[4] = -(Source[4] * Source[10] * Source[15]) + (Source[4] * Source[11] * Source[14]) +
                   (Source[8] * Source[6] * Source[15]) - (Source[8] * Source[7] * Source[14]) -
                   (Source[12] * Source[6] * Source[11]) + (Source[12] * Source[7] * Source[10]);

    Cofactors[8] = (Source[4] * Source[9] * Source[15]) - (Source[4] * Source[11] * Source[13]) -
                   (Source[8] * Source[5] * Source[15]) + (Source[8] * Source[7] * Source[13]) +
                   (Source[12] * Source[5] * Source[11]) - (Source[12] * Source[7] * Source[9]);

    Cofactors[12] = -(Source[4] * Source[9] * Source[14]) + (Source[4] * Source[10] * Source[13]) +
                    (Source[8] * Source[5] * Source[14]) - (Source[8] * Source[6] * Source[13]) -
                    (Source[12] * Source[5] * Source[10]) + (Source[12] * Source[6] * Source[9]);

    Cofactors[1] = -(Source[1] * Source[10] * Source[15]) + (Source[1] * Source[11] * Source[14]) +
                   (Source[9] * Source[2] * Source[15]) - (Source[9] * Source[3] * Source[14]) -
                   (Source[13] * Source[2] * Source[11]) + (Source[13] * Source[3] * Source[10]);

    Cofactors[5] = (Source[0] * Source[10] * Source[15]) - (Source[0] * Source[11] * Source[14]) -
                   (Source[8] * Source[2] * Source[15]) + (Source[8] * Source[3] * Source[14]) +
                   (Source[12] * Source[2] * Source[11]) - (Source[12] * Source[3] * Source[10]);

    Cofactors[9] = -(Source[0] * Source[9] * Source[15]) + (Source[0] * Source[11] * Source[13]) +
                   (Source[8] * Source[1] * Source[15]) - (Source[8] * Source[3] * Source[13]) -
                   (Source[12] * Source[1] * Source[11]) + (Source[12] * Source[3] * Source[9]);

    Cofactors[13] = (Source[0] * Source[9] * Source[14]) - (Source[0] * Source[10] * Source[13]) -
                    (Source[8] * Source[1] * Source[14]) + (Source[8] * Source[2] * Source[13]) +
                    (Source[12] * Source[1] * Source[10]) - (Source[12] * Source[2] * Source[9]);

    Cofactors[2] = (Source[1] * Source[6] * Source[15]) - (Source[1] * Source[7] * Source[14]) -
                   (Source[5] * Source[2] * Source[15]) + (Source[5] * Source[3] * Source[14]) +
                   (Source[13] * Source[2] * Source[7]) - (Source[13] * Source[3] * Source[6]);

    Cofactors[6] = -(Source[0] * Source[6] * Source[15]) + (Source[0] * Source[7] * Source[14]) +
                   (Source[4] * Source[2] * Source[15]) - (Source[4] * Source[3] * Source[14]) -
                   (Source[12] * Source[2] * Source[7]) + (Source[12] * Source[3] * Source[6]);

    Cofactors[10] = (Source[0] * Source[5] * Source[15]) - (Source[0] * Source[7] * Source[13]) -
                    (Source[4] * Source[1] * Source[15]) + (Source[4] * Source[3] * Source[13]) +
                    (Source[12] * Source[1] * Source[7]) - (Source[12] * Source[3] * Source[5]);

    Cofactors[14] = -(Source[0] * Source[5] * Source[14]) + (Source[0] * Source[6] * Source[13]) +
                    (Source[4] * Source[1] * Source[14]) - (Source[4] * Source[2] * Source[13]) -
                    (Source[12] * Source[1] * Source[6]) + (Source[12] * Source[2] * Source[5]);

    Cofactors[3] = -(Source[1] * Source[6] * Source[11]) + (Source[1] * Source[7] * Source[10]) +
                   (Source[5] * Source[2] * Source[11]) - (Source[5] * Source[3] * Source[10]) -
                   (Source[9] * Source[2] * Source[7]) + (Source[9] * Source[3] * Source[6]);

    Cofactors[7] = (Source[0] * Source[6] * Source[11]) - (Source[0] * Source[7] * Source[10]) -
                   (Source[4] * Source[2] * Source[11]) + (Source[4] * Source[3] * Source[10]) +
                   (Source[8] * Source[2] * Source[7]) - (Source[8] * Source[3] * Source[6]);

    Cofactors[11] = -(Source[0] * Source[5] * Source[11]) + (Source[0] * Source[7] * Source[9]) +
                    (Source[4] * Source[1] * Source[11]) - (Source[4] * Source[3] * Source[9]) -
                    (Source[8] * Source[1] * Source[7]) + (Source[8] * Source[3] * Source[5]);

    Cofactors[15] = (Source[0] * Source[5] * Source[10]) - (Source[0] * Source[6] * Source[9]) -
                    (Source[4] * Source[1] * Source[10]) + (Source[4] * Source[2] * Source[9]) +
                    (Source[8] * Source[1] * Source[6]) - (Source[8] * Source[2] * Source[5]);

    const float Determinant{(Source[0] * Cofactors[0]) + (Source[1] * Cofactors[4]) + (Source[2] * Cofactors[8]) +
                            (Source[3] * Cofactors[12])};

    if (std::fabs(Determinant) < 1.0e-12F)
    {
        return Identity();
    }

    const float InverseDeterminant{1.0F / Determinant};
    Mat4 Result{};
    for (int32_t Index{0}; Index < 16; ++Index)
    {
        Result.Data[Index] = Cofactors[Index] * InverseDeterminant;
    }
    return Result;
}

void DecomposeTrs(const Mat4& InMatrix, Vec3& OutTranslation, Quat& OutRotation, Vec3& OutScale) noexcept
{
    OutTranslation = Vec3{InMatrix.Data[12], InMatrix.Data[13], InMatrix.Data[14]};

    const Vec3 Column0{InMatrix.Data[0], InMatrix.Data[1], InMatrix.Data[2]};
    const Vec3 Column1{InMatrix.Data[4], InMatrix.Data[5], InMatrix.Data[6]};
    const Vec3 Column2{InMatrix.Data[8], InMatrix.Data[9], InMatrix.Data[10]};

    float ScaleX{Length(Column0)};
    const float ScaleY{Length(Column1)};
    const float ScaleZ{Length(Column2)};

    // 行列式为负表示含镜像，把它归到 X 轴的缩放上。
    if (Dot(Column0, Cross(Column1, Column2)) < 0.0F)
    {
        ScaleX = -ScaleX;
    }

    OutScale = Vec3{ScaleX, ScaleY, ScaleZ};

    const float InverseX{(ScaleX != 0.0F) ? (1.0F / ScaleX) : 0.0F};
    const float InverseY{(ScaleY != 0.0F) ? (1.0F / ScaleY) : 0.0F};
    const float InverseZ{(ScaleZ != 0.0F) ? (1.0F / ScaleZ) : 0.0F};

    // 去缩放后得到纯旋转矩阵，按行主序命名便于套用标准公式。
    const float M00{InMatrix.Data[0] * InverseX};
    const float M10{InMatrix.Data[1] * InverseX};
    const float M20{InMatrix.Data[2] * InverseX};

    const float M01{InMatrix.Data[4] * InverseY};
    const float M11{InMatrix.Data[5] * InverseY};
    const float M21{InMatrix.Data[6] * InverseY};

    const float M02{InMatrix.Data[8] * InverseZ};
    const float M12{InMatrix.Data[9] * InverseZ};
    const float M22{InMatrix.Data[10] * InverseZ};

    const float Trace{M00 + M11 + M22};
    if (Trace > 0.0F)
    {
        const float Root{std::sqrt(Trace + 1.0F)};
        const float Scale{0.5F / Root};
        OutRotation = Quat{(M21 - M12) * Scale, (M02 - M20) * Scale, (M10 - M01) * Scale, 0.25F / Scale};
    }
    else if ((M00 > M11) && (M00 > M22))
    {
        const float Root{std::sqrt(1.0F + M00 - M11 - M22)};
        const float Scale{0.5F / Root};
        OutRotation = Quat{0.25F / Scale, (M10 + M01) * Scale, (M02 + M20) * Scale, (M21 - M12) * Scale};
    }
    else if (M11 > M22)
    {
        const float Root{std::sqrt(1.0F + M11 - M00 - M22)};
        const float Scale{0.5F / Root};
        OutRotation = Quat{(M10 + M01) * Scale, 0.25F / Scale, (M21 + M12) * Scale, (M02 - M20) * Scale};
    }
    else
    {
        const float Root{std::sqrt(1.0F + M22 - M00 - M11)};
        const float Scale{0.5F / Root};
        OutRotation = Quat{(M02 + M20) * Scale, (M21 + M12) * Scale, 0.25F / Scale, (M10 - M01) * Scale};
    }

    OutRotation = Normalize(OutRotation);
}
}  // namespace Cbl::Demo::Math
