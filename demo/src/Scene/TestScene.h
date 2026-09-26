// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file TestScene.h
// @brief 测试用 3D 场景：材质分区地面、台阶、斜坡与障碍。

#pragma once

#include <Render/Mesh.h>

namespace Cbl::Demo::Scene
{
/// 程序化构建的测试场景。
///
/// 几何在世界空间一次性烘焙成形，分为实心面片与网格线两份，便于分别绘制。
class TestScene
{
public:
    /// 构建全部场景几何。
    void Build();

    /// @return 实心几何（GL_TRIANGLES）。
    [[nodiscard]] const Render::MeshData& GetSolidGeometry() const noexcept;

    /// @return 线几何（GL_LINES）。
    [[nodiscard]] const Render::MeshData& GetLineGeometry() const noexcept;

private:
    Render::MeshData SolidGeometry;
    Render::MeshData LineGeometry;
};
}  // namespace Cbl::Demo::Scene
