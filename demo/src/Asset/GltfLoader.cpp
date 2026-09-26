// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file GltfLoader.cpp
// @brief cgltf 到 GltfAsset 的转换实现。

#include <Asset/GltfLoader.h>

#include <cstring>
#include <cstdio>

// cgltf 是第三方单头库：整体屏蔽其告警，避免污染本项目的 /W4 /WX 警告门禁。
#if defined(_MSC_VER)
#  pragma warning(push, 0)
#endif
#define CGLTF_IMPLEMENTATION
#include <cgltf.h>
#if defined(_MSC_VER)
#  pragma warning(pop)
#endif

namespace Cbl::Demo::Asset
{
int32_t GltfAsset::FindAnimation(const char* InName) const noexcept
{
    if (InName == nullptr)
    {
        return -1;
    }

    for (size_t Index{0}; Index < Animations.size(); ++Index)
    {
        if (Animations[Index].Name == InName)
        {
            return static_cast<int32_t>(Index);
        }
    }
    return -1;
}

int32_t GltfAsset::FindNode(const char* InName) const noexcept
{
    if (InName == nullptr)
    {
        return -1;
    }

    for (size_t Index{0}; Index < NodeNames.size(); ++Index)
    {
        if (NodeNames[Index] == InName)
        {
            return static_cast<int32_t>(Index);
        }
    }
    return -1;
}

namespace
{
/// 读取访问器为浮点数组；失败返回 false。
bool ReadAccessorFloats(const cgltf_accessor* InAccessor, int32_t InComponentCount, std::vector<float>& OutValues)
{
    if ((InAccessor == nullptr) || (InComponentCount <= 0))
    {
        return false;
    }

    const size_t ElementCount{static_cast<size_t>(InAccessor->count)};
    const size_t ComponentCount{static_cast<size_t>(InComponentCount)};
    OutValues.assign(ElementCount * ComponentCount, 0.0F);

    for (size_t Element{0}; Element < ElementCount; ++Element)
    {
        cgltf_float Components[4]{0.0F, 0.0F, 0.0F, 0.0F};
        if (cgltf_accessor_read_float(InAccessor, static_cast<cgltf_size>(Element), Components, ComponentCount) == 0)
        {
            return false;
        }

        for (size_t Component{0}; Component < ComponentCount; ++Component)
        {
            OutValues[(Element * ComponentCount) + Component] = Components[Component];
        }
    }
    return true;
}

/// 把 cgltf 的 16 个 float 转成本项目的列主序矩阵。
Math::Mat4 ToMat4(const cgltf_float* InValues) noexcept
{
    return glm::make_mat4(InValues);
}

/// 取节点局部变换（含 TRS 组合）。
Math::Mat4 LocalTransformOf(const cgltf_node& InNode) noexcept
{
    cgltf_float Values[16]{};
    cgltf_node_transform_local(&InNode, Values);
    return ToMat4(Values);
}

/// 把材质基色写入顶点色；无材质时用中性灰。
Math::Vec3 BaseColorOf(const cgltf_material* InMaterial) noexcept
{
    if ((InMaterial == nullptr) || !InMaterial->has_pbr_metallic_roughness)
    {
        return Math::Vec3{0.72F, 0.72F, 0.74F};
    }

    const cgltf_pbr_metallic_roughness& Pbr{InMaterial->pbr_metallic_roughness};
    return Math::Vec3{Pbr.base_color_factor[0], Pbr.base_color_factor[1], Pbr.base_color_factor[2]};
}

/// 把单个图元展开进顶点与索引数组。
bool AppendPrimitive(const cgltf_data& InData, const cgltf_primitive& InPrimitive, GltfAsset& InOutAsset)
{
    if (InPrimitive.type != cgltf_primitive_type_triangles)
    {
        std::fprintf(stderr, "GltfLoader: 跳过非三角图元。\n");
        return true;
    }

    const cgltf_accessor* PositionAccessor{cgltf_find_accessor(&InPrimitive, cgltf_attribute_type_position, 0)};
    if (PositionAccessor == nullptr)
    {
        std::fprintf(stderr, "GltfLoader: 图元缺少 POSITION 属性。\n");
        return false;
    }

    std::vector<float> Positions;
    if (!ReadAccessorFloats(PositionAccessor, 3, Positions))
    {
        std::fprintf(stderr, "GltfLoader: 读取 POSITION 失败。\n");
        return false;
    }

    std::vector<float> Normals;
    const cgltf_accessor* NormalAccessor{cgltf_find_accessor(&InPrimitive, cgltf_attribute_type_normal, 0)};
    if (NormalAccessor != nullptr)
    {
        ReadAccessorFloats(NormalAccessor, 3, Normals);
    }

    std::vector<float> JointIndices;
    const cgltf_accessor* JointAccessor{cgltf_find_accessor(&InPrimitive, cgltf_attribute_type_joints, 0)};
    if (JointAccessor != nullptr)
    {
        ReadAccessorFloats(JointAccessor, 4, JointIndices);
    }

    std::vector<float> JointWeights;
    const cgltf_accessor* WeightAccessor{cgltf_find_accessor(&InPrimitive, cgltf_attribute_type_weights, 0)};
    if (WeightAccessor != nullptr)
    {
        ReadAccessorFloats(WeightAccessor, 4, JointWeights);
    }

    const Math::Vec3 Color{BaseColorOf(InPrimitive.material)};
    const size_t VertexCount{static_cast<size_t>(PositionAccessor->count)};
    const uint32_t BaseVertex{static_cast<uint32_t>(InOutAsset.Vertices.size())};

    InOutAsset.Vertices.reserve(InOutAsset.Vertices.size() + VertexCount);
    for (size_t Vertex{0}; Vertex < VertexCount; ++Vertex)
    {
        SkinnedVertex Loaded{};
        Loaded.Position = Math::Vec3{
            Positions[(Vertex * 3) + 0], Positions[(Vertex * 3) + 1], Positions[(Vertex * 3) + 2]};
        Loaded.Color = Color;

        if (((Vertex * 3) + 2) < Normals.size())
        {
            Loaded.Normal = Math::Vec3{Normals[(Vertex * 3) + 0], Normals[(Vertex * 3) + 1], Normals[(Vertex * 3) + 2]};
        }

        if (((Vertex * 4) + 3) < JointIndices.size())
        {
            for (int32_t Component{0}; Component < 4; ++Component)
            {
                Loaded.JointIndices[Component] = JointIndices[(Vertex * 4) + static_cast<size_t>(Component)];
            }
        }

        if (((Vertex * 4) + 3) < JointWeights.size())
        {
            float WeightSum{0.0F};
            for (int32_t Component{0}; Component < 4; ++Component)
            {
                const float Weight{JointWeights[(Vertex * 4) + static_cast<size_t>(Component)]};
                Loaded.JointWeights[Component] = Weight;
                WeightSum += Weight;
            }

            // 归一化权重，避免资产里的取整误差导致蒙皮缩放。
            if (WeightSum > 0.0F)
            {
                for (float& Weight : Loaded.JointWeights)
                {
                    Weight /= WeightSum;
                }
            }
        }

        InOutAsset.Vertices.push_back(Loaded);
    }

    if (InPrimitive.indices != nullptr)
    {
        const size_t IndexCount{static_cast<size_t>(InPrimitive.indices->count)};
        InOutAsset.Indices.reserve(InOutAsset.Indices.size() + IndexCount);
        for (size_t Index{0}; Index < IndexCount; ++Index)
        {
            const cgltf_size LocalIndex{cgltf_accessor_read_index(InPrimitive.indices, static_cast<cgltf_size>(Index))};
            InOutAsset.Indices.push_back(BaseVertex + static_cast<uint32_t>(LocalIndex));
        }
    }
    else
    {
        InOutAsset.Indices.reserve(InOutAsset.Indices.size() + VertexCount);
        for (size_t Index{0}; Index < VertexCount; ++Index)
        {
            InOutAsset.Indices.push_back(BaseVertex + static_cast<uint32_t>(Index));
        }
    }

    (void)InData;
    return true;
}

/// 依据关节与父节点表计算节点全局变换。
Math::Mat4 GlobalTransformOf(
    int32_t InNode,
    const std::vector<Math::Mat4>& InLocals,
    const std::vector<int32_t>& InParents,
    std::vector<Math::Mat4>& InOutCache,
    std::vector<uint8_t>& InOutResolved)
{
    if ((InNode < 0) || (InNode >= static_cast<int32_t>(InLocals.size())))
    {
        return Math::Identity();
    }

    if (InOutResolved[static_cast<size_t>(InNode)] != 0U)
    {
        return InOutCache[static_cast<size_t>(InNode)];
    }

    // 先标记为已解析，避免层级异常时无限递归。
    InOutResolved[static_cast<size_t>(InNode)] = 1U;

    const Math::Mat4 Local{InLocals[static_cast<size_t>(InNode)]};
    const int32_t Parent{InParents[static_cast<size_t>(InNode)]};
    const Math::Mat4 Result{
        Parent >= 0 ? (GlobalTransformOf(Parent, InLocals, InParents, InOutCache, InOutResolved) * Local)
                    : Local};

    InOutCache[static_cast<size_t>(InNode)] = Result;
    return Result;
}
}  // namespace

bool LoadGltf(const char* InFilePath, GltfAsset& OutAsset) noexcept
{
    if (InFilePath == nullptr)
    {
        return false;
    }

    cgltf_options Options{};
    cgltf_data* Data{nullptr};

    cgltf_result Result{cgltf_parse_file(&Options, InFilePath, &Data)};
    if (Result != cgltf_result_success)
    {
        std::fprintf(stderr, "GltfLoader: 解析 %s 失败（错误码 %d）。\n", InFilePath, static_cast<int32_t>(Result));
        return false;
    }

    Result = cgltf_load_buffers(&Options, Data, InFilePath);
    if (Result != cgltf_result_success)
    {
        std::fprintf(stderr, "GltfLoader: 加载缓冲失败（错误码 %d）。\n", static_cast<int32_t>(Result));
        cgltf_free(Data);
        return false;
    }

    OutAsset = GltfAsset{};

    // ===== 网格 =====
    const cgltf_node* MeshNode{nullptr};
    for (cgltf_size NodeIndex{0}; NodeIndex < Data->nodes_count; ++NodeIndex)
    {
        if (Data->nodes[NodeIndex].mesh != nullptr)
        {
            MeshNode = &Data->nodes[NodeIndex];
            OutAsset.MeshNodeIndex = static_cast<int32_t>(NodeIndex);
            break;
        }
    }

    if ((MeshNode == nullptr) || (MeshNode->mesh == nullptr))
    {
        std::fprintf(stderr, "GltfLoader: 找不到带网格的节点。\n");
        cgltf_free(Data);
        return false;
    }

    for (cgltf_size PrimitiveIndex{0}; PrimitiveIndex < MeshNode->mesh->primitives_count; ++PrimitiveIndex)
    {
        if (!AppendPrimitive(*Data, MeshNode->mesh->primitives[PrimitiveIndex], OutAsset))
        {
            cgltf_free(Data);
            return false;
        }
    }

    // ===== 节点层级 =====
    const size_t NodeCount{static_cast<size_t>(Data->nodes_count)};
    OutAsset.NodeLocalTransforms.resize(NodeCount, Math::Identity());
    OutAsset.NodeParents.assign(NodeCount, -1);

    OutAsset.NodeNames.resize(NodeCount);
    for (size_t NodeIndex{0}; NodeIndex < NodeCount; ++NodeIndex)
    {
        OutAsset.NodeNames[NodeIndex] = (Data->nodes[NodeIndex].name != nullptr) ? Data->nodes[NodeIndex].name : "";
    }

    OutAsset.NodeTranslations.assign(NodeCount, Math::Vec3{0.0F, 0.0F, 0.0F});
    OutAsset.NodeRotations.assign(NodeCount, Math::Quat{});
    OutAsset.NodeScales.assign(NodeCount, Math::Vec3{1.0F, 1.0F, 1.0F});

    for (size_t NodeIndex{0}; NodeIndex < NodeCount; ++NodeIndex)
    {
        const cgltf_node& Source{Data->nodes[NodeIndex]};

        Math::Vec3 Translation{0.0F, 0.0F, 0.0F};
        Math::Quat Rotation{};
        Math::Vec3 Scale{1.0F, 1.0F, 1.0F};

        if (Source.has_matrix)
        {
            if (!Math::DecomposeTrs(LocalTransformOf(Source), Translation, Rotation, Scale))
            {
                std::fprintf(stderr, "GltfLoader: 节点 %zu 的矩阵无法分解，改用默认 TRS。\n", NodeIndex);
            }
        }
        else
        {
            if (Source.has_translation)
            {
                Translation = Math::Vec3{Source.translation[0], Source.translation[1], Source.translation[2]};
            }
            if (Source.has_rotation)
            {
                Rotation = Math::FromXyzw(
                    Source.rotation[0], Source.rotation[1], Source.rotation[2], Source.rotation[3]);
            }
            if (Source.has_scale)
            {
                Scale = Math::Vec3{Source.scale[0], Source.scale[1], Source.scale[2]};
            }
        }

        OutAsset.NodeTranslations[NodeIndex] = Translation;
        OutAsset.NodeRotations[NodeIndex] = Rotation;
        OutAsset.NodeScales[NodeIndex] = Scale;
        OutAsset.NodeLocalTransforms[NodeIndex] = Math::ComposeTrs(Translation, Rotation, Scale);

        for (cgltf_size ChildIndex{0}; ChildIndex < Data->nodes[NodeIndex].children_count; ++ChildIndex)
        {
            const cgltf_node* Child{Data->nodes[NodeIndex].children[ChildIndex]};
            const cgltf_size ChildOrdinal{static_cast<cgltf_size>(Child - Data->nodes)};
            OutAsset.NodeParents[static_cast<size_t>(ChildOrdinal)] = static_cast<int32_t>(NodeIndex);
        }
    }

    // ===== 骨架 =====
    const cgltf_skin* Skin{MeshNode->skin};
    if (Skin == nullptr)
    {
        std::fprintf(stderr, "GltfLoader: 网格没有绑定骨架。\n");
        cgltf_free(Data);
        return false;
    }

    const size_t JointCount{static_cast<size_t>(Skin->joints_count)};
    OutAsset.Skin.JointNodes.resize(JointCount, -1);
    OutAsset.Skin.InverseBindMatrices.assign(JointCount, Math::Identity());

    // 逆绑定矩阵按 MAT4 逐元素读取。
    if (Skin->inverse_bind_matrices != nullptr)
    {
        for (size_t Joint{0}; Joint < JointCount; ++Joint)
        {
            cgltf_float Values[16]{};
            if (cgltf_accessor_read_float(
                    Skin->inverse_bind_matrices, static_cast<cgltf_size>(Joint), Values, 16) != 0)
            {
                OutAsset.Skin.InverseBindMatrices[Joint] = ToMat4(Values);
            }
        }
    }

    for (size_t Joint{0}; Joint < JointCount; ++Joint)
    {
        OutAsset.Skin.JointNodes[Joint] = static_cast<int32_t>(Skin->joints[Joint] - Data->nodes);
    }

    // ===== 动画 =====
    OutAsset.Animations.reserve(static_cast<size_t>(Data->animations_count));
    for (cgltf_size AnimationIndex{0}; AnimationIndex < Data->animations_count; ++AnimationIndex)
    {
        const cgltf_animation& Source{Data->animations[AnimationIndex]};
        AnimationClip Clip{};
        Clip.Name = (Source.name != nullptr) ? Source.name : "";

        Clip.Channels.reserve(static_cast<size_t>(Source.channels_count));
        for (cgltf_size ChannelIndex{0}; ChannelIndex < Source.channels_count; ++ChannelIndex)
        {
            const cgltf_animation_channel& SourceChannel{Source.channels[ChannelIndex]};
            if ((SourceChannel.target_node == nullptr) || (SourceChannel.sampler == nullptr))
            {
                continue;
            }

            AnimationChannel Channel{};
            Channel.TargetNode = static_cast<int32_t>(SourceChannel.target_node - Data->nodes);

            switch (SourceChannel.target_path)
            {
                case cgltf_animation_path_type_translation:
                    Channel.Path = EAnimationPath::Translation;
                    Channel.ComponentCount = 3;
                    break;
                case cgltf_animation_path_type_rotation:
                    Channel.Path = EAnimationPath::Rotation;
                    Channel.ComponentCount = 4;
                    break;
                case cgltf_animation_path_type_scale:
                    Channel.Path = EAnimationPath::Scale;
                    Channel.ComponentCount = 3;
                    break;
                default:
                    continue;
            }

            if (!ReadAccessorFloats(SourceChannel.sampler->input, 1, Channel.Times) ||
                !ReadAccessorFloats(SourceChannel.sampler->output, Channel.ComponentCount, Channel.Values))
            {
                continue;
            }

            if (!Channel.Times.empty())
            {
                Clip.Duration = Channel.Times.back() > Clip.Duration ? Channel.Times.back() : Clip.Duration;
            }

            Clip.Channels.push_back(Channel);
        }

        OutAsset.Animations.push_back(Clip);
    }

    // ===== 包围盒 =====
    if (!OutAsset.Vertices.empty())
    {
        OutAsset.BoundsMin = OutAsset.Vertices[0].Position;
        OutAsset.BoundsMax = OutAsset.Vertices[0].Position;
        for (const SkinnedVertex& Vertex : OutAsset.Vertices)
        {
            OutAsset.BoundsMin.x = Vertex.Position.x < OutAsset.BoundsMin.x ? Vertex.Position.x : OutAsset.BoundsMin.x;
            OutAsset.BoundsMin.y = Vertex.Position.y < OutAsset.BoundsMin.y ? Vertex.Position.y : OutAsset.BoundsMin.y;
            OutAsset.BoundsMin.z = Vertex.Position.z < OutAsset.BoundsMin.z ? Vertex.Position.z : OutAsset.BoundsMin.z;

            OutAsset.BoundsMax.x = Vertex.Position.x > OutAsset.BoundsMax.x ? Vertex.Position.x : OutAsset.BoundsMax.x;
            OutAsset.BoundsMax.y = Vertex.Position.y > OutAsset.BoundsMax.y ? Vertex.Position.y : OutAsset.BoundsMax.y;
            OutAsset.BoundsMax.z = Vertex.Position.z > OutAsset.BoundsMax.z ? Vertex.Position.z : OutAsset.BoundsMax.z;
        }
    }

    std::printf(
        "GltfLoader: %zu 顶点 / %zu 索引 / %zu 节点 / %zu 关节 / %zu 动画\n",
        OutAsset.Vertices.size(),
        OutAsset.Indices.size(),
        OutAsset.NodeLocalTransforms.size(),
        OutAsset.Skin.JointNodes.size(),
        OutAsset.Animations.size());
    std::printf(
        "GltfLoader: 包围盒 min=(%.3f, %.3f, %.3f) max=(%.3f, %.3f, %.3f)\n",
        static_cast<double>(OutAsset.BoundsMin.x),
        static_cast<double>(OutAsset.BoundsMin.y),
        static_cast<double>(OutAsset.BoundsMin.z),
        static_cast<double>(OutAsset.BoundsMax.x),
        static_cast<double>(OutAsset.BoundsMax.y),
        static_cast<double>(OutAsset.BoundsMax.z));

    cgltf_free(Data);
    return true;
}
}  // namespace Cbl::Demo::Asset
