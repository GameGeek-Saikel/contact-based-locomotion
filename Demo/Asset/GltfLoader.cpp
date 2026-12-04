// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GltfLoader.cpp
 * @brief cgltf 到 GltfAsset 的转换实现。
 */

#include <Demo/Asset/GltfLoader.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

// cgltf 是第三方单头库：整体屏蔽其告警，避免污染本项目的 /W4 /WX 警告门禁。
#if defined(_MSC_VER)
#pragma warning(push, 0)
#endif
#define CGLTF_IMPLEMENTATION
#include <cgltf.h>
#if defined(_MSC_VER)
#pragma warning(pop)
#endif

namespace
{
    namespace Math = Cbl::Demo::Math;

    using AnimationChannel = Cbl::Demo::Asset::AnimationChannel;
    using AnimationClip = Cbl::Demo::Asset::AnimationClip;
    using AnimationPath = Cbl::Demo::Asset::AnimationPath;
    using GltfAsset = Cbl::Demo::Asset::GltfAsset;
    using NodeTrs = Cbl::Demo::Asset::NodeTrs;
    using SkinnedVertex = Cbl::Demo::Asset::SkinnedVertex;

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
            if (cgltf_accessor_read_float(InAccessor, static_cast<cgltf_size>(Element), Components, ComponentCount) ==
                0)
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

    /** 把 cgltf 的 16 个 float 转成本项目的列主序矩阵。 */
    Math::Mat4 ToMat4(const cgltf_float* InValues) noexcept
    {
        return glm::make_mat4(InValues);
    }

    Math::Mat4 LocalTransformOf(const cgltf_node& InNode) noexcept
    {
        cgltf_float Values[16]{};
        cgltf_node_transform_local(&InNode, Values);
        return ToMat4(Values);
    }

    /** 无材质时返回中性灰。 */
    Math::Vec3 BaseColorOf(const cgltf_material* InMaterial) noexcept
    {
        if ((InMaterial == nullptr) || !InMaterial->has_pbr_metallic_roughness)
        {
            return Math::Vec3{0.72F, 0.72F, 0.74F};
        }

        const cgltf_pbr_metallic_roughness& Pbr{InMaterial->pbr_metallic_roughness};
        return Math::Vec3{Pbr.base_color_factor[0], Pbr.base_color_factor[1], Pbr.base_color_factor[2]};
    }

    struct PrimitiveAttributes
    {
        std::vector<float> Positions;
        std::vector<float> Normals;
        std::vector<float> JointIndices;
        std::vector<float> JointWeights;
        Math::Vec3 Color{1.0F, 1.0F, 1.0F};
        size_t VertexCount{0};
    };

    enum class PrimitiveAttribute : uint8_t
    {
        Normals = 0,
        JointIndices = 1,
        JointWeights = 2,
    };

    /** 读取一个可选属性；该属性不存在时返回 true 且不改动输出。 */
    [[nodiscard]] bool ReadOptionalAttribute(const cgltf_primitive& InPrimitive,
                                             PrimitiveAttribute InAttribute,
                                             PrimitiveAttributes& OutAttributes)
    {
        cgltf_attribute_type Type{cgltf_attribute_type_normal};
        int32_t ComponentCount{3};
        std::vector<float>* Target{&OutAttributes.Normals};

        switch (InAttribute)
        {
            case PrimitiveAttribute::Normals:
                break;

            case PrimitiveAttribute::JointIndices:
                Type = cgltf_attribute_type_joints;
                ComponentCount = 4;
                Target = &OutAttributes.JointIndices;
                break;

            case PrimitiveAttribute::JointWeights:
                Type = cgltf_attribute_type_weights;
                ComponentCount = 4;
                Target = &OutAttributes.JointWeights;
                break;
        }

        const cgltf_accessor* Accessor{cgltf_find_accessor(&InPrimitive, Type, 0)};
        if (Accessor == nullptr)
        {
            return true;
        }

        return ReadAccessorFloats(Accessor, ComponentCount, *Target);
    }

    /** 读取一个图元的全部属性；缺少 POSITION 视为失败。 */
    [[nodiscard]] bool ReadPrimitiveAttributes(const cgltf_primitive& InPrimitive, PrimitiveAttributes& OutAttributes)
    {
        const cgltf_accessor* PositionAccessor{cgltf_find_accessor(&InPrimitive, cgltf_attribute_type_position, 0)};
        if (PositionAccessor == nullptr)
        {
            std::fprintf(stderr, "GltfLoader: primitive is missing the POSITION attribute.\n");
            return false;
        }

        if (!ReadAccessorFloats(PositionAccessor, 3, OutAttributes.Positions))
        {
            std::fprintf(stderr, "GltfLoader: failed to read POSITION.\n");
            return false;
        }

        OutAttributes.VertexCount = static_cast<size_t>(PositionAccessor->count);
        OutAttributes.Color = BaseColorOf(InPrimitive.material);

        return ReadOptionalAttribute(InPrimitive, PrimitiveAttribute::Normals, OutAttributes) &&
               ReadOptionalAttribute(InPrimitive, PrimitiveAttribute::JointIndices, OutAttributes) &&
               ReadOptionalAttribute(InPrimitive, PrimitiveAttribute::JointWeights, OutAttributes);
    }

    /** 读取并归一化关节权重，避免资产里的取整误差导致蒙皮缩放。 */
    void ApplyJointWeights(const PrimitiveAttributes& InAttributes, size_t InVertex, SkinnedVertex& InOutVertex)
    {
        if (((InVertex * 4) + 3) >= InAttributes.JointWeights.size())
        {
            return;
        }

        float WeightSum{0.0F};
        for (int32_t Component{0}; Component < 4; ++Component)
        {
            const float Weight{InAttributes.JointWeights[(InVertex * 4) + static_cast<size_t>(Component)]};
            InOutVertex.JointWeights[Component] = Weight;
            WeightSum += Weight;
        }

        if (WeightSum <= 0.0F)
        {
            return;
        }

        for (float& Weight : InOutVertex.JointWeights)
        {
            Weight /= WeightSum;
        }
    }

    [[nodiscard]] SkinnedVertex MakeSkinnedVertex(const PrimitiveAttributes& InAttributes, size_t InVertex)
    {
        SkinnedVertex Result{};
        Result.Position = Math::Vec3{InAttributes.Positions[(InVertex * 3) + 0],
                                     InAttributes.Positions[(InVertex * 3) + 1],
                                     InAttributes.Positions[(InVertex * 3) + 2]};
        Result.Color = InAttributes.Color;

        if (((InVertex * 3) + 2) < InAttributes.Normals.size())
        {
            Result.Normal = Math::Vec3{InAttributes.Normals[(InVertex * 3) + 0],
                                       InAttributes.Normals[(InVertex * 3) + 1],
                                       InAttributes.Normals[(InVertex * 3) + 2]};
        }

        if (((InVertex * 4) + 3) < InAttributes.JointIndices.size())
        {
            for (int32_t Component{0}; Component < 4; ++Component)
            {
                Result.JointIndices[Component] =
                    InAttributes.JointIndices[(InVertex * 4) + static_cast<size_t>(Component)];
            }
        }

        ApplyJointWeights(InAttributes, InVertex, Result);
        return Result;
    }

    struct PrimitiveAppendRequest
    {
        const cgltf_primitive* Primitive{nullptr};
        size_t VertexCount{0};
        uint32_t BaseVertex{0};
    };

    /** 写入图元索引；没有索引缓冲时按顶点顺序生成。 */
    void AppendPrimitiveIndices(const PrimitiveAppendRequest& InRequest, GltfAsset& InOutAsset)
    {
        const bool HasIndices{InRequest.Primitive->indices != nullptr};
        const size_t IndexCount{HasIndices ? static_cast<size_t>(InRequest.Primitive->indices->count)
                                           : InRequest.VertexCount};

        InOutAsset.Indices.reserve(InOutAsset.Indices.size() + IndexCount);
        for (size_t Index{0}; Index < IndexCount; ++Index)
        {
            const uint32_t LocalIndex{HasIndices ? static_cast<uint32_t>(cgltf_accessor_read_index(
                                                       InRequest.Primitive->indices, static_cast<cgltf_size>(Index)))
                                                 : static_cast<uint32_t>(Index)};

            InOutAsset.Indices.push_back(InRequest.BaseVertex + LocalIndex);
        }
    }

    bool AppendPrimitive(const cgltf_primitive& InPrimitive, GltfAsset& InOutAsset)
    {
        if (InPrimitive.type != cgltf_primitive_type_triangles)
        {
            std::fprintf(stderr, "GltfLoader: skipping non-triangle primitive.\n");
            return true;
        }

        PrimitiveAttributes Attributes{};
        if (!ReadPrimitiveAttributes(InPrimitive, Attributes))
        {
            return false;
        }

        const uint32_t BaseVertex{static_cast<uint32_t>(InOutAsset.Vertices.size())};
        InOutAsset.Vertices.reserve(InOutAsset.Vertices.size() + Attributes.VertexCount);

        for (size_t Vertex{0}; Vertex < Attributes.VertexCount; ++Vertex)
        {
            InOutAsset.Vertices.push_back(MakeSkinnedVertex(Attributes, Vertex));
        }

        const PrimitiveAppendRequest Request{&InPrimitive, Attributes.VertexCount, BaseVertex};
        AppendPrimitiveIndices(Request, InOutAsset);
        return true;
    }

    /** 解析 glTF 文件并加载缓冲；失败时返回 nullptr 且不保留资源。 */
    [[nodiscard]] cgltf_data* ParseGltf(const char* InFilePath) noexcept
    {
        cgltf_options Options{};
        cgltf_data* Data{nullptr};

        const cgltf_result ParseResult{cgltf_parse_file(&Options, InFilePath, &Data)};
        if (ParseResult != cgltf_result_success)
        {
            std::fprintf(
                stderr, "GltfLoader: 解析 %s 失败（错误码 %d）。\n", InFilePath, static_cast<int32_t>(ParseResult));
            return nullptr;
        }

        const cgltf_result BufferResult{cgltf_load_buffers(&Options, Data, InFilePath)};
        if (BufferResult != cgltf_result_success)
        {
            std::fprintf(stderr, "GltfLoader: failed to load buffer (error %d).\n", static_cast<int32_t>(BufferResult));
            cgltf_free(Data);
            return nullptr;
        }

        return Data;
    }

    bool LoadMesh(const cgltf_data& InData, GltfAsset& InOutAsset) noexcept
    {
        const cgltf_node* MeshNode{nullptr};
        for (cgltf_size NodeIndex{0}; NodeIndex < InData.nodes_count; ++NodeIndex)
        {
            if (InData.nodes[NodeIndex].mesh != nullptr)
            {
                MeshNode = &InData.nodes[NodeIndex];
                InOutAsset.MeshNodeIndex = static_cast<int32_t>(NodeIndex);
                break;
            }
        }

        if ((MeshNode == nullptr) || (MeshNode->mesh == nullptr))
        {
            std::fprintf(stderr, "GltfLoader: no node with a mesh was found.\n");
            return false;
        }

        for (cgltf_size PrimitiveIndex{0}; PrimitiveIndex < MeshNode->mesh->primitives_count; ++PrimitiveIndex)
        {
            if (!AppendPrimitive(MeshNode->mesh->primitives[PrimitiveIndex], InOutAsset))
            {
                return false;
            }
        }

        return true;
    }

    /** 读取单个节点的 TRS：优先矩阵分解，否则用节点自带的分量。 */
    [[nodiscard]] NodeTrs ReadNodeTransform(const cgltf_node& InNode, size_t InNodeIndex) noexcept
    {
        NodeTrs Result{};

        if (InNode.has_matrix)
        {
            if (!Math::DecomposeTrs(LocalTransformOf(InNode), Result.Translation, Result.Rotation, Result.Scale))
            {
                std::fprintf(
                    stderr, "GltfLoader: matrix of node %zu cannot be decomposed; using default TRS.\n", InNodeIndex);
            }
            return Result;
        }

        if (InNode.has_translation)
        {
            Result.Translation = Math::Vec3{InNode.translation[0], InNode.translation[1], InNode.translation[2]};
        }
        if (InNode.has_rotation)
        {
            Result.Rotation =
                Math::FromXyzw(InNode.rotation[0], InNode.rotation[1], InNode.rotation[2], InNode.rotation[3]);
        }
        if (InNode.has_scale)
        {
            Result.Scale = Math::Vec3{InNode.scale[0], InNode.scale[1], InNode.scale[2]};
        }

        return Result;
    }

    void LoadNodeHierarchy(const cgltf_data& InData, GltfAsset& InOutAsset) noexcept
    {
        const size_t NodeCount{static_cast<size_t>(InData.nodes_count)};

        InOutAsset.NodeLocalTransforms.resize(NodeCount, Math::Identity());
        InOutAsset.NodeParents.assign(NodeCount, -1);
        InOutAsset.NodeNames.resize(NodeCount);
        InOutAsset.NodeTransforms.assign(NodeCount, NodeTrs{});

        for (size_t NodeIndex{0}; NodeIndex < NodeCount; ++NodeIndex)
        {
            const cgltf_node& Source{InData.nodes[NodeIndex]};
            InOutAsset.NodeNames[NodeIndex] = (Source.name != nullptr) ? Source.name : "";

            const NodeTrs Transform{ReadNodeTransform(Source, NodeIndex)};
            InOutAsset.NodeTransforms[NodeIndex] = Transform;
            InOutAsset.NodeLocalTransforms[NodeIndex] =
                Math::ComposeTrs(Transform.Translation, Transform.Rotation, Transform.Scale);

            for (cgltf_size ChildIndex{0}; ChildIndex < Source.children_count; ++ChildIndex)
            {
                const cgltf_node* Child{Source.children[ChildIndex]};
                InOutAsset.NodeParents[static_cast<size_t>(Child - InData.nodes)] = static_cast<int32_t>(NodeIndex);
            }
        }
    }

    bool LoadSkeleton(const cgltf_data& InData, const cgltf_node& InMeshNode, GltfAsset& InOutAsset) noexcept
    {
        const cgltf_skin* Skin{InMeshNode.skin};
        if (Skin == nullptr)
        {
            std::fprintf(stderr, "GltfLoader: mesh has no bound skeleton.\n");
            return false;
        }

        const size_t JointCount{static_cast<size_t>(Skin->joints_count)};
        InOutAsset.Skin.JointNodes.resize(JointCount, -1);
        InOutAsset.Skin.InverseBindMatrices.assign(JointCount, Math::Identity());

        for (size_t Joint{0}; Joint < JointCount; ++Joint)
        {
            InOutAsset.Skin.JointNodes[Joint] = static_cast<int32_t>(Skin->joints[Joint] - InData.nodes);

            if (Skin->inverse_bind_matrices == nullptr)
            {
                continue;
            }

            cgltf_float Values[16]{};
            if (cgltf_accessor_read_float(Skin->inverse_bind_matrices, static_cast<cgltf_size>(Joint), Values, 16) != 0)
            {
                InOutAsset.Skin.InverseBindMatrices[Joint] = ToMat4(Values);
            }
        }

        return true;
    }

    /** 把一条动画通道转成 AnimationChannel；不受支持的通道返回 false。 */
    [[nodiscard]] bool BuildAnimationChannel(const cgltf_data& InData,
                                             const cgltf_animation_channel& InSource,
                                             AnimationChannel& OutChannel) noexcept
    {
        if ((InSource.target_node == nullptr) || (InSource.sampler == nullptr))
        {
            return false;
        }

        switch (InSource.target_path)
        {
            case cgltf_animation_path_type_translation:
                OutChannel.Path = AnimationPath::Translation;
                OutChannel.ComponentCount = 3;
                break;
            case cgltf_animation_path_type_rotation:
                OutChannel.Path = AnimationPath::Rotation;
                OutChannel.ComponentCount = 4;
                break;
            case cgltf_animation_path_type_scale:
                OutChannel.Path = AnimationPath::Scale;
                OutChannel.ComponentCount = 3;
                break;
            default:
                return false;
        }

        OutChannel.TargetNode = static_cast<int32_t>(InSource.target_node - InData.nodes);

        // 采样器插值方式必须显式检查：播放端一律按线性（平移/缩放 lerp、旋转 slerp）取值，
        // 对 STEP / CUBICSPLINE 通道照做等于把阶跃动画播成滑顺过渡、把三次样条播成折线，
        // 而且是**静默**的。这里只接受 LINEAR，其余通道跳过并报出来。
        if (InSource.sampler->interpolation != cgltf_interpolation_type_linear)
        {
            static bool ReportedNonLinear{false};
            if (!ReportedNonLinear)
            {
                ReportedNonLinear = true;
                std::fprintf(stderr,
                             "GltfLoader: 跳过非 LINEAR 插值的动画通道（当前只实现了 LINEAR；"
                             "STEP/CUBICSPLINE 会被错误采样，而不是按定义播放）。\n");
            }
            return false;
        }

        return ReadAccessorFloats(InSource.sampler->input, 1, OutChannel.Times) &&
               ReadAccessorFloats(InSource.sampler->output, OutChannel.ComponentCount, OutChannel.Values);
    }

    void LoadAnimations(const cgltf_data& InData, GltfAsset& InOutAsset) noexcept
    {
        InOutAsset.Animations.reserve(static_cast<size_t>(InData.animations_count));

        for (cgltf_size AnimationIndex{0}; AnimationIndex < InData.animations_count; ++AnimationIndex)
        {
            const cgltf_animation& Source{InData.animations[AnimationIndex]};

            AnimationClip Clip{};
            Clip.Name = (Source.name != nullptr) ? Source.name : "";
            Clip.Channels.reserve(static_cast<size_t>(Source.channels_count));

            for (cgltf_size ChannelIndex{0}; ChannelIndex < Source.channels_count; ++ChannelIndex)
            {
                AnimationChannel Channel{};
                if (!BuildAnimationChannel(InData, Source.channels[ChannelIndex], Channel))
                {
                    continue;
                }

                if (!Channel.Times.empty())
                {
                    Clip.Duration = Channel.Times.back() > Clip.Duration ? Channel.Times.back() : Clip.Duration;
                }

                Clip.Channels.push_back(Channel);
            }

            InOutAsset.Animations.push_back(Clip);
        }
    }

    void ComputeBounds(GltfAsset& InOutAsset) noexcept
    {
        if (InOutAsset.Vertices.empty())
        {
            return;
        }

        InOutAsset.BoundsMin = InOutAsset.Vertices[0].Position;
        InOutAsset.BoundsMax = InOutAsset.Vertices[0].Position;

        for (const SkinnedVertex& Vertex : InOutAsset.Vertices)
        {
            InOutAsset.BoundsMin = glm::min(InOutAsset.BoundsMin, Vertex.Position);
            InOutAsset.BoundsMax = glm::max(InOutAsset.BoundsMax, Vertex.Position);
        }
    }

    void PrintAssetSummary(const GltfAsset& InAsset)
    {
        std::printf("GltfLoader: %zu vertices / %zu indices / %zu nodes / %zu joints / %zu animations\n",
                    InAsset.Vertices.size(),
                    InAsset.Indices.size(),
                    InAsset.NodeLocalTransforms.size(),
                    InAsset.Skin.JointNodes.size(),
                    InAsset.Animations.size());
        std::printf("GltfLoader: bounds min=(%.3f, %.3f, %.3f) max=(%.3f, %.3f, %.3f)\n",
                    static_cast<double>(InAsset.BoundsMin.x),
                    static_cast<double>(InAsset.BoundsMin.y),
                    static_cast<double>(InAsset.BoundsMin.z),
                    static_cast<double>(InAsset.BoundsMax.x),
                    static_cast<double>(InAsset.BoundsMax.y),
                    static_cast<double>(InAsset.BoundsMax.z));
    }

    /** 只装节点层级与动画；网格 / 蒙皮 / 包围盒留给需要渲染的完整加载。 */
    void LoadNodeHierarchyAndAnimations(const cgltf_data& InData, GltfAsset& OutAsset) noexcept
    {
        LoadNodeHierarchy(InData, OutAsset);
        LoadAnimations(InData, OutAsset);
    }

    [[nodiscard]] bool BuildAssetFromData(const cgltf_data& InData, GltfAsset& OutAsset) noexcept
    {
        if (!LoadMesh(InData, OutAsset))
        {
            return false;
        }

        LoadNodeHierarchy(InData, OutAsset);

        if (!LoadSkeleton(InData, InData.nodes[static_cast<size_t>(OutAsset.MeshNodeIndex)], OutAsset))
        {
            return false;
        }

        LoadAnimations(InData, OutAsset);
        ComputeBounds(OutAsset);
        PrintAssetSummary(OutAsset);
        return true;
    }
}  // namespace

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

    bool LoadGltf(const char* InFilePath, GltfAsset& OutAsset) noexcept
    {
        if (InFilePath == nullptr)
        {
            return false;
        }

        cgltf_data* Data{ParseGltf(InFilePath)};
        if (Data == nullptr)
        {
            return false;
        }

        OutAsset = GltfAsset{};
        const bool Loaded{BuildAssetFromData(*Data, OutAsset)};

        cgltf_free(Data);
        return Loaded;
    }

    bool LoadGltfAnimations(const char* InFilePath, GltfAsset& OutAsset) noexcept
    {
        if (InFilePath == nullptr)
        {
            return false;
        }

        cgltf_data* Data{ParseGltf(InFilePath)};
        if (Data == nullptr)
        {
            return false;
        }

        OutAsset = GltfAsset{};
        LoadNodeHierarchyAndAnimations(*Data, OutAsset);
        const bool Loaded{!OutAsset.NodeNames.empty() && !OutAsset.Animations.empty()};
        if (Loaded)
        {
            std::printf("GltfLoader: animation asset %zu nodes / %zu animations (mesh not loaded)\n",
                        OutAsset.NodeNames.size(),
                        OutAsset.Animations.size());
        }

        cgltf_free(Data);
        return Loaded;
    }

    bool LoadAnimationSupplement(const char* InFilePath, GltfAsset& InOutAsset) noexcept
    {
        if ((InFilePath == nullptr) || InOutAsset.NodeNames.empty())
        {
            return false;
        }

        cgltf_data* Data{ParseGltf(InFilePath)};
        if (Data == nullptr)
        {
            return false;
        }

        GltfAsset supplement{};
        LoadNodeHierarchyAndAnimations(*Data, supplement);

        std::vector<std::string> sourceNames{std::move(supplement.NodeNames)};
        std::uint32_t mergedCount{0U};
        for (AnimationClip& sourceClip : supplement.Animations)
        {
            AnimationClip clip{};
            clip.Name = sourceClip.Name;
            clip.Duration = sourceClip.Duration;
            clip.Channels.reserve(sourceClip.Channels.size());
            for (const AnimationChannel& sourceChannel : sourceClip.Channels)
            {
                if ((sourceChannel.TargetNode < 0) ||
                    (static_cast<std::size_t>(sourceChannel.TargetNode) >= sourceNames.size()))
                {
                    continue;
                }
                const std::string& nodeName{sourceNames[static_cast<std::size_t>(sourceChannel.TargetNode)]};
                const int32_t target{InOutAsset.FindNode(nodeName.c_str())};
                if (target < 0)
                {
                    continue;
                }
                AnimationChannel channel{sourceChannel};
                channel.TargetNode = target;
                clip.Channels.push_back(std::move(channel));
            }
            if (clip.Channels.empty())
            {
                continue;
            }

            const int32_t existing{InOutAsset.FindAnimation(clip.Name.c_str())};
            if (existing >= 0)
            {
                InOutAsset.Animations[static_cast<std::size_t>(existing)] = std::move(clip);
            }
            else
            {
                InOutAsset.Animations.push_back(std::move(clip));
            }
            ++mergedCount;
        }

        cgltf_free(Data);
        if (mergedCount == 0U)
        {
            std::fprintf(stderr, "GltfLoader: supplement asset has no animations to merge: %s\n", InFilePath);
            return false;
        }
        std::printf("GltfLoader: merged %u supplement animations: %s\n", mergedCount, InFilePath);
        return true;
    }
}  // namespace Cbl::Demo::Asset
