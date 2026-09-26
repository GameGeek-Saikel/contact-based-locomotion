// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GltfLoader.cpp
 * @brief cgltf 到 GltfAsset 的转换实现。
 */

#include <Asset/GltfLoader.h>

#include <cstring>
#include <cstdio>

// cgltf 是第三方单头库：整体屏蔽其告警，避免污染本项目的 /W4 /WX 警告门禁。
#if defined(_MSC_VER)
#pragma warning(push, 0)
#endif
#define CGLTF_IMPLEMENTATION
#include <cgltf.h>
#if defined(_MSC_VER)
#pragma warning(pop)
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
        /** 读取访问器为浮点数组；失败返回 false。 */
        bool ReadAccessorFloats(const cgltf_accessor* InAccessor,
                                int32_t InComponentCount,
                                std::vector<float>& OutValues)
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
                if (cgltf_accessor_read_float(
                        InAccessor, static_cast<cgltf_size>(Element), Components, ComponentCount) == 0)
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

        /** 取节点局部变换（含 TRS 组合）。 */
        Math::Mat4 LocalTransformOf(const cgltf_node& InNode) noexcept
        {
            cgltf_float Values[16]{};
            cgltf_node_transform_local(&InNode, Values);
            return ToMat4(Values);
        }

        /** 把材质基色写入顶点色；无材质时用中性灰。 */
        Math::Vec3 BaseColorOf(const cgltf_material* InMaterial) noexcept
        {
            if ((InMaterial == nullptr) || !InMaterial->has_pbr_metallic_roughness)
            {
                return Math::Vec3{0.72F, 0.72F, 0.74F};
            }

            const cgltf_pbr_metallic_roughness& Pbr{InMaterial->pbr_metallic_roughness};
            return Math::Vec3{Pbr.base_color_factor[0], Pbr.base_color_factor[1], Pbr.base_color_factor[2]};
        }

        /**
 * 把单个图元展开进顶点与索引数组。
 * 一个图元读取出的全部属性数据。
 */
        struct PrimitiveAttributes
        {
            std::vector<float> Positions;
            std::vector<float> Normals;
            std::vector<float> JointIndices;
            std::vector<float> JointWeights;
            Math::Vec3 Color{1.0F, 1.0F, 1.0F};
            size_t VertexCount{0};
        };

        /** 可选的图元属性种类。 */
        enum class EPrimitiveAttribute : uint8_t
        {
            Normals = 0,
            JointIndices = 1,
            JointWeights = 2,
        };

        /** 读取一个可选属性；该属性不存在时返回 true 且不改动输出。 */
        [[nodiscard]] bool ReadOptionalAttribute(const cgltf_primitive& InPrimitive,
                                                 EPrimitiveAttribute InAttribute,
                                                 PrimitiveAttributes& OutAttributes)
        {
            cgltf_attribute_type Type{cgltf_attribute_type_normal};
            int32_t ComponentCount{3};
            std::vector<float>* Target{&OutAttributes.Normals};

            switch (InAttribute)
            {
                case EPrimitiveAttribute::Normals:
                    break;

                case EPrimitiveAttribute::JointIndices:
                    Type = cgltf_attribute_type_joints;
                    ComponentCount = 4;
                    Target = &OutAttributes.JointIndices;
                    break;

                case EPrimitiveAttribute::JointWeights:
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
        [[nodiscard]] bool ReadPrimitiveAttributes(const cgltf_primitive& InPrimitive,
                                                   PrimitiveAttributes& OutAttributes)
        {
            const cgltf_accessor* PositionAccessor{cgltf_find_accessor(&InPrimitive, cgltf_attribute_type_position, 0)};
            if (PositionAccessor == nullptr)
            {
                std::fprintf(stderr, "GltfLoader: 图元缺少 POSITION 属性。\n");
                return false;
            }

            if (!ReadAccessorFloats(PositionAccessor, 3, OutAttributes.Positions))
            {
                std::fprintf(stderr, "GltfLoader: 读取 POSITION 失败。\n");
                return false;
            }

            OutAttributes.VertexCount = static_cast<size_t>(PositionAccessor->count);
            OutAttributes.Color = BaseColorOf(InPrimitive.material);

            return ReadOptionalAttribute(InPrimitive, EPrimitiveAttribute::Normals, OutAttributes) &&
                   ReadOptionalAttribute(InPrimitive, EPrimitiveAttribute::JointIndices, OutAttributes) &&
                   ReadOptionalAttribute(InPrimitive, EPrimitiveAttribute::JointWeights, OutAttributes);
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

        /** 由属性数据组装单个蒙皮顶点。 */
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

        /** 一次图元索引写入所需的参数。 */
        struct PrimitiveAppendRequest
        {
            const cgltf_primitive* Primitive{nullptr};
            size_t VertexCount{0};
            uint32_t BaseVertex{0};
        };

        /** 写入图元索引；没有索引缓冲时按顶点顺序生成。 */
        void AppendPrimitiveIndices(const PrimitiveAppendRequest& InRequest, GltfAsset& InOutAsset)
        {
            const bool bHasIndices{InRequest.Primitive->indices != nullptr};
            const size_t IndexCount{bHasIndices ? static_cast<size_t>(InRequest.Primitive->indices->count)
                                                : InRequest.VertexCount};

            InOutAsset.Indices.reserve(InOutAsset.Indices.size() + IndexCount);
            for (size_t Index{0}; Index < IndexCount; ++Index)
            {
                const uint32_t LocalIndex{bHasIndices
                                              ? static_cast<uint32_t>(cgltf_accessor_read_index(
                                                    InRequest.Primitive->indices, static_cast<cgltf_size>(Index)))
                                              : static_cast<uint32_t>(Index)};

                InOutAsset.Indices.push_back(InRequest.BaseVertex + LocalIndex);
            }
        }

        /** 把一个已经确认是三角图元的图元展开进资产。 */
        bool AppendPrimitive(const cgltf_primitive& InPrimitive, GltfAsset& InOutAsset)
        {
            if (InPrimitive.type != cgltf_primitive_type_triangles)
            {
                std::fprintf(stderr, "GltfLoader: 跳过非三角图元。\n");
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

        /** 依据关节与父节点表计算节点全局变换。 */
        Math::Mat4 GlobalTransformOf(int32_t InNode,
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

    namespace
    {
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
                std::fprintf(stderr, "GltfLoader: 加载缓冲失败（错误码 %d）。\n", static_cast<int32_t>(BufferResult));
                cgltf_free(Data);
                return nullptr;
            }

            return Data;
        }

        /** 找到带网格的节点并把它的全部图元展开进资产。 */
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
                std::fprintf(stderr, "GltfLoader: 找不到带网格的节点。\n");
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
                    std::fprintf(stderr, "GltfLoader: 节点 %zu 的矩阵无法分解，改用默认 TRS。\n", InNodeIndex);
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

        /** 读取节点名、父子关系与绑定姿势 TRS。 */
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

        /** 读取骨架的关节列表与逆绑定矩阵。 */
        bool LoadSkeleton(const cgltf_data& InData, const cgltf_node& InMeshNode, GltfAsset& InOutAsset) noexcept
        {
            const cgltf_skin* Skin{InMeshNode.skin};
            if (Skin == nullptr)
            {
                std::fprintf(stderr, "GltfLoader: 网格没有绑定骨架。\n");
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
                if (cgltf_accessor_read_float(
                        Skin->inverse_bind_matrices, static_cast<cgltf_size>(Joint), Values, 16) != 0)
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
                    OutChannel.Path = EAnimationPath::Translation;
                    OutChannel.ComponentCount = 3;
                    break;
                case cgltf_animation_path_type_rotation:
                    OutChannel.Path = EAnimationPath::Rotation;
                    OutChannel.ComponentCount = 4;
                    break;
                case cgltf_animation_path_type_scale:
                    OutChannel.Path = EAnimationPath::Scale;
                    OutChannel.ComponentCount = 3;
                    break;
                default:
                    return false;
            }

            OutChannel.TargetNode = static_cast<int32_t>(InSource.target_node - InData.nodes);

            return ReadAccessorFloats(InSource.sampler->input, 1, OutChannel.Times) &&
                   ReadAccessorFloats(InSource.sampler->output, OutChannel.ComponentCount, OutChannel.Values);
        }

        /** 读取全部动画。 */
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

        /** 计算顶点位置的轴对齐包围盒。 */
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

        /** 打印资产摘要。 */
        void PrintAssetSummary(const GltfAsset& InAsset)
        {
            std::printf("GltfLoader: %zu 顶点 / %zu 索引 / %zu 节点 / %zu 关节 / %zu 动画\n",
                        InAsset.Vertices.size(),
                        InAsset.Indices.size(),
                        InAsset.NodeLocalTransforms.size(),
                        InAsset.Skin.JointNodes.size(),
                        InAsset.Animations.size());
            std::printf("GltfLoader: 包围盒 min=(%.3f, %.3f, %.3f) max=(%.3f, %.3f, %.3f)\n",
                        static_cast<double>(InAsset.BoundsMin.x),
                        static_cast<double>(InAsset.BoundsMin.y),
                        static_cast<double>(InAsset.BoundsMin.z),
                        static_cast<double>(InAsset.BoundsMax.x),
                        static_cast<double>(InAsset.BoundsMax.y),
                        static_cast<double>(InAsset.BoundsMax.z));
        }

        /** 把已解析的 glTF 数据转成资产。 */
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
        const bool bLoaded{BuildAssetFromData(*Data, OutAsset)};

        cgltf_free(Data);
        return bLoaded;
    }
}  // namespace Cbl::Demo::Asset
