// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: bgwitt
// =============================================================================

#include "chrono_planet/visualization/ChTileDrawsVSG.h"

#include <algorithm>
#include <stdexcept>

#include "chrono_vsg/utils/ChDataUtilsVSG.h"
#include "chrono_vsg/utils/ChShaderUtilsVSG.h"
#include "chrono_vsg/utils/ChShapeBuilderVSG.h"

namespace chrono {
namespace planet {

namespace {

// The morph range of a level; levels past the last share it.
int MorphRangeOf(int level) {
    return std::min(level, vsg3d::kMaxMorphRanges - 1);
}

// A detail as surface_detail.glsl reads it.
vsg::ref_ptr<vsg::vec4Array> DetailData(const ChGroundDetail& d, bool over_image) {
    auto data = vsg::vec4Array::create(3);
    data->set(0, vsg::vec4(static_cast<float>(d.relief_wavelength), static_cast<float>(d.relief_octaves), static_cast<float>(d.relief_slope), static_cast<float>(d.relief_shade)));
    data->set(1, vsg::vec4(static_cast<float>(d.tone_wavelength), static_cast<float>(d.tone_octaves), static_cast<float>(d.tone_variation), 0.0f));
    data->set(2, vsg::vec4CHLinear(d.patch_color, over_image ? 0.0f : static_cast<float>(d.patch_strength)));
    return data;
}

// Frames that may be on their way through the GPU, and one more.
constexpr size_t kFramesInFlight = 4;

// A sphere around a tile in both its shapes.
vsg::dsphere BoundOf(const ChTriangleMeshConnected& mesh, const ChTriangleMeshConnected& parent_shape) {
    vsg::dbox box;
    for (const auto* shape : {&mesh, &parent_shape})
        for (const ChVector3d& v : shape->GetCoordsVertices())
            box.add(v.x(), v.y(), v.z());
    return vsg::dsphere((box.min + box.max) * 0.5, vsg::length(box.max - box.min) * 0.5);
}

}  // namespace

ChTileDrawsVSG::ChTileDrawsVSG(vsg3d::ChVisualSystemVSG* vsys, vsg::ref_ptr<vsg::Switch> scene)
    : m_vsys(vsys), m_scene(std::move(scene)), m_morph(vsg::vec4Array::create(1 + vsg3d::kMaxMorphRanges)) {
    if (!m_vsys || !m_scene)
        throw std::invalid_argument("ChTileDrawsVSG: null visual system or scene");
    m_morph->properties.dataVariance = vsg::DYNAMIC_DATA;
    m_normal_sampler = vsg::Sampler::create();
    m_normal_sampler->addressModeU = m_normal_sampler->addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    m_normal_sampler->maxLod = VK_LOD_CLAMP_NONE;
    m_normal_sampler->anisotropyEnable = VK_TRUE;  // the ground is mostly seen at a low angle
    m_normal_sampler->maxAnisotropy = 8.0f;
    m_removed.emplace_back();
}

void ChTileDrawsVSG::BeginFrame(const ChVector3d& camera, const std::vector<ChMorphRange>& ranges) {
    m_morph->set(0, vsg::vec4(static_cast<float>(camera.x()), static_cast<float>(camera.y()), static_cast<float>(camera.z()), 0.0f));
    for (size_t level = 0; level < std::min<size_t>(ranges.size(), vsg3d::kMaxMorphRanges); ++level)
        m_morph->set(1 + level, vsg::vec4(static_cast<float>(ranges[level].start), static_cast<float>(ranges[level].end), 0.0f, 0.0f));
    m_morph->dirty();

    m_removed.emplace_back();
    if (m_removed.size() > kFramesInFlight)
        m_removed.pop_front();
}

const ChTileDrawsVSG::MaterialState& ChTileDrawsVSG::StateFor(const std::shared_ptr<ChVisualMaterial>& material) {
    auto& state = m_states[material];
    if (!state.group) {
        state.group = m_vsys->GetVSGShapeBuilder()->CreatePbrState(material, true, m_wireframe, 1.0f, {m_morph, DetailData(m_detail, !material->GetKdTexture().empty()), true});
        for (const auto& command : state.group->stateCommands)
            if (const auto bind = command.cast<vsg::BindGraphicsPipeline>())
                state.layout = bind->pipeline->layout;
        m_vsys->CompileNode(state.group);
        m_scene->addChild(GetMask(), state.group);
    }
    return state;
}

vsg::Mask ChTileDrawsVSG::GetMask() const {
    return !m_visible ? vsg::MASK_OFF : m_cast_shadows ? vsg::MASK_ALL : vsg3d::kCastsNoShadowMask;
}

void ChTileDrawsVSG::SetVisible(bool val) {
    m_visible = val;
    for (auto& child : m_scene->children)
        child.mask = GetMask();
}

void ChTileDrawsVSG::SetCastShadows(bool val) {
    m_cast_shadows = val;
    for (auto& child : m_scene->children)
        child.mask = GetMask();
}

ChTileDrawsVSG::Geometry ChTileDrawsVSG::MakeGeometry(const ChTriangleMeshConnected& mesh,
                                                      const ChTriangleMeshConnected& parent_shape,
                                                      const std::vector<Ground>& ground,
                                                      const vsg::ref_ptr<vsg::uintArray2D>& normal_map,
                                                      int level) {
    const auto& vertices = mesh.GetCoordsVertices();
    const auto& normals = mesh.GetCoordsNormals();
    const auto& uvs = mesh.GetCoordsUV();
    const auto& vertex_colors = mesh.GetCoordsColors();
    const auto& parent_vertices = parent_shape.GetCoordsVertices();
    const auto& parent_normals = parent_shape.GetCoordsNormals();
    const size_t n = vertices.size();
    if (normals.size() != n || parent_vertices.size() != n || parent_normals.size() != n)
        throw std::invalid_argument("ChTileDrawsVSG: a tile needs a normal per vertex, and as many vertices in its parent's shape");
    if (ground.size() != n)
        throw std::invalid_argument("ChTileDrawsVSG: a tile needs an entry of ground per vertex");

    const bool textured = uvs.size() == n, colored = vertex_colors.size() == n;
    const float range = static_cast<float>(MorphRangeOf(level));
    auto positions = vsg::vec3Array::create(n);
    auto vertex_normals = vsg::vec3Array::create(n);
    auto texcoords = vsg::vec2Array::create(n);
    auto colors = vsg::vec4Array::create(n);
    auto far_positions = vsg::vec4Array::create(n);
    auto far_normals = vsg::vec3Array::create(n);
    auto detail_flattening = vsg::vec2Array::create(n);
    auto normal_coords = vsg::vec4Array::create(n);
    for (size_t k = 0; k < n; ++k) {
        positions->set(k, vsg::vec3CH(vertices[k]));
        vertex_normals->set(k, vsg::vec3CH(normals[k]));
        // Chrono's texture coordinates run up the image, VSG's down it
        texcoords->set(k, textured ? vsg::vec2(static_cast<float>(uvs[k].x()), static_cast<float>(1.0 - uvs[k].y())) : vsg::vec2(0.0f, 1.0f));
        colors->set(k, colored ? vsg::vec4CH(vertex_colors[k]) : vsg::vec4(1.0f, 1.0f, 1.0f, 1.0f));
        far_positions->set(k, vsg::vec4(vsg::vec3CH(parent_vertices[k]), range));
        far_normals->set(k, vsg::vec3CH(parent_normals[k]));
        const Ground& g = ground[k];
        detail_flattening->set(k, vsg::vec2(static_cast<float>(g.flattening.x()), static_cast<float>(g.flattening.y())));
        normal_coords->set(k, vsg::vec4(static_cast<float>(g.place.x()), static_cast<float>(g.place.y()),  //
                                        static_cast<float>(g.disturbed.x()), static_cast<float>(g.disturbed.y())));
    }

    const auto& faces = mesh.GetIndicesVertices();
    auto indices = vsg::uintArray::create(3 * faces.size());
    for (size_t f = 0; f < faces.size(); ++f)
        for (int c = 0; c < 3; ++c)
            indices->set(3 * f + c, static_cast<unsigned int>(faces[f][c]));

    auto draw = vsg::VertexIndexDraw::create();
    draw->assignArrays(vsg::DataList{positions, vertex_normals, texcoords, colors, far_positions, far_normals, detail_flattening, normal_coords});
    draw->assignIndices(indices);
    draw->indexCount = static_cast<uint32_t>(indices->size());
    draw->instanceCount = 1;
    return {draw, normal_map, BoundOf(mesh, parent_shape)};
}

std::vector<ChTileDrawsVSG::Draw> ChTileDrawsVSG::Upload(const std::vector<Request>& tiles) {
    std::vector<Draw> draws;
    auto nodes = vsg::Group::create();
    for (const Request& request : tiles) {
        const MaterialState& state = StateFor(request.material);
        auto texture = vsg::DescriptorImage::create(m_normal_sampler, request.geometry.normal_map, 0, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER);
        auto descriptors = vsg::DescriptorSet::create(state.layout->setLayouts[vsg3d::kTileDescriptorSet], vsg::Descriptors{texture});
        auto tile = vsg::StateGroup::create();
        tile->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, state.layout, vsg3d::kTileDescriptorSet, descriptors));
        tile->addChild(request.geometry.draw);
        draws.push_back({state.group, vsg::CullNode::create(request.geometry.bound, tile)});
        nodes->addChild(draws.back().node);
    }
    if (!draws.empty())
        m_vsys->CompileNode(nodes);
    return draws;
}

void ChTileDrawsVSG::Remove(const Draw& draw) {
    auto& children = draw.state->children;
    children.erase(std::remove(children.begin(), children.end(), draw.node), children.end());
    m_removed.back().push_back(draw.node);
}

void ChTileDrawsVSG::Clear() {
    for (const auto& child : m_scene->children)
        m_removed.back().push_back(child.node);
    m_scene->children.clear();
    m_states.clear();
}

}  // namespace planet
}  // namespace chrono
