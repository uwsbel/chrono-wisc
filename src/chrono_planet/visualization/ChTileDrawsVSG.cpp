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

#include <algorithm>

#include "chrono_vsg/utils/ChDataUtilsVSG.h"
#include "chrono_vsg/utils/ChShaderUtilsVSG.h"
#include "chrono_vsg/utils/ChShapeBuilderVSG.h"

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/visualization/ChTileDrawsVSG.h"
#include "chrono_planet/visualization/ChTileNormalsVSG.h"

namespace chrono {
namespace planet {

namespace {

// Frames that may be on their way through the GPU, and one more.
constexpr size_t kFramesInFlight = 4;

vsg::vec4 Vec4(double x, double y, double z, double w) {
    return vsg::vec4(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), static_cast<float>(w));
}

// A detail as surface_detail.glsl reads it.
vsg::ref_ptr<vsg::vec4Array> DetailData(const ChGroundDetail& d, bool over_image) {
    return vsg::vec4Array::create({Vec4(d.relief_wavelength, d.relief_octaves, d.relief_slope, d.relief_shade),  //
                                   Vec4(d.tone_wavelength, d.tone_octaves, d.tone_variation, 0),
                                   vsg::vec4CHLinear(d.patch_color, over_image ? 0.0f : static_cast<float>(d.patch_strength)),
                                   Vec4(d.clod_size, d.clod_density > 0 ? d.clod_sizes : 0, d.clod_density, 0),  //
                                   Vec4(d.pit_size, d.pit_density > 0 ? d.pit_sizes : 0, d.pit_density, 0)});
}

}  // namespace

ChTileDrawsVSG::ChTileDrawsVSG(vsg3d::ChVisualSystemVSG* vsys, vsg::ref_ptr<vsg::Switch> scene, const ChGroundDetail& detail)
    : m_vsys(vsys),
      m_scene(std::move(scene)),
      m_detail(detail),
      m_morph(vsg::vec4Array::create(1 + vsg3d::kMaxMorphRanges + vsg3d::kMaxMorphEases)),
      m_normal_sampler(vsg::Sampler::create()),
      m_removed(1) {
    m_morph->properties.dataVariance = vsg::DYNAMIC_DATA;
    m_normal_sampler->addressModeU = m_normal_sampler->addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    m_normal_sampler->maxLod = VK_LOD_CLAMP_NONE;
    m_normal_sampler->anisotropyEnable = VK_TRUE;  // the ground is mostly seen at a low angle
    m_normal_sampler->maxAnisotropy = 16.0f;
}

void ChTileDrawsVSG::StartEase(unsigned int group, double duration) {
    m_latest_group = group;
    if (duration > 0)
        m_eases.push_back({group, std::chrono::steady_clock::now(), duration});
}

void ChTileDrawsVSG::BeginFrame(const ChVector3d& camera, const std::vector<ChMorphRange>& ranges) {
    m_morph->set(0, Vec4(camera.x(), camera.y(), camera.z(), m_latest_group));
    for (size_t level = 0; level < ranges.size(); ++level)
        m_morph->set(1 + level, Vec4(ranges[level].start, ranges[level].end, 0, 0));

    // How far each of the groups that came last is still held in its parents' shapes. One that is not among them is done
    const size_t first_ease = 1 + vsg3d::kMaxMorphRanges;
    const auto now = std::chrono::steady_clock::now();
    auto progress = [now](const Ease& ease) { return std::chrono::duration<double>(now - ease.start).count() / ease.duration; };
    m_eases.erase(std::remove_if(m_eases.begin(), m_eases.end(), [&](const Ease& ease) { return progress(ease) >= 1; }), m_eases.end());
    for (int k = 0; k < vsg3d::kMaxMorphEases; ++k)
        m_morph->set(first_ease + k, Vec4(0, 0, 0, 0));
    for (const Ease& ease : m_eases)
        if (m_latest_group - ease.group < static_cast<unsigned int>(vsg3d::kMaxMorphEases))
            m_morph->set(first_ease + m_latest_group - ease.group, Vec4(1 - util::smoothstep01(progress(ease)), 0, 0, 0));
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
        m_scene->addChild(m_cast_shadows ? vsg::MASK_ALL : vsg3d::kCastsNoShadowMask, state.group);
    }
    return state;
}

ChTileDrawsVSG::Geometry ChTileDrawsVSG::MakeGeometry(const ChTileMesh& tile,
                                                      const ChTilePlacement& placement,
                                                      const ChTileLook& look,
                                                      const std::vector<Flattening>& flattening,
                                                      vsg::ref_ptr<vsg::uintArray2D> normal_map,
                                                      vsg::ref_ptr<vsg::ushortArray2D> brightness_map,
                                                      unsigned int ease_group) {
    const size_t n = tile.vertices.size();
    const int range = std::min(tile.level, vsg3d::kMaxMorphRanges - 1);
    // Any change of a couple of millimeters has its own shape, which the normal map does not show
    auto disturbed = [](float change) { return std::min(1.0, std::abs(change) / 0.002); };

    auto positions = vsg::vec3Array::create(n), normals = vsg::vec3Array::create(n);
    auto parent_positions = vsg::vec4Array::create(n), parent_normals = vsg::vec4Array::create(n), colors = vsg::vec4Array::create(n), normal_coords = vsg::vec4Array::create(n);
    auto texcoords = vsg::vec2Array::create(n), flat = vsg::vec2Array::create(n);
    vsg::dbox box;
    for (size_t k = 0; k < n; ++k) {
        const ChTileVertex& vertex = tile.vertices[k];
        const auto own = placement.Place(tile, vertex), parent = placement.Place(tile, vertex, 0);
        box.add(vsg::dvec3CH(own.position));
        box.add(vsg::dvec3CH(parent.position));
        positions->set(k, vsg::vec3CH(own.position));
        normals->set(k, vsg::vec3CH(own.normal));
        parent_positions->set(k, vsg::vec4(vsg::vec3CH(parent.position), static_cast<float>(range)));
        parent_normals->set(k, vsg::vec4(vsg::vec3CH(parent.normal), static_cast<float>(ease_group)));
        // Chrono's texture coordinates run up the image, VSG's down it
        texcoords->set(k, look.uvs.empty() ? vsg::vec2(0.0f, 1.0f) : vsg::vec2(static_cast<float>(look.uvs[k].x()), static_cast<float>(1.0 - look.uvs[k].y())));
        colors->set(k, look.colors.empty() ? vsg::vec4(1.0f, 1.0f, 1.0f, 1.0f) : vsg::vec4CH(look.colors[k]));
        flat->set(k, flattening.empty() ? vsg::vec2(0.0f, 0.0f) : vsg::vec2(static_cast<float>(flattening[k].x()), static_cast<float>(flattening[k].y())));
        const ChTileMesh::Change change = tile.changes.empty() ? ChTileMesh::Change{0, 0} : tile.changes[k];
        normal_coords->set(k, Vec4(ChTileNormalsVSG::GetMapCoord(vertex.uv[0]), ChTileNormalsVSG::GetMapCoord(vertex.uv[1]), disturbed(change.own), disturbed(change.parent)));
    }
    const auto& triangles = ChTileMesh::GetIndices(tile.level);
    auto indices = vsg::uintArray::create(triangles.size());
    std::copy(triangles.begin(), triangles.end(), indices->begin());

    auto draw = vsg::VertexIndexDraw::create();
    draw->assignArrays(vsg::DataList{positions, normals, texcoords, colors, parent_positions, parent_normals, flat, normal_coords});
    draw->assignIndices(indices);
    draw->indexCount = static_cast<uint32_t>(indices->size());
    draw->instanceCount = 1;
    return {look.material, draw, normal_map, brightness_map, vsg::dsphere((box.min + box.max) * 0.5, vsg::length(box.max - box.min) * 0.5)};
}

std::vector<ChTileDrawsVSG::Draw> ChTileDrawsVSG::Upload(const std::vector<Geometry>& tiles) {
    std::vector<Draw> draws;
    auto nodes = vsg::Group::create();
    for (const Geometry& geometry : tiles) {
        const MaterialState& state = StateFor(geometry.material);
        auto normals = vsg::DescriptorImage::create(m_normal_sampler, geometry.normal_map, 0, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER);
        auto brightness = vsg::DescriptorImage::create(m_normal_sampler, geometry.brightness_map, 1, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER);
        auto descriptors = vsg::DescriptorSet::create(state.layout->setLayouts[vsg3d::kTileDescriptorSet], vsg::Descriptors{normals, brightness});
        auto tile = vsg::StateGroup::create();
        tile->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, state.layout, vsg3d::kTileDescriptorSet, descriptors));
        tile->addChild(geometry.draw);
        draws.push_back({state.group, vsg::CullNode::create(geometry.bound, tile)});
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

void ChTileDrawsVSG::Reset(bool wireframe, bool cast_shadows) {
    for (const auto& child : m_scene->children)
        m_removed.back().push_back(child.node);
    m_scene->children.clear();
    m_states.clear();
    m_wireframe = wireframe;
    m_cast_shadows = cast_shadows;
}

}  // namespace planet
}  // namespace chrono
