// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2022 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Rainer Gericke
// =============================================================================

#ifndef CH_SHADER_UTILS_H
#define CH_SHADER_UTILS_H

#include <vsg/all.h>
#include <vsgXchange/all.h>

#include "chrono/assets/ChVisualModel.h"

namespace chrono {
namespace vsg3d {

vsg::ref_ptr<vsg::ShaderSet> createLineShaderSet(vsg::ref_ptr<const vsg::Options> options, bool skipZbuffer = false);
vsg::ref_ptr<vsg::ShaderSet> createPbrShaderSet(vsg::ref_ptr<const vsg::Options> options, std::shared_ptr<ChVisualMaterial> material);

vsg::ref_ptr<vsg::StateGroup> createLineStateGroup(vsg::ref_ptr<const vsg::Options> options, VkPrimitiveTopology topology, float line_width, bool skipZbuffer = false);
/// Number of distance ranges a distance morph can hold (ranges[] in chronoPbrShader.vert).
constexpr int kMaxMorphRanges = 32;

/// Set number of the descriptor each mesh brings with ChGroundShadingVSG::tile_normal_maps: its normal map, at binding 0.
constexpr int kTileDescriptorSet = 2;

/// What meshes that are ground, with z up, are drawn with beyond their material.
struct ChGroundShadingVSG {
    /// A second shape that meshes change to with distance: the viewpoint, then kMaxMorphRanges ranges of distances as
    /// (start, end, 0, 0), in the frame of the meshes. Each vertex then also has the position (with the index of a range
    /// as fourth component) and the normal of the second shape.
    vsg::ref_ptr<vsg::vec4Array> distance_morph;
    /// The three vectors of SurfaceDetail in surface_detail.glsl, which adds fine relief and color variation. Each
    /// vertex then also has the share of that relief pressed flat, in its own shape and in the second.
    vsg::ref_ptr<vsg::vec4Array> surface_detail;
    /// Whether every mesh has a normal map of its own, bound as kTileDescriptorSet, of normals in the frame of the
    /// meshes. Each vertex then also has its place in the map, and how far its own normal stands in for the map's, in
    /// its own shape and in the second.
    bool tile_normal_maps = false;
};

/// State to draw triangle meshes with a material. Their arrays are positions, normals, texture coordinates and colors,
/// then those that each part of the ground shading in use asks for, in its order.
vsg::ref_ptr<vsg::StateGroup> createPbrStateGroup(vsg::ref_ptr<const vsg::Options> options,
                                                  std::shared_ptr<ChVisualMaterial> material,
                                                  bool double_faced,
                                                  bool wireframe,
                                                  float wire_width,
                                                  const ChGroundShadingVSG& ground = {});

vsg::ref_ptr<vsg::PbrMaterialValue> createPbrMaterialFromChronoMaterial(std::shared_ptr<ChVisualMaterial> chronoMat);
vsg::ref_ptr<vsg::PhongMaterialValue> createPhongMaterialFromChronoMaterial(std::shared_ptr<ChVisualMaterial> chronoMat);

}  // namespace vsg3d
}  // namespace chrono

#endif
