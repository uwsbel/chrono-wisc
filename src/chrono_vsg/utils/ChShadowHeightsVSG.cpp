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
#include <stdexcept>

#include "chrono_vsg/utils/ChShadowHeightsVSG.h"

namespace chrono {
namespace vsg3d {

namespace {

// A texel that leaves everything in the light.
const ChShadowHeightsVSG::Texel kNoShadow(-1e6f, 1.0f);

}  // namespace

ChShadowHeightsVSG::ChShadowHeightsVSG(int size) : m_size(size) {
    // Both change while the scene is drawn
    m_texels = vsg::vec2Array2D::create(size, size, kNoShadow, vsg::Data::Properties{VK_FORMAT_R32G32_SFLOAT});
    m_texels->properties.dataVariance = vsg::DYNAMIC_DATA;
    m_from_eye = vsg::mat4Value::create();
    m_from_eye->properties.dataVariance = vsg::DYNAMIC_DATA;

    auto sampler = vsg::Sampler::create();
    sampler->addressModeU = sampler->addressModeV = sampler->addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler->mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sampler->maxLod = 0;
    m_map = vsg::ImageInfo::create(sampler, m_texels);
    m_frame = vsg::BufferInfo::create(m_from_eye);
}

void ChShadowHeightsVSG::Set(const std::vector<Texel>& texels, const ChVector2d& corner, double side) {
    if (texels.size() != m_texels->size() || side <= 0)
        throw std::invalid_argument("ChShadowHeightsVSG::Set: a texel for each of the map's, over a square");
    std::copy(texels.begin(), texels.end(), m_texels->begin());
    m_texels->dirty();
    m_corner = corner;
    m_side = side;
}

void ChShadowHeightsVSG::SetView(const vsg::dmat4& view) {
    const vsg::dmat4 to_map = vsg::scale(1.0 / m_side, 1.0 / m_side, 1.0) * vsg::translate(-m_corner.x(), -m_corner.y(), 0.0);
    m_from_eye->value() = vsg::mat4(to_map * vsg::inverse(view));
    m_from_eye->dirty();
}

}  // namespace vsg3d
}  // namespace chrono
