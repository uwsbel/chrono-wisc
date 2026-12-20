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

#include "chrono_vsg/impl/ShadowState.h"

namespace chrono {
namespace vsg3d {

ShadowState::ShadowState(vsg::View* view) : Inherit(view) {}

void ShadowState::init(vsg::ResourceRequirements& requirements) {
    Inherit::init(requirements);

    // In place of the state each pipeline has for the view itself. Both faces are drawn: the nearer one is kept either way
    auto rasterization = vsg::RasterizationState::create();
    rasterization->depthClampEnable = VK_TRUE;
    rasterization->cullMode = VK_CULL_MODE_NONE;
    for (auto& shadow_map : shadowMaps)
        shadow_map.view->overridePipelineStates.push_back(rasterization);
}

}  // namespace vsg3d
}  // namespace chrono
