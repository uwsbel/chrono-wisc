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
// The lights and shadow maps of a view, with shadows of what is out of view.
// =============================================================================

#pragma once

#include <vsg/all.h>

namespace chrono {
namespace vsg3d {

/// The lights and shadow maps of a view, with shadow maps that keep what stands between the light and the part of the view
/// they are for.
///
/// VSG fits each shadow map of a directional light to a slice of the view, in depth as well. What is nearer the light than
/// the slice is then cut out of its map and casts no shadow there: a body behind the camera, or one nearer the camera
/// than where its shadow falls. Here the maps are drawn with depth clamping, which keeps such a body, at the near limit of
/// the map. The device must have the feature enabled (VkPhysicalDeviceFeatures::depthClamp).
class ShadowState : public vsg::Inherit<vsg::ViewDependentState, ShadowState> {
  public:
    explicit ShadowState(vsg::View* view);

    /// Create the views the shadow maps are drawn from.
    void init(vsg::ResourceRequirements& requirements) override;
};

}  // namespace vsg3d
}  // namespace chrono
