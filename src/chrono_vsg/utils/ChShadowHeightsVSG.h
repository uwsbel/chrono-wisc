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
//
// Shadows of what the shadow maps do not hold, as a map of the heights they reach.
//
// =============================================================================

#ifndef CH_SHADOW_HEIGHTS_VSG_H
#define CH_SHADOW_HEIGHTS_VSG_H

#include <vector>

#include <vsg/all.h>

#include "chrono/core/ChVector2.h"

#include "chrono_vsg/ChApiVSG.h"

namespace chrono {
namespace vsg3d {

/// @addtogroup vsg_module
/// @{

/// The shadows of what the shadow maps do not hold, such as terrain that casts them from far away. Over a square of the
/// x-y plane, with z up, a map tells the height up to which the directional light is hidden. What a visual system draws
/// with its materials is in the dark below that height, except ground that brings shadows of its own
/// (ChGroundShadingVSG::tile_normal_maps). Outside the square everything is in the light.
///
/// See ChVisualSystemVSG::EnableShadowHeights.
class CH_VSG_API ChShadowHeightsVSG : public vsg::Inherit<vsg::Object, ChShadowHeightsVSG> {
  public:
    /// A texel of the map: the height (z) at which half of the light shows, and how far below and above it the light goes
    /// from hidden to whole.
    using Texel = vsg::vec2;

    /// A map of so many texels a side, with nothing in shadow.
    explicit ChShadowHeightsVSG(int size);

    /// Texels along a side of the map.
    int GetSize() const { return m_size; }

    /// Set the texels, by rows from the least y, each from the least x, and the square that they cover: its corner of
    /// least x and y, and the length of its side.
    void Set(const std::vector<Texel>& texels, const ChVector2d& corner, double side);

    /// Set the view that the next frame is drawn with: the matrix from the scene to the eye.
    void SetView(const vsg::dmat4& view);

    /// What a pipeline binds as shadowHeightMap and shadowHeightFrame (see createPbrStateGroup).
    vsg::ref_ptr<vsg::ImageInfo> GetMap() const { return m_map; }
    vsg::ref_ptr<vsg::BufferInfo> GetFrame() const { return m_frame; }

  private:
    int m_size;
    ChVector2d m_corner = ChVector2d(0, 0);
    double m_side = 1;
    vsg::ref_ptr<vsg::vec2Array2D> m_texels;
    vsg::ref_ptr<vsg::mat4Value> m_from_eye;  ///< from the eye to the place in the map, each way from 0 to 1, and z
    vsg::ref_ptr<vsg::ImageInfo> m_map;
    vsg::ref_ptr<vsg::BufferInfo> m_frame;
};

/// @} vsg_module

}  // namespace vsg3d
}  // namespace chrono

#endif
