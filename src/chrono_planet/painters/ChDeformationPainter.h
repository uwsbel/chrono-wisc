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

#ifndef CH_DEFORMATION_PAINTER_H
#define CH_DEFORMATION_PAINTER_H

#include <memory>

#include "chrono/assets/ChColormap.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/filters/ChDeformationFilter.h"
#include "chrono_planet/painters/ChMaterialVariants.h"
#include "chrono_planet/painters/ChTilePainter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Colors the ground by how far a deformation filter has lowered it, like SCM's sinkage plot. Ruts a few centimeters
/// deep are hard to see by shading alone; this makes them obvious. Other ground keeps its look.
class CH_PLANET_API ChDeformationPainter : public ChTilePainter {
  public:
    /// Ground lowered by `range` (m) or more gets the top color of the colormap.
    explicit ChDeformationPainter(std::shared_ptr<const ChDeformationFilter> filter, double range = 0.05, ChColormap::Type colormap = ChColormap::Type::JET);

    virtual void Paint(const ChTileMesh& tile, ChTileLook& look) const override;

  private:
    std::shared_ptr<const ChDeformationFilter> m_filter;
    double m_range;
    ChColormap m_colormap;
    ChMaterialVariants m_white;  ///< materials without their color, which goes to the vertices
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
