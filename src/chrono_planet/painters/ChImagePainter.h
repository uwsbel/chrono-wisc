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
// An image draped over the ground.
//
// =============================================================================

#ifndef CH_IMAGE_PAINTER_H
#define CH_IMAGE_PAINTER_H

#include <string>

#include "chrono_planet/ChGeoGrid.h"
#include "chrono_planet/painters/ChTilePainter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Drapes an image of the ground from above (JPEG or PNG) over a longitude/latitude rectangle, north up. Tiles that reach
/// into it are drawn with the image in place of the terrain's material, the others as before.
class CH_PLANET_API ChImagePainter : public ChTilePainter {
  public:
    /// Throws std::runtime_error if there is no such file.
    ChImagePainter(const std::string& file, const ChGeoRegion& region);

    /// The material that carries the image, to change how it takes the light. Do so before the first tile is drawn.
    std::shared_ptr<ChVisualMaterial> GetMaterial() const { return m_material; }

    virtual void Paint(const ChTileMesh& tile, ChTileLook& look) const override;

  private:
    ChGeoRegion m_region;
    std::shared_ptr<ChVisualMaterial> m_material;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
