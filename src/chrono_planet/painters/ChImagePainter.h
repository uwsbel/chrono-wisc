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

#ifndef CH_IMAGE_PAINTER_H
#define CH_IMAGE_PAINTER_H

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChGroundImage.h"
#include "chrono_planet/painters/ChMaterialVariants.h"
#include "chrono_planet/painters/ChTilePainter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Drapes an image over the ground. Tiles that reach into its rectangle are drawn with it in place of the material's
/// color, the others as before. The image is stretched over its whole rectangle, so its detail is the rectangle's width
/// over its pixels: enough from a distance, soft under the wheels. Of several, the last to reach a tile is drawn.
class CH_PLANET_API ChImagePainter : public ChTilePainter {
  public:
    /// Throws std::runtime_error if there is no such file.
    explicit ChImagePainter(const ChGroundImage& image);

    virtual void Paint(const ChTileMesh& tile, ChTileLook& look) const override;

  private:
    ChGroundImage m_image;
    ChMaterialVariants m_materials;  ///< with the image on them
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
