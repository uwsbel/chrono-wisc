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

#include "chrono_planet/painters/ChDeformationPainter.h"

namespace chrono {
namespace planet {

void ChDeformationPainter::Paint(const ChTileMesh& tile, ChTileLook& look) const {
    look.colors.resize(tile.vertices.size(), ChColor(1.0f, 1.0f, 1.0f));
    const ChColor base = look.material->GetDiffuseColor();  // multiplied with the vertex colors
    auto over = [](float color, float material) { return color / std::max(material, 0.05f); };
    for (size_t k = 0; k < tile.vertices.size(); ++k) {
        const ChVector2d at = tile.GetLonLat(tile.vertices[k]);
        const double depth = -m_filter->GetDelta(at.x(), at.y(), tile.GetSpacing());
        if (depth > 1e-3) {
            const ChColor color = m_colormap.Get(depth, 0.0, m_range);
            look.colors[k] = ChColor(over(color.R, base.R), over(color.G, base.G), over(color.B, base.B));
        }
    }
}

}  // namespace planet
}  // namespace chrono
