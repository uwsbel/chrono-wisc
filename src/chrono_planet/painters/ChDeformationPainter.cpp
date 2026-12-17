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

#include <stdexcept>

#include "chrono_planet/ChCompaction.h"
#include "chrono_planet/painters/ChDeformationPainter.h"

namespace chrono {
namespace planet {

namespace {

const ChColor kWhite(1.0f, 1.0f, 1.0f);

}  // namespace

ChDeformationPainter::ChDeformationPainter(std::shared_ptr<const ChDeformationFilter> filter, double range, ChColormap::Type colormap)
    : m_filter(std::move(filter)), m_range(range), m_colormap(colormap), m_white([](ChVisualMaterial& material) { material.SetDiffuseColor(kWhite); }) {
    if (!m_filter || !(range > 0))
        throw std::invalid_argument("ChDeformationPainter: needs a filter and a positive range");
}

void ChDeformationPainter::Paint(const ChTileMesh& tile, ChTileLook& look) const {
    if (look.colors.empty())
        look.colors.assign(tile.vertices.size(), kWhite);
    // The material's color would tint the colormap's; an image on it shows through
    const ChColor color = look.material->GetDiffuseColor();
    for (ChColor& c : look.colors)
        c = ChColor(c.R * color.R, c.G * color.G, c.B * color.B);
    look.material = m_white.Get(look.material);

    // At this tile's relief spacing, so coarse tiles stay plain
    const std::vector<double> depths = GetTileDepths(tile, *m_filter);
    for (size_t k = 0; k < depths.size(); ++k)
        if (depths[k] > 1e-3)
            look.colors[k] = m_colormap.Get(depths[k], 0.0, m_range);
}

}  // namespace planet
}  // namespace chrono
