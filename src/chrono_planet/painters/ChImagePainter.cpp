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
#include <cmath>
#include <filesystem>
#include <stdexcept>

#include "chrono_planet/painters/ChImagePainter.h"

namespace chrono {
namespace planet {

ChImagePainter::ChImagePainter(const ChGroundImage& image)
    : m_image(image), m_materials([file = image.file](ChVisualMaterial& material) {
          material.SetDiffuseColor(ChColor(1.0f, 1.0f, 1.0f));
          material.SetKdTexture(file);
      }) {
    if (!std::filesystem::exists(image.file))
        throw std::runtime_error("ChImagePainter: no image file " + image.file);
}

void ChImagePainter::Paint(const ChTileMesh& tile, ChTileLook& look) const {
    // An image right round the body continues across its sides; another ends just inside them
    const double side = m_image.max_lon - m_image.min_lon >= 360.0 ? 0.0 : 0.001;
    // A tile's longitudes run on past 180 degrees; the image's may be a turn away
    const double turn = 360.0 * std::round((0.5 * (m_image.min_lon + m_image.max_lon) - tile.west - 0.5 * tile.width) / 360.0);
    std::vector<ChVector2d> uvs;
    uvs.reserve(tile.vertices.size());
    bool reached = false;
    for (const ChTileVertex& vertex : tile.vertices) {
        const ChVector2d at = tile.GetLonLat(vertex) + ChVector2d(turn, 0);
        reached = reached || m_image.Contains(at.x(), at.y());
        uvs.push_back(ChVector2d(std::clamp((at.x() - m_image.min_lon) / (m_image.max_lon - m_image.min_lon), side, 1.0 - side),
                                 std::clamp((at.y() - m_image.min_lat) / (m_image.max_lat - m_image.min_lat), 0.001, 0.999)));
    }
    if (!reached)
        return;
    look.uvs = std::move(uvs);
    look.material = m_materials.Get(look.material);
}

}  // namespace planet
}  // namespace chrono
