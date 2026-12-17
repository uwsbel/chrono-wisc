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

ChImagePainter::ChImagePainter(const std::string& file, const ChGeoRegion& region) : m_region(region), m_material(chrono_types::make_shared<ChVisualMaterial>()) {
    if (!std::filesystem::exists(file))
        throw std::runtime_error("ChImagePainter: no image file " + file);
    m_material->SetDiffuseColor(ChColor(1.0f, 1.0f, 1.0f));
    m_material->SetRoughness(1.0f);
    m_material->SetMetallic(0.0f);
    m_material->SetKdTexture(file);
}

void ChImagePainter::Paint(const ChTileMesh& tile, ChTileLook& look) const {
    const double width = m_region.max_lon - m_region.min_lon, height = m_region.max_lat - m_region.min_lat;
    // The rectangle may be a turn away from the tile's longitudes
    const double west = m_region.min_lon - 360.0 * std::round((m_region.min_lon + 0.5 * width - tile.west - 0.5 * tile.width) / 360.0);
    if (tile.west > west + width || tile.west + tile.width < west || tile.south > m_region.max_lat || tile.south + tile.height < m_region.min_lat)
        return;
    // An image right round the body continues across its sides; another ends just inside them
    const double side = width >= 360.0 ? 0.0 : 0.001;
    look.uvs.clear();
    for (const ChTileVertex& vertex : tile.vertices) {
        const ChVector2d at = tile.GetLonLat(vertex);
        look.uvs.push_back(ChVector2d(std::clamp((at.x() - west) / width, side, 1.0 - side), std::clamp((at.y() - m_region.min_lat) / height, 0.001, 0.999)));
    }
    look.material = m_material;
}

}  // namespace planet
}  // namespace chrono
