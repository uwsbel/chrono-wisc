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
#include <array>
#include <atomic>

#include "chrono_planet/ChLevelOfDetail.h"
#include "chrono_planet/lod/ChTileMesh.h"

namespace chrono {
namespace planet {

namespace {

// ChLevelOfDetail::GetDivisions stops growing at this level, so deeper levels share its triangles.
constexpr int kMaxDistinctLevel = 5;

// Grid triangles followed by one skirt strip per border, for a grid of n vertices per side.
std::vector<unsigned int> buildIndices(int n) {
    const int divisions = n - 1;
    std::vector<unsigned int> out;
    out.reserve(static_cast<size_t>(divisions) * divisions * 6 + 4 * (n - 1) * 6);
    for (int j = 0; j < divisions; ++j) {
        for (int i = 0; i < divisions; ++i) {
            // j grows north and i east; counter-clockwise seen from above, so the front face is up.
            const unsigned int tl = j * n + i, tr = tl + 1, bl = (j + 1) * n + i, br = bl + 1;
            out.insert(out.end(), {tl, tr, bl, tr, br, bl});
        }
    }
    // Skirts, one strip per border, hanging off the skirt rows after the grid.
    unsigned int base = static_cast<unsigned int>(n) * n;
    // Walls face outward: south and east strips as listed, north and west ones reversed.
    auto strip = [&](bool reversed, auto&& topIndex) {
        for (int k = 0; k + 1 < n; ++k) {
            const unsigned int t0 = topIndex(k), t1 = topIndex(k + 1);
            const unsigned int b0 = base + k, b1 = base + k + 1;
            if (reversed)
                out.insert(out.end(), {t0, t1, b0, t1, b1, b0});
            else
                out.insert(out.end(), {t0, b0, t1, t1, b0, b1});
        }
        base += n;
    };
    strip(false, [n](int k) { return static_cast<unsigned int>(k); });                // south row
    strip(true, [n](int k) { return static_cast<unsigned int>((n - 1) * n + k); });   // north row
    strip(true, [n](int k) { return static_cast<unsigned int>(k * n); });             // west column
    strip(false, [n](int k) { return static_cast<unsigned int>(k * n + (n - 1)); });  // east column
    return out;
}

}  // namespace

const std::vector<unsigned int>& ChTileMesh::GetIndices(int level) {
    // One table per distinct grid, all built on first use so any thread may read them afterwards.
    static const auto tables = [] {
        std::array<std::vector<unsigned int>, kMaxDistinctLevel + 1> t;
        for (int l = 0; l <= kMaxDistinctLevel; ++l) {
            t[l] = buildIndices(ChLevelOfDetail::GetDivisions(l) + 1);
        }
        return t;
    }();
    return tables[std::clamp(level, 0, kMaxDistinctLevel)];
}

double ChTileMesh::GetSpacing() const {
    return height / ChLevelOfDetail::GetDivisions(level);
}

ChTileMesh::Change ChTileMesh::GetChange(const ChVector2d& place) const {
    if (changes.empty())
        return {0, 0};
    const int divisions = ChLevelOfDetail::GetDivisions(level);
    const double x = std::clamp(place.x(), 0.0, 1.0) * divisions, y = std::clamp(place.y(), 0.0, 1.0) * divisions;
    const int column = std::min(static_cast<int>(x), divisions - 1), row = std::min(static_cast<int>(y), divisions - 1);
    const float east = static_cast<float>(x - column), north = static_cast<float>(y - row);
    const Change* south_west = &changes[static_cast<size_t>(row) * (divisions + 1) + column];
    const Change* north_west = south_west + divisions + 1;
    auto between = [&](float Change::*of) {
        return (south_west[0].*of * (1 - east) + south_west[1].*of * east) * (1 - north) + (north_west[0].*of * (1 - east) + north_west[1].*of * east) * north;
    };
    return {between(&Change::own), between(&Change::parent)};
}

std::uint64_t ChTileMesh::NextId() {
    static std::atomic<std::uint64_t> n{1};
    return n++;
}

}  // namespace planet
}  // namespace chrono
