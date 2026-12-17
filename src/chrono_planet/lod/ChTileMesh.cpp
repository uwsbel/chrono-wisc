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

#include "chrono_planet/lod/ChTileMesh.h"

namespace chrono {
namespace planet {

namespace {

// Tiles of this level and deeper have the same grid.
constexpr int kLastDistinctLevel = 5;

// Two triangles per cell of a grid of n vertices a side, then one strip of skirt per border: south, north, west, east.
std::vector<unsigned int> BuildIndices(unsigned int n) {
    std::vector<unsigned int> indices;
    // The corners of a cell, counter-clockwise, cut from the third to the last
    auto add_cell = [&](unsigned int a, unsigned int b, unsigned int c, unsigned int d) { indices.insert(indices.end(), {a, b, d, b, c, d}); };
    for (unsigned int j = 0; j + 1 < n; ++j)
        for (unsigned int i = 0; i + 1 < n; ++i)
            add_cell(j * n + i, j * n + i + 1, (j + 1) * n + i + 1, (j + 1) * n + i);

    const struct {
        unsigned int first, step;
        bool reversed;
    } borders[] = {{0, 1, false}, {(n - 1) * n, 1, true}, {0, n, true}, {n - 1, n, false}};
    unsigned int skirt = n * n;
    for (const auto& border : borders) {
        for (unsigned int k = 0; k + 1 < n; ++k) {
            const unsigned int top = border.first + k * border.step, next = top + border.step, below = skirt + k;
            if (border.reversed)
                add_cell(below + 1, below, top, next);
            else
                add_cell(below, below + 1, next, top);
        }
        skirt += n;
    }
    return indices;
}

}  // namespace

const std::vector<unsigned int>& ChTileMesh::GetIndices(int level) {
    static const auto tables = [] {
        std::array<std::vector<unsigned int>, kLastDistinctLevel + 1> tables;
        for (int l = 0; l <= kLastDistinctLevel; ++l)
            tables[l] = BuildIndices(ChPlanetSurface::GetTileDivisions(l) + 1);
        return tables;
    }();
    return tables[std::clamp(level, 0, kLastDistinctLevel)];
}

}  // namespace planet
}  // namespace chrono
