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
// The normals of terrain tiles, as textures.
//
// =============================================================================

#ifndef CH_TILE_NORMALS_VSG_H
#define CH_TILE_NORMALS_VSG_H

#include <map>
#include <memory>
#include <optional>
#include <tuple>
#include <vector>

#include <vsg/all.h>

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/ChTilePlacement.h"
#include "chrono_planet/lod/ChTileMesh.h"
#include "chrono_planet/lod/ChTileSunlight.h"
#include "chrono_planet/painters/ChGroundBrightness.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// The normals of terrain tiles, as textures several times finer than their vertices. They shade the relief a mesh is too
/// coarse to carry, so that craters and hills come into sight when they are a few pixels across, not tens.
///
/// A map reaches a few texels past its tile on every side, over ground that the next tiles hold too, so that the shading
/// goes on across a border between two tiles as it does within one.
///
/// A map's first level is the tile's own. The second is the part of its parent's map over the tile, with half as many
/// texels of the parent's past it on every side. A tile drawn with its map held to that level therefore looks as its
/// parent does, and can take its place, or give it back, unseen. Each level after is the mean of the one before. Maps hold the surface
/// without its dynamic filters, so a tile rebuilt for a change keeps the map it has.
///
/// The share of the Sun seen from the ground, the costliest to find, changes over more ground than the slopes do. It is
/// found for squares of kSquare texels a side and spread between them.
///
/// With a ChGroundBrightness, a tile has a second map with the same levels and a texel for each such square: how bright
/// the ground is there.
class CH_PLANET_API ChTileNormalsVSG {
  public:
    /// Texels along a side of a map, at every quadtree level, and how many of them are past the tile at each end.
    static constexpr int kSize = 256;
    static constexpr int kBorder = 4;
    /// Texels across the tile itself.
    static constexpr int kTexels = kSize - 2 * kBorder;
    /// Texels along a side of the squares that sunlight and brightness are found for, and the same three of the brightness.
    static constexpr int kSquare = 2;
    static constexpr int kBrightnessSize = kSize / kSquare;
    static constexpr int kBrightnessBorder = kBorder / kSquare;
    static constexpr int kBrightnessTexels = kTexels / kSquare;

    /// Where a place across a tile, from 0 at one border to 1 at the other, is in the tile's maps: its texture coordinate.
    static double GetMapCoord(double across) { return (kBorder + across * kTexels) / kSize; }

    /// The brightness that a texel of 1 stands for.
    static constexpr double kMaxBrightness = 4;

    /// One tile's maps, with their mipmaps. Rows run north, texels east. A texel holds the unit normal in the tiles' axes,
    /// each component c as (c + 1) / 2, and as its alpha the share of the Sun that is seen from there. A texel of the
    /// brightness holds it over kMaxBrightness. Without a ChGroundBrightness that is one texel, of brightness 1, for all tiles.
    struct Map {
        vsg::ref_ptr<vsg::uintArray2D> texels;
        vsg::ref_ptr<vsg::ushortArray2D> brightness;
        std::shared_ptr<const Map> parent;  ///< kept for the tiles split from the same one
    };

    ChTileNormalsVSG(std::shared_ptr<const ChPlanetSurface> surface, const ChTilePlacement& placement);

    /// Set the planet-centered direction toward the Sun, for the shadows the terrain casts (see ChTileSunlight); without one
    /// there are none. Drops every map.
    void SetSunDirection(const ChVector3d& to_sun);

    /// Set how bright the ground is from place to place (default: none, the same everywhere). Drops every map.
    void SetBrightness(std::shared_ptr<const ChGroundBrightness> brightness);

    /// The maps of tiles in the quadtree, in their order. Those not in use are built, with those of the tiles above them.
    std::vector<std::shared_ptr<const Map>> Get(const std::vector<const ChTileMesh*>& tiles);

    /// Number of maps built so far.
    long long GetNumBuilt() const { return m_num_built; }

  private:
    /// A map to be filled in.
    struct Request {
        const ChTileMesh* tile;
        std::shared_ptr<Map> map;
    };

    /// The map of a tile if it is in use, or a new one, requested along with any missing above it, which come first.
    std::shared_ptr<const Map> Find(const ChTileMesh& tile, std::vector<Request>& requests);

    /// Fill the first level of a tile's maps from the surface.
    void Sample(const ChTileMesh& tile, Map& map) const;

    std::shared_ptr<const ChPlanetSurface> m_surface;
    ChTilePlacement m_placement;
    ChTileSunlight m_sunlight;
    std::optional<ChVector3d> m_to_sun;
    std::shared_ptr<const ChGroundBrightness> m_brightness;
    vsg::ref_ptr<vsg::ushortArray2D> m_even;  ///< the brightness of all tiles when none is set
    /// Maps in use, by level and south-west corner.
    std::map<std::tuple<int, double, double>, std::weak_ptr<const Map>> m_maps;
    long long m_num_built = 0;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
