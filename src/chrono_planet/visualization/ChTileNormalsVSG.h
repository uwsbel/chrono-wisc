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
// Normal maps of terrain tiles.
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

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/ChTilePlacement.h"
#include "chrono_planet/lod/ChTileMesh.h"
#include "chrono_planet/lod/ChTileSunlight.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// The normals of terrain tiles, as textures several times finer than their vertices. They shade the relief a mesh is
/// too coarse to carry, so that craters and hills come into sight when they are a few pixels across, not tens.
///
/// A map's first level is the tile's own; the levels below it are its parent's map. A tile drawn with its map held to
/// the second level or below therefore looks as its parent does, and can take its place, or give it back, unseen.
///
/// Maps hold the surface without its dynamic filters (see ChPlanetSurface::GetStaticElevationGrid), so a tile rebuilt
/// for a change keeps the map it has.
class CH_PLANET_API ChTileNormalsVSG {
  public:
    /// Texels along a side of a map, at every quadtree level.
    static constexpr int kSize = 128;

    /// One tile's map, with its mipmaps. Rows run north, texels east. A texel holds the unit normal in the frame of the
    /// tiles, each component c as (c + 1) / 2, and as its alpha the share of the Sun that is seen from there.
    struct Map {
        vsg::ref_ptr<vsg::uintArray2D> texels;
        std::shared_ptr<const Map> parent;  ///< kept for the tiles split from the same one
    };

    /// Maps of a surface for tiles placed as ChTilePlacement::Shape::SPHERE.
    ChTileNormalsVSG(std::shared_ptr<const ChPlanetSurface> surface, const ChTilePlacement& placement);

    /// Set the planet-centered direction toward the Sun, for the shadows the terrain casts (see ChTileSunlight). Until
    /// then there are none. It drops every map: those of the tiles drawn must be asked for again.
    void SetSunDirection(const ChVector3d& to_sun);

    /// The maps of tiles in the quadtree, in their order. Those not in use are built, each with those of the tiles above
    /// it, on several threads.
    std::vector<std::shared_ptr<const Map>> Get(const std::vector<const ChTileMesh*>& tiles);

  private:
    /// A map to be filled in.
    struct Request {
        const ChTileMesh* tile;
        std::shared_ptr<Map> map;
    };

    /// The map of a tile if it is in use, or a new one, requested along with any missing above it, which come first.
    std::shared_ptr<const Map> Find(const ChTileMesh& tile, std::vector<Request>& requests);

    /// Fill the first level of a map from the surface.
    void Sample(const ChTileMesh& tile, uint32_t* texels) const;

    std::shared_ptr<const ChPlanetSurface> m_surface;
    ChTilePlacement m_placement;
    ChTileSunlight m_sunlight;
    std::optional<ChVector3d> m_to_sun;  ///< unit vector
    /// Maps in use, by level and south-west corner.
    std::map<std::tuple<int, double, double>, std::weak_ptr<const Map>> m_maps;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
