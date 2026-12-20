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
// The shadows of terrain on what stands and moves on it.
//
// =============================================================================

#ifndef CH_TERRAIN_SHADOWS_VSG_H
#define CH_TERRAIN_SHADOWS_VSG_H

#include <chrono>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "chrono_vsg/utils/ChShadowHeightsVSG.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/ChTilePlacement.h"
#include "chrono_planet/lod/ChTileSunlight.h"
#include "chrono_planet/visualization/BackgroundThread.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// The shadows that terrain casts on what else a visual system draws: rocks, vehicles, buildings. The tiles carry the
/// terrain's shadows on the ground itself (see ChTileNormalsVSG). Those are no use to a rock in a crater, which the shadow
/// maps do not tell of the rim that hides the Sun, kilometers away as it may be.
///
/// This keeps a map of how high the terrain's shadows reach (see vsg3d::ChShadowHeightsVSG, and ChTileSunlight for how they
/// are found) over a square of ground about a point that it follows. The map is found in the background, and again
/// when the point has moved an eighth of its side and rests there, so things take their shadows a moment after the
/// ground does. No map is found for a point that sweeps over the ground, as the target of a camera does that follows a
/// craft in orbit. Farther than the square reaches things stay in the light, and so they do within some 15 km of a pole.
/// Used by ChPlanetVisualizationVSG.
class CH_PLANET_API ChTerrainShadowsVSG {
  public:
    /// Keep the shadows of a surface without its dynamic filters, for a system that has the planet at a placement, in a
    /// map that covers a square of ground of the given side (m).
    ChTerrainShadowsVSG(std::shared_ptr<const ChPlanetSurface> surface, const ChTilePlacement& placement, vsg::ref_ptr<vsg3d::ChShadowHeightsVSG> heights, double side);

    /// Have the map about a point of the system's frame, for a planet-centered direction toward the Sun. Call it for each
    /// frame: it starts the work and takes its result, and waits for neither.
    void Follow(const ChVector3d& point, const ChVector3d& to_sun);

  private:
    /// Samples of the ground under the map lie on one lattice of longitude and latitude, in squares of so many a side,
    /// as large as ChTileSunlight is made for. A square of them is found once, however the map moves over it.
    static constexpr int kChunkSamples = 128;

    /// How long (s) the point has to ask for the same map before that is found.
    static constexpr double kRest = 0.5;

    /// The tops of the shadows over a square of samples.
    struct Chunk {
        std::vector<float> elevations;  ///< of the tops (m)
        std::vector<float> blurs;       ///< see ChTileSunlight::ShadowTop
    };
    using ChunkPlace = std::pair<long, long>;  ///< of a chunk among the others, by longitude and latitude
    using Chunks = std::map<ChunkPlace, std::shared_ptr<const Chunk>>;

    /// A map and the corner of least x and y of its square.
    struct Map {
        std::vector<vsg3d::ChShadowHeightsVSG::Texel> texels;  ///< none where there is no telling
        ChVector2d corner;
    };

    /// The chunk that a sample of the lattice is in, along longitude or latitude.
    static long ChunkOf(long sample);

    Map Build(const ChVector2d& center, const ChVector3d& to_sun);
    std::shared_ptr<const Chunk> BuildChunk(const ChunkPlace& place, const ChVector3d& to_sun) const;

    std::shared_ptr<const ChPlanetSurface> m_surface;
    ChTilePlacement m_placement;
    vsg::ref_ptr<vsg3d::ChShadowHeightsVSG> m_heights;
    double m_side;
    double m_step_lon, m_step_lat;  ///< of the lattice of samples (degrees)

    std::optional<ChVector2d> m_center;  ///< of the map that is set or on its way
    ChVector3d m_to_sun;                 ///< that it is for
    std::future<Map> m_building;         ///< valid while one is on its way

    std::optional<ChVector2d> m_asked;                 ///< the middle of the map that the point asks for, if not that one
    std::chrono::steady_clock::time_point m_asked_at;  ///< since when

    // What the builds have to themselves
    ChTileSunlight m_sunlight;
    Chunks m_chunks;        ///< of the last map
    ChVector3d m_chunk_sun;  ///< that they are for

    BackgroundThread m_thread;  ///< last, so that it ends before the rest goes
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
