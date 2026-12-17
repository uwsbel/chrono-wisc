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
// When a tile of the quadtree splits into finer ones, and when those merge back.
//
// =============================================================================

#ifndef CH_LOD_CRITERION_H
#define CH_LOD_CRITERION_H

#include <memory>
#include <vector>

#include "chrono/core/ChVector3.h"
#include "chrono/utils/ChConstants.h"

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// What a criterion is told about a tile and the view.
struct CH_PLANET_API ChLodTile {
    int level = 0;                          ///< zoom: 0 for a root tile
    double center_lon = 0, center_lat = 0;  ///< center (degrees)
    double half_width = 0, half_height = 0; ///< half extents in longitude and latitude (degrees)
    double width = 0;                       ///< nominal ground width (m): a root tile's, halved per level
    double spacing = 0;                     ///< ground distance between the tile's vertices (m)
    double min_elevation = 0;               ///< lowest height of its mesh above the reference sphere (m)
    double max_elevation = 0;               ///< highest height of its mesh (m)
    double distance = 0;                    ///< from the viewpoint to the nearest point of the tile (m)
    ChVector3d viewpoint;                   ///< planet-centered position of the viewpoint (m)
    double pixels_per_radian = 0;           ///< resolution of the view at its center (ChPlanetQuadtree::SetViewport)
    double body_radius = 0;                 ///< reference radius of the body (m)
};

/// Base class for the rule by which a ChPlanetQuadtree refines: whether a tile should split into finer ones, and
/// whether a split tile should merge back. Derive from this class for a rule of your own (the relief inside the
/// tile, a region of interest, a budget), and set it with ChPlanetQuadtree::SetLodCriterion.
///
/// The quadtree keeps a few rules to itself, whatever the criterion: a tile below the viewpoint's horizon is not
/// split and is merged, no tile is split past the maximum zoom, and every visible tile is split to the minimum zoom.
///
/// A criterion is called for every tile the quadtree visits on each update, so it should be cheap, and it must give
/// the same answer for the same tile and viewpoint.
class CH_PLANET_API ChLodCriterion {
  public:
    virtual ~ChLodCriterion() {}

    /// True if the tile should be split (or stay split).
    virtual bool ShouldSplit(const ChLodTile& tile) const = 0;

    /// True if a split tile should merge back. Default: whenever it should not be split. Override it to leave a
    /// band in which a tile keeps the state it has, so that a viewpoint resting at the threshold does not make it
    /// split and merge over and over.
    virtual bool ShouldMerge(const ChLodTile& tile) const { return !ShouldSplit(tile); }

    /// The distance (m) within which the tile should be split, for a rule that goes by distance alone, the same for
    /// every tile of a level. A renderer then changes finer tiles to this one's shape as they near that distance, so
    /// the split cannot be seen. `tile` has the fields that its level and the view decide: level, width, spacing,
    /// pixels_per_radian and body_radius. Default: 0, for a rule that has no such distance; its tiles are swapped as
    /// they are.
    virtual double GetSplitDistance(const ChLodTile& tile) const { return 0; }
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
