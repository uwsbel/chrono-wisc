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
// Height changes on a grid in a site frame, set at run time: the ruts a deformable
// soil model leaves.
//
// =============================================================================

#ifndef CH_DEFORMATION_FILTER_H
#define CH_DEFORMATION_FILTER_H

#include <cstdint>
#include <deque>
#include <limits>
#include <shared_mutex>
#include <unordered_map>
#include <vector>

#include "chrono/core/ChVector2.h"

#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/filters/ChDynamicFilter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Height changes (m) on a regular grid in a site frame. Node (i, j) sits at site coordinates (i * spacing, j * spacing);
/// heights between nodes are bilinear, and nodes never set count as zero. vehicle::PlanetSCMTerrain publishes its soil
/// deformation into one.
///
/// Add it to a view of the surface a soil model samples (ChPlanetSurface::CreateView), not to that surface: the model
/// would count its own ruts twice.
///
/// The changes are in full on meshes up to twice as coarse as the nodes and gone at four times, so that a distant mesh
/// does not turn a rut into a spike. Where ground has been lowered by a centimeter or more, the terrain follows the nodes'
/// own heights, so that relief finer than the nodes, which a wheel presses flat, is gone there. Methods are thread-safe.
class CH_PLANET_API ChDeformationFilter : public ChDynamicFilter {
  public:
    struct Node {
        ChVector2i index;
        double delta;                                                ///< height change (m)
        double height = std::numeric_limits<double>::quiet_NaN();  ///< height after it, above the reference sphere (m), if known
    };

    /// A grid of the given node spacing (m) in a site frame.
    ChDeformationFilter(const ChSiteFrame& site, double spacing);

    const ChSiteFrame& GetSiteFrame() const { return m_site; }
    double GetSpacing() const { return m_spacing; }

    /// How much of the terrain's finer relief compacted ground loses, from 0 (none) to 1 (all, the default).
    void SetFlattenStrength(double strength) { m_flatten_strength = strength; }

    /// Set the change of grid nodes. Those that move by no more than `tolerance` (m) are left alone. Returns the number
    /// of nodes changed.
    size_t SetNodes(const std::vector<Node>& nodes, double tolerance = 1e-3);

    /// Number of nodes holding a change.
    size_t GetNumNodes() const;
    /// Height change (m) of a node (0 if never set).
    double GetDelta(const ChVector2i& node) const;
    /// Height change (m) at a point, as seen at a sampling spacing (degrees).
    double GetDelta(double lon_deg, double lat_deg, double spacing_deg) const;

    virtual double GetFlattening(double lon_deg, double lat_deg, double spacing_deg) const override;
    virtual void ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override;
    virtual std::uint64_t GetChanges(std::uint64_t since, ChGeoRegion& region) const override;

  private:
    struct Value {
        double delta, height;
    };
    struct Change {
        std::uint64_t version;
        ChGeoRegion region;
    };

    // The private methods below are for callers that hold the lock.
    const Value* Find(int i, int j) const;
    // Bilinear interpolation at site coordinates of value(node), node being null where none is set.
    template <class F>
    double Interpolate(double x, double y, F&& value) const;
    double DeltaAt(double x, double y) const;
    // How much of the changes a mesh of the given spacing (degrees) shows, from 0 to 1.
    double GetVisibility(double spacing_deg) const;
    // Share of finer relief pressed flat by a visible height change.
    double GetFlatteningBy(double visible_delta, double visibility) const;

    ChSiteFrame m_site;
    double m_spacing;
    double m_flatten_strength = 1.0;

    mutable std::shared_mutex m_mutex;
    std::unordered_map<std::int64_t, Value> m_nodes;
    ChSiteRegion m_extent;       // of all nodes set, and one node around them
    std::deque<Change> m_log;  // oldest first
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
