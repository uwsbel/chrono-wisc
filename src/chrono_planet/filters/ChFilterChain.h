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
// An ordered chain of surface filters, itself a filter.
//
// =============================================================================

#ifndef CH_FILTER_CHAIN_H
#define CH_FILTER_CHAIN_H

#include <memory>
#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/filters/ChSurfaceFilter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// An ordered chain of filters, applied first to last. A chain is itself a filter, so chains nest:
/// a preset's chain (ChPlanetPreset::CreateFilterChain) can be extended, or appended to another chain.
class CH_PLANET_API ChFilterChain : public ChSurfaceFilter {
  public:
    ChFilterChain() = default;
    explicit ChFilterChain(std::vector<std::shared_ptr<ChSurfaceFilter>> filters);

    /// Append a filter at the end of the chain.
    void AddFilter(std::shared_ptr<ChSurfaceFilter> filter);
    /// Insert a filter before position `index` (0 is the front; GetNumFilters() appends).
    void InsertFilter(size_t index, std::shared_ptr<ChSurfaceFilter> filter);
    /// Remove a filter from this chain (not from nested chains). Returns false if it is not here.
    bool RemoveFilter(const std::shared_ptr<ChSurfaceFilter>& filter);
    /// Remove every filter.
    void Clear() { m_filters.clear(); }

    size_t GetNumFilters() const { return m_filters.size(); }
    const std::vector<std::shared_ptr<ChSurfaceFilter>>& GetFilters() const { return m_filters; }

    /// First filter of the given type, searching depth-first the filters each is built on, or null.
    template <class T>
    std::shared_ptr<T> Find() const {
        for (const auto& f : m_filters)
            if (auto found = FindIn<T>(f))
                return found;
        return nullptr;
    }

    virtual double Apply(double lon_deg, double lat_deg, double spacing_deg, double height) const override;
    virtual void ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override;
    virtual std::uint64_t GetChanges(std::uint64_t since, ChGeoRegion& region) const override;
    virtual bool IsDynamic() const override;

    virtual void GetChildren(std::vector<std::shared_ptr<ChSurfaceFilter>>& children) const override;
    /// The filters this chain applies, in order, with nested chains expanded.
    virtual void Flatten(std::vector<const ChSurfaceFilter*>& out) const override;

  private:
    std::vector<std::shared_ptr<ChSurfaceFilter>> m_filters;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
