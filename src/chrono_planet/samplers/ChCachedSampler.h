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
// The heights of a slow sampler, kept in a file.
//
// =============================================================================

#ifndef CH_CACHED_SAMPLER_H
#define CH_CACHED_SAMPLER_H

#include <cstdint>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

#include "chrono_planet/samplers/ChElevationSampler.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// The heights of another sampler, kept in a file so that each grid is worked out once. It is for a sampler that takes
/// long, such as a TerrainGen terrain with craters: a view that moves fast over the ground asks for more than such a
/// sampler gives in time, and asks for the same grids whenever it comes the same way again.
///
/// Grids are kept as they are asked for, and found again only if asked for in the very same way, as the tiles of a
/// surface are. Single points are not kept. Heights are kept as 32-bit floats, which is 1 mm at a height of 10 km.
///
/// The file grows by 4 bytes a sample and is never trimmed. Delete it to start over.
class CH_PLANET_API ChCachedSampler : public ChElevationSampler {
  public:
    /// Keep the grids of `sampler` in `file`, which is made if it is not there. `contents` tells what the heights are
    /// of, for example the text of the configuration they come from: a file kept for other contents is emptied.
    /// Throws std::runtime_error if the file cannot be written, or is not one of this class.
    ChCachedSampler(std::shared_ptr<const ChElevationSampler> sampler, const std::string& file, const std::string& contents);

    /// Number of grids in the file.
    size_t GetNumGrids() const;

    /// Number of grids that were not in the file and were asked of the sampler, since this object was made.
    size_t GetNumNewGrids() const;

    virtual void GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override;
    virtual double GetResolution(double lon_deg, double lat_deg) const override { return m_sampler->GetResolution(lon_deg, lat_deg); }

  private:
    /// Read the grids that the file has, or start it.
    void Open(const std::string& contents);
    /// Find a grid in the file and read its heights. False if it is not there.
    bool Read(const std::string& key, std::vector<double>& heights) const;
    /// Add a grid to the file, unless another thread did meanwhile.
    void Write(const std::string& key, const std::vector<double>& heights) const;

    std::shared_ptr<const ChElevationSampler> m_sampler;
    std::string m_file;

    mutable std::mutex m_mutex;                                  ///< guards all below
    mutable std::unordered_map<std::string, std::uint64_t> m_at;  ///< where in the file the heights of a grid start
    mutable std::ifstream m_in;
    mutable std::ofstream m_out;
    mutable std::uint64_t m_end = 0;  ///< size of the file
    mutable size_t m_new = 0;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
