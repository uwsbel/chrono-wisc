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
// Heights kept in a file: a grid is asked of the sampler once, also by a later object and after the file was cut short,
// and the file is one for the contents it was made for.
//
// =============================================================================

#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "chrono_planet/samplers/ChCachedSampler.h"

#include "PlanetTestUtils.h"

using namespace chrono::planet;

namespace {

// A file of the test's own, not there at first.
std::string File(const std::string& name) {
    const std::string file = (std::filesystem::temp_directory_path() / ("utest_PLANET_cached_sampler_" + name)).string();
    std::filesystem::remove(file);
    return file;
}

// Hills, with a hole of no data, and the number of grids and points asked of them.
struct Hills {
    std::atomic<int> asked{0};
    std::shared_ptr<FunctionSampler> sampler = std::make_shared<FunctionSampler>([this](double lon, double lat) {
        ++asked;
        return lon > 10.5 ? ChElevationSampler::kNoData : 9000.0 + 300.0 * std::sin(lon) * std::cos(3.0 * lat);
    });
};

const ChGeoGrid kGrid{10.0, 20.0, 0.01, 0.02, 40, 30, 0.01};
const ChGeoGrid kOther{10.0, 20.0, 0.01, 0.02, 40, 30, 0.02};  // the same samples, at another spacing

std::vector<double> Ask(const ChElevationSampler& sampler, const ChGeoGrid& grid) {
    std::vector<double> heights(grid.GetNumSamples());
    sampler.GetHeightGrid(grid, heights);
    return heights;
}

}  // namespace

TEST(PlanetCachedSampler, AGridIsAskedOnce) {
    const std::string file = File("once");
    Hills hills;
    const std::vector<double> truth = Ask(*hills.sampler, kGrid);
    hills.asked = 0;
    {
        const ChCachedSampler kept(hills.sampler, file, "hills");
        const std::vector<double> first = Ask(kept, kGrid), again = Ask(kept, kGrid);
        EXPECT_EQ(hills.asked, 1200);
        EXPECT_EQ(kept.GetNumGrids(), 1u);
        EXPECT_EQ(kept.GetNumNewGrids(), 1u);
        for (size_t k = 0; k < truth.size(); ++k) {
            EXPECT_EQ(std::isnan(first[k]), std::isnan(truth[k]));
            EXPECT_EQ(std::isnan(again[k]), std::isnan(truth[k]));
            if (!std::isnan(truth[k])) {
                EXPECT_EQ(first[k], truth[k]);
                EXPECT_NEAR(again[k], truth[k], 1e-3);  // a float
            }
        }
        // Another spacing is another grid, and a point is not kept
        Ask(kept, kOther);
        EXPECT_EQ(kept.GetNumGrids(), 2u);
        hills.asked = 0;
        kept.GetHeight(10.0, 20.0, 0.01);
        kept.GetHeight(10.0, 20.0, 0.01);
        EXPECT_EQ(hills.asked, 2);
    }

    // A later object finds both
    hills.asked = 0;
    const ChCachedSampler later(hills.sampler, file, "hills");
    EXPECT_EQ(later.GetNumGrids(), 2u);
    EXPECT_NEAR(Ask(later, kGrid)[7], truth[7], 1e-3);
    Ask(later, kOther);
    EXPECT_EQ(hills.asked, 0);
    EXPECT_EQ(later.GetNumNewGrids(), 0u);
}

TEST(PlanetCachedSampler, AFileIsForItsContents) {
    const std::string file = File("contents");
    Hills hills;
    { Ask(ChCachedSampler(hills.sampler, file, "hills"), kGrid); }
    { EXPECT_EQ(ChCachedSampler(hills.sampler, file, "hills").GetNumGrids(), 1u); }
    { EXPECT_EQ(ChCachedSampler(hills.sampler, file, "other hills").GetNumGrids(), 0u); }
    { EXPECT_EQ(ChCachedSampler(hills.sampler, file, "hills").GetNumGrids(), 0u); }

    // A file of something else is not touched
    const std::string letter = File("letter");
    std::ofstream(letter) << "Dear reader, these are no heights.";
    EXPECT_THROW(ChCachedSampler(hills.sampler, letter, "hills"), std::runtime_error);
    EXPECT_EQ(std::filesystem::file_size(letter), 34u);
    EXPECT_THROW(ChCachedSampler(nullptr, file, "hills"), std::invalid_argument);
}

TEST(PlanetCachedSampler, ACutFileLosesItsLastGrid) {
    const std::string file = File("cut");
    Hills hills;
    {
        const ChCachedSampler kept(hills.sampler, file, "hills");
        Ask(kept, kGrid);
        Ask(kept, kOther);
    }
    std::filesystem::resize_file(file, std::filesystem::file_size(file) - 100);

    hills.asked = 0;
    const ChCachedSampler kept(hills.sampler, file, "hills");
    EXPECT_EQ(kept.GetNumGrids(), 1u);
    Ask(kept, kGrid);
    EXPECT_EQ(hills.asked, 0);
    Ask(kept, kOther);
    EXPECT_EQ(hills.asked, 1200);
    EXPECT_EQ(kept.GetNumGrids(), 2u);
    EXPECT_NEAR(Ask(kept, kOther)[7], Ask(*hills.sampler, kOther)[7], 1e-3);
}
