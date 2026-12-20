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
// The file: a mark, the contents it was made for, then one record for each grid: the grid, then its heights as floats.
// A record is added whole or, if the program stops meanwhile, in part; a part at the end is cut off when the file is
// next opened.
//
// =============================================================================

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <stdexcept>

#include "chrono_planet/samplers/ChCachedSampler.h"

namespace chrono {
namespace planet {

namespace {

const char kMark[8] = {'C', 'H', 'G', 'R', 'I', 'D', 'S', '1'};

// A grid as the file has it, and as the key it is found by: the bytes of its numbers
std::string MakeKey(const ChGeoGrid& grid) {
    const double places[5] = {grid.lon0, grid.lat0, grid.step_lon, grid.step_lat, grid.spacing};
    const std::int32_t counts[2] = {grid.nx, grid.ny};
    std::string key(sizeof(places) + sizeof(counts), '\0');
    std::memcpy(key.data(), places, sizeof(places));
    std::memcpy(key.data() + sizeof(places), counts, sizeof(counts));
    return key;
}

const size_t kKeySize = 5 * sizeof(double) + 2 * sizeof(std::int32_t);

// Number of samples of the grid of a key
std::uint64_t GetNumSamples(const std::string& key) {
    std::int32_t counts[2];
    std::memcpy(counts, key.data() + 5 * sizeof(double), sizeof(counts));
    return counts[0] > 0 && counts[1] > 0 ? static_cast<std::uint64_t>(counts[0]) * counts[1] : 0;
}

}  // namespace

ChCachedSampler::ChCachedSampler(std::shared_ptr<const ChElevationSampler> sampler, const std::string& file, const std::string& contents)
    : m_sampler(std::move(sampler)), m_file(file) {
    if (!m_sampler)
        throw std::invalid_argument("ChCachedSampler: no sampler");
    Open(contents);
}

void ChCachedSampler::Open(const std::string& contents) {
    std::string head(kMark, sizeof(kMark));
    const std::uint64_t length = contents.size();
    head.append(reinterpret_cast<const char*>(&length), sizeof(length));
    head += contents;

    // What the file starts with tells whether it is of this class, and for these contents
    std::error_code none;
    const std::uint64_t size = std::filesystem::exists(m_file, none) ? std::filesystem::file_size(m_file) : 0;
    std::string found(std::min<std::uint64_t>(size, head.size()), '\0');
    std::ifstream(m_file, std::ios::binary).read(found.data(), found.size());
    if (size > 0 && found.compare(0, sizeof(kMark), kMark, sizeof(kMark)) != 0)
        throw std::runtime_error("ChCachedSampler: '" + m_file + "' is not a file of kept heights; it is left as it is");

    m_end = size;
    if (found != head) {
        std::filesystem::create_directories(std::filesystem::absolute(m_file).parent_path(), none);
        std::ofstream(m_file, std::ios::binary | std::ios::trunc).write(head.data(), head.size());
        m_end = head.size();
    }

    // Go from record to record. One that the file ends within was not written whole
    m_in.open(m_file, std::ios::binary);
    std::uint64_t at = head.size();
    std::string key(kKeySize, '\0');
    while (at + kKeySize <= m_end && m_in.seekg(at).read(key.data(), kKeySize)) {
        const std::uint64_t next = at + kKeySize + GetNumSamples(key) * sizeof(float);
        if (next > m_end || next == at + kKeySize)
            break;
        m_at.emplace(key, at + kKeySize);
        at = next;
    }
    m_in.clear();
    if (at < m_end)
        std::filesystem::resize_file(m_file, at);
    m_end = at;

    m_out.open(m_file, std::ios::binary | std::ios::app);
    if (!m_in || !m_out)
        throw std::runtime_error("ChCachedSampler: cannot write '" + m_file + "'");
}

size_t ChCachedSampler::GetNumGrids() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_at.size();
}

size_t ChCachedSampler::GetNumNewGrids() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_new;
}

void ChCachedSampler::GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    if (heights.size() <= 1) {  // a point
        m_sampler->GetHeightGrid(grid, heights);
        return;
    }
    const std::string key = MakeKey(grid);
    if (Read(key, heights))
        return;
    m_sampler->GetHeightGrid(grid, heights);  // not under the lock: other threads go on
    Write(key, heights);
}

bool ChCachedSampler::Read(const std::string& key, std::vector<double>& heights) const {
    std::vector<float> kept(heights.size());
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        const auto found = m_at.find(key);
        if (found == m_at.end())
            return false;
        m_in.seekg(found->second).read(reinterpret_cast<char*>(kept.data()), kept.size() * sizeof(float));
        if (!m_in)
            throw std::runtime_error("ChCachedSampler: cannot read '" + m_file + "'");
    }
    std::copy(kept.begin(), kept.end(), heights.begin());
    return true;
}

void ChCachedSampler::Write(const std::string& key, const std::vector<double>& heights) const {
    const std::vector<float> kept(heights.begin(), heights.end());
    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_at.emplace(key, m_end + key.size()).second)
        return;
    m_out.write(key.data(), key.size()).write(reinterpret_cast<const char*>(kept.data()), kept.size() * sizeof(float));
    m_out.flush();  // so that it can be read
    if (!m_out)
        throw std::runtime_error("ChCachedSampler: cannot write '" + m_file + "'");
    m_end += key.size() + kept.size() * sizeof(float);
    ++m_new;
}

}  // namespace planet
}  // namespace chrono
