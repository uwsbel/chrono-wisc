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
#include <filesystem>
#include <iostream>
#include <stdexcept>

#include "chrono_planet/dem/ChDemCatalog.h"

#ifdef _WIN32
    #include <process.h>
#else
    #include <unistd.h>
#endif

namespace chrono {
namespace planet {

namespace {

int ProcessId() {
#ifdef _WIN32
    return _getpid();
#else
    return getpid();
#endif
}

}  // namespace

void ChDemCatalog::Add(const ChDemEntry& entry) {
    const auto same = std::find_if(m_entries.begin(), m_entries.end(), [&](const ChDemEntry& other) { return other.name == entry.name; });
    if (same != m_entries.end())
        *same = entry;
    else
        m_entries.push_back(entry);
}

const ChDemEntry& ChDemCatalog::GetEntry(const std::string& name) const {
    std::string known;
    for (const ChDemEntry& entry : m_entries) {
        if (entry.name == name)
            return entry;
        known += (known.empty() ? "" : ", ") + entry.name;
    }
    throw std::invalid_argument("ChDemCatalog: no elevation model named '" + name + "' (known: " + known + ")");
}

bool ChDemCatalog::IsAvailable(const std::string& name) const {
    return std::filesystem::exists(GetSource(name).path);
}

ChGeoTiffSource ChDemCatalog::GetSource(const std::string& name) const {
    const ChDemEntry& entry = GetEntry(name);
    ChGeoTiffSource source;
    source.path = (std::filesystem::path(m_directory) / entry.file).string();
    source.overlay = entry.overlay;
    source.feather_m = entry.feather_m;
    source.resolution_m = entry.resolution_m;
    return source;
}

ChGeoTiffSource ChDemCatalog::Fetch(const std::string& name) const {
    const ChGeoTiffSource source = GetSource(name);
    if (IsAvailable(name))
        return source;
    const ChDemEntry& entry = GetEntry(name);
    if (!entry.download)
        throw std::runtime_error("ChDemCatalog: elevation model '" + name + "' (" + entry.description + ") not found at " + source.path);
    std::cout << "Downloading elevation model '" << name << "' (" << entry.description << ")" << std::endl;

    // Under a name of its own until it is whole, also if another program downloads the same
    const std::filesystem::path path(source.path);
    const std::filesystem::path part = path.parent_path() / ("part-" + std::to_string(ProcessId()) + "-" + path.filename().string());
    try {
        if (path.has_parent_path())
            std::filesystem::create_directories(path.parent_path());
        entry.download(part.string());
        std::filesystem::rename(part, path);
    } catch (...) {
        std::error_code ignored;
        std::filesystem::remove(part, ignored);
        throw;
    }
    return source;
}

}  // namespace planet
}  // namespace chrono
