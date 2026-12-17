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

#include <filesystem>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>

#include <cpl_conv.h>
#include <cpl_error.h>
#include <cpl_string.h>
#include <gdal_priv.h>
#include <gdal_utils.h>

#include "chrono_planet/dem/RasterDownload.h"

namespace chrono {
namespace planet {

namespace {

using Dataset = std::unique_ptr<GDALDataset, decltype(&GDALClose)>;

// False if it fails, with the reason in GDAL's last error.
bool Translate(const std::string& url, const std::vector<std::string>& options, const std::string& path) {
    const Dataset source(GDALDataset::Open(("/vsicurl/" + url).c_str(), GDAL_OF_RASTER | GDAL_OF_VERBOSE_ERROR), GDALClose);
    if (!source)
        return false;
    CPLStringList arguments;
    for (const char* argument : {"-of", "GTiff", "-co", "COMPRESS=DEFLATE", "-co", "TILED=YES"})
        arguments.AddString(argument);
    for (const std::string& option : options)
        arguments.AddString(option.c_str());
    const std::unique_ptr<GDALTranslateOptions, decltype(&GDALTranslateOptionsFree)> parsed(GDALTranslateOptionsNew(arguments.List(), nullptr), GDALTranslateOptionsFree);
    if (!parsed)
        return false;
    GDALTranslateOptionsSetProgress(parsed.get(), GDALTermProgress, nullptr);
    Dataset result(GDALDataset::FromHandle(GDALTranslate(path.c_str(), GDALDataset::ToHandle(source.get()), parsed.get(), nullptr)), GDALClose);
    const bool made = result != nullptr;
    result.reset();  // writes what is still in memory
    return made && CPLGetLastErrorType() < CE_Failure;
}

}  // namespace

void DownloadRaster(const std::string& url, const std::vector<std::string>& options, const std::string& path) {
    std::cout << "Downloading " << std::filesystem::path(path).filename().string() << " from " << url << std::endl;
    GDALAllRegister();
    const char* const settings[][2] = {
        {"GDAL_DISABLE_READDIR_ON_OPEN", "EMPTY_DIR"},  // some servers take minutes to list a directory
        {"GTIFF_DIRECT_IO", "YES"},                     // reads a window of an uncompressed file without the rest of its rows
        // Servers drop a connection now and then, which GDAL does not retry after by itself
        {"GDAL_HTTP_MAX_RETRY", "6"},
        {"GDAL_HTTP_RETRY_DELAY", "1"},
        {"GDAL_HTTP_RETRY_CODES", "ALL"},
    };
    for (const auto& setting : settings)
        CPLSetThreadLocalConfigOption(setting[0], setting[1]);

    // Under a name of its own until it is whole, also if another program downloads the same
    const std::filesystem::path whole(path);
    const std::filesystem::path part = whole.parent_path() / ("part-" + std::to_string(std::random_device()()) + "-" + whole.filename().string());
    std::error_code failed;
    if (whole.has_parent_path())
        std::filesystem::create_directories(whole.parent_path(), failed);
    CPLErrorReset();
    const bool made = Translate(url, options, part.string());
    const std::string reason = CPLGetLastErrorMsg();
    for (const auto& setting : settings)
        CPLSetThreadLocalConfigOption(setting[0], nullptr);
    if (made)
        std::filesystem::rename(part, whole, failed);
    if (!made || failed) {
        std::error_code ignored;
        std::filesystem::remove(part, ignored);
        throw std::runtime_error("cannot download " + url + ": " + (made ? failed.message() : reason));
    }
}

}  // namespace planet
}  // namespace chrono
