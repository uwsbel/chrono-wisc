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

#include <memory>
#include <stdexcept>

#include <cpl_conv.h>
#include <cpl_error.h>
#include <cpl_string.h>
#include <gdal_priv.h>
#include <gdal_utils.h>

#include "chrono_planet/dem/ChRasterDownload.h"

namespace chrono {
namespace planet {

namespace {

// Sets a GDAL option on this thread for as long as it lives.
class ScopedOption {
  public:
    ScopedOption(const char* name, const char* value) : m_name(name) {
        if (const char* old = CPLGetThreadLocalConfigOption(name, nullptr))
            m_old = std::make_unique<std::string>(old);
        CPLSetThreadLocalConfigOption(name, value);
    }
    ~ScopedOption() { CPLSetThreadLocalConfigOption(m_name, m_old ? m_old->c_str() : nullptr); }
    ScopedOption(const ScopedOption&) = delete;
    ScopedOption& operator=(const ScopedOption&) = delete;

  private:
    const char* m_name;
    std::unique_ptr<std::string> m_old;
};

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
    const std::unique_ptr<GDALTranslateOptions, decltype(&GDALTranslateOptionsFree)> translation(GDALTranslateOptionsNew(arguments.List(), nullptr),
                                                                                                GDALTranslateOptionsFree);
    if (!translation)
        return false;
    GDALTranslateOptionsSetProgress(translation.get(), GDALTermProgress, nullptr);

    Dataset result(GDALDataset::FromHandle(GDALTranslate(path.c_str(), GDALDataset::ToHandle(source.get()), translation.get(), nullptr)), GDALClose);
    const bool made = result != nullptr;
    result.reset();  // writes what is still in memory
    return made && CPLGetLastErrorType() < CE_Failure;
}

}  // namespace

void ChRasterDownload::operator()(const std::string& path) const {
    GDALAllRegister();
    const ScopedOption no_listing("GDAL_DISABLE_READDIR_ON_OPEN", "EMPTY_DIR");  // some servers take minutes to list a directory
    const ScopedOption direct("GTIFF_DIRECT_IO", "YES");  // of an uncompressed GeoTIFF, reads a window without the rest of its rows
    // Servers drop a connection now and then, which GDAL does not count among the errors to retry after by itself
    const ScopedOption retries("GDAL_HTTP_MAX_RETRY", "6");
    const ScopedOption delay("GDAL_HTTP_RETRY_DELAY", "1");
    const ScopedOption codes("GDAL_HTTP_RETRY_CODES", "ALL");

    CPLErrorReset();
    if (!Translate(m_url, m_options, path))
        throw std::runtime_error("cannot download " + m_url + ": " + CPLGetLastErrorMsg());
}

}  // namespace planet
}  // namespace chrono
