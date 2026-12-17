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

#ifndef CH_TERRAIN_FILE_ENTRY_H
#define CH_TERRAIN_FILE_ENTRY_H

#include <string>
#include <vector>

#include "chrono_thirdparty/rapidjson/document.h"

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Reads the members of one entry of a terrain file. Ask for every member the entry may have, then call Finish: it reports
/// a member nobody asked for, so that a misspelled name is an error and does not leave a default in place unnoticed.
/// Values are read as double, int, bool, std::string or std::vector<double>. All errors are std::invalid_argument and name
/// the entry.
class CH_PLANET_API ChTerrainFileEntry {
  public:
    /// `label` names the entry in messages. Throws if `json` is not an object.
    ChTerrainFileEntry(const rapidjson::Value& json, const std::string& label);

    /// Overwrite `value` with a member, if the entry has it. Returns whether it has. Throws if it is of another type.
    template <class T>
    bool Optional(const std::string& name, T& value) {
        const rapidjson::Value* member = Find(name);
        if (member)
            Convert(*member, name, value);
        return member != nullptr;
    }

    /// A member that must be there.
    template <class T>
    T Required(const std::string& name) {
        T value{};
        Convert(RequiredEntry(name), name, value);
        return value;
    }

    /// A member as the file has it, or null if there is none: an entry of its own.
    const rapidjson::Value* Find(const std::string& name);
    /// The same for one that must be there.
    const rapidjson::Value& RequiredEntry(const std::string& name);
    /// The same for a list. Throws if it is something else.
    const rapidjson::Value& RequiredList(const std::string& name);

    /// Throws if the entry has a member that was not asked for, except "Type".
    void Finish() const;

    /// Throw std::invalid_argument with a message about the entry.
    [[noreturn]] void Fail(const std::string& message) const;

    const std::string& GetLabel() const { return m_label; }

  private:
    void Convert(const rapidjson::Value& member, const std::string& name, double& value) const;
    void Convert(const rapidjson::Value& member, const std::string& name, int& value) const;
    void Convert(const rapidjson::Value& member, const std::string& name, bool& value) const;
    void Convert(const rapidjson::Value& member, const std::string& name, std::string& value) const;
    void Convert(const rapidjson::Value& member, const std::string& name, std::vector<double>& value) const;
    /// Throws, if a member is not what it should be.
    void Expect(bool is, const std::string& name, const char* expected) const;

    const rapidjson::Value& m_json;
    std::string m_label;
    std::vector<std::string> m_asked;  ///< the names asked for so far
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
