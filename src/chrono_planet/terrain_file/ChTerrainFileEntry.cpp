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
#include <stdexcept>

#include "chrono_planet/terrain_file/ChTerrainFileEntry.h"

namespace chrono {
namespace planet {

using rapidjson::Value;

ChTerrainFileEntry::ChTerrainFileEntry(const Value& json, const std::string& label) : m_json(json), m_label(label) {
    if (!json.IsObject())
        Fail("must be an object");
}

const Value* ChTerrainFileEntry::Find(const std::string& name) {
    m_asked.push_back(name);
    const auto member = m_json.FindMember(name.c_str());
    return member == m_json.MemberEnd() ? nullptr : &member->value;
}

const Value& ChTerrainFileEntry::RequiredEntry(const std::string& name) {
    const Value* member = Find(name);
    if (!member)
        Fail("\"" + name + "\" is missing");
    return *member;
}

const Value& ChTerrainFileEntry::RequiredList(const std::string& name) {
    const Value& member = RequiredEntry(name);
    Expect(member.IsArray(), name, "a list");
    return member;
}

void ChTerrainFileEntry::Finish() const {
    for (const auto& member : m_json.GetObject()) {
        const std::string name = member.name.GetString();
        if (name != "Type" && std::find(m_asked.begin(), m_asked.end(), name) == m_asked.end())
            Fail("unknown entry \"" + name + "\"");
    }
}

void ChTerrainFileEntry::Fail(const std::string& message) const {
    throw std::invalid_argument("Planet terrain file: " + m_label + ": " + message);
}

void ChTerrainFileEntry::Expect(bool is, const std::string& name, const char* expected) const {
    if (!is)
        Fail("\"" + name + "\" must be " + expected);
}

void ChTerrainFileEntry::Convert(const Value& member, const std::string& name, double& value) const {
    Expect(member.IsNumber(), name, "a number");
    value = member.GetDouble();
}

void ChTerrainFileEntry::Convert(const Value& member, const std::string& name, int& value) const {
    Expect(member.IsInt(), name, "a whole number");
    value = member.GetInt();
}

void ChTerrainFileEntry::Convert(const Value& member, const std::string& name, bool& value) const {
    Expect(member.IsBool(), name, "true or false");
    value = member.GetBool();
}

void ChTerrainFileEntry::Convert(const Value& member, const std::string& name, std::string& value) const {
    Expect(member.IsString(), name, "a string");
    value = member.GetString();
}

void ChTerrainFileEntry::Convert(const Value& member, const std::string& name, std::vector<double>& value) const {
    Expect(member.IsArray(), name, "a list of numbers");
    value.clear();
    for (const Value& item : member.GetArray()) {
        Expect(item.IsNumber(), name, "a list of numbers");
        value.push_back(item.GetDouble());
    }
}

}  // namespace planet
}  // namespace chrono
