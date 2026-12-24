// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A radio's own settings (DeviceInfo::settings) over the remote-control API (#1021): onair-server writes GET /api/v1/radio with it and
// checks what POST /api/v1/radio brings; OnAir SDR as its client reads the same text back into the rows it draws for a radio of its own.
#pragma once
#include "dect2/source/source.h"
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace dect2 {

using RadioValues = std::map<std::string, std::string>;   // key -> value, as TuneSettings::radio

inline const char* radioBiasKey() { return "bias_tee"; }   // TuneSettings::biasTee, beside the settings of the list

// A value as the driver reads it ("1" / "0" for a switch, a listed choice, a number inside the range). False: err says what is wrong.
// Also the settings that OnAir adds to every radio and that are in no driver's list: the converter in front of it (conv, conv.lo, ...) and
// "decim". An empty value goes back to the default. A password (RadioSetting::secret) is refused: it is set where the radio is.
struct RadioChange { std::string key, value; bool restart = false; };
bool checkRadioSetting(const DeviceInfo& d, const std::string& key, const std::string& value, RadioChange& out, std::string& err);

bool knownRadioKey(const std::vector<RadioSetting>& settings, const std::string& key);   // in the list, or one of those extra ones

struct RadioInfo {
    bool valid = false;
    int deviceIndex = -1;
    std::string device;                              // the radio in use
    bool hasBiasTee = false, biasTee = false;
    std::vector<RadioSetting> settings;
    RadioValues values;                              // what is not at its default (the converter and "decim" too); a password's value never goes over
    std::vector<std::pair<int, std::string>> devices;   // the radios and other sources to choose from
};
std::string radioInfoJson(const RadioInfo& r, uint64_t seq);
bool parseRadioInfo(const std::string& json, RadioInfo& out);

}   // namespace dect2
