// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The phone's HD Radio panel reads the "hdr" object of the Android results JSON (android/native/src/results_json.cpp): the station, the alert,
// the HDC codec state, the program that plays, each program's song data and album art, and the station logo. Built on the desktop so the CI
// checks it without an Android build.
#include "../../android/native/src/results_json.h"
#include "dect2/hdr/hdr_names.h"
#include <string>
#include "../common/test_util.h"

using namespace dect2;

static bool has(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

int main() {
    RxTelemetry rx;
    rx.standard = 22;
    HdrTelemetry& t = rx.hdr;
    t.state = 3; t.snrDb = 14.5f; t.band = 1; t.modeName = "MP1";
    t.callSign = "WXYZ-FM"; t.stationName = "WXYZ"; t.slogan = "Hits \"live\""; t.alert = "Tornado warning"; t.alertCategory1 = -1;
    t.hdcFound = false; t.hdcProblem = ""; t.soundProgram = 1;
    HdrProgram a; a.number = 0; a.name = "Main"; a.title = "Song A"; a.artist = "Artist A"; a.onAir = true; a.kbps = 48;
    HdrProgram b; b.number = 1; b.name = "Second"; b.title = "Song B"; b.album = "Album B"; b.xhdrLot = 7; b.artPort = 0x1001; b.logoPort = 0x1002; b.access = 1;
    t.programs = {a, b};
    HdrLotInfo art; art.port = 0x1001; art.lot = 7; art.complete = true; art.version = 3;
    HdrLotInfo logo; logo.port = 0x1002; logo.lot = 9; logo.complete = true; logo.version = 5; logo.mime = hdr::kMimeStationLogo;
    HdrLotInfo partial; partial.port = 0x1003; partial.lot = 11; partial.complete = false;
    t.lots = {partial, logo, art};
    const std::string j = onair::resultsJson(rx, true);
    CHECK(has(j, "\"hdr\":{"), "the hdr object is there");
    CHECK(has(j, "\"callSign\":\"WXYZ-FM\"") && has(j, "\"slogan\":\"Hits \\\"live\\\"\""), "station names, quotes escaped");
    CHECK(has(j, "\"alert\":\"Tornado warning\""), "the alert");
    CHECK(has(j, "\"hdcFound\":false") && has(j, "\"program\":1"), "codec state and the program that plays");
    CHECK(has(j, "\"n\":0,\"name\":\"Main\"") && has(j, "\"title\":\"Song A\",\"artist\":\"Artist A\""), "HD1 with its song");
    CHECK(has(j, "\"n\":1,\"name\":\"Second\"") && has(j, "\"restricted\":true"), "HD2, restricted");
    CHECK(has(j, "\"art\":{\"port\":4097,\"lot\":7,\"version\":3}"), "HD2's album art: the LOT its program data names, on its image port");
    CHECK(has(j, "\"logo\":{\"port\":4098,\"lot\":9,\"version\":5}"), "the playing program's logo service");
    CHECK(has(j, "\"art\":null"), "HD1 names no art");
    CHECK(has(j, "silent: the HDC codec is not installed"), "the Sound card says why it is silent");
    t.hdcFound = true; t.hdcPlaying = true;
    const std::string k = onair::resultsJson(rx, true);
    CHECK(has(k, "HD2 playing") && has(k, "\"hdcPlaying\":true"), "playing");

    // #998: a GSM-R cell and the radio's centre read as frequencies, never as 9.22142e+08
    RxTelemetry g;
    g.standard = 40;
    g.gsmr.centerHz = 922.142e6; g.gsmr.blocks = 3;
    GsmrCell c; c.freqHz = 921.4e6; c.arfcn = 976;
    g.gsmr.cells = {c};
    GsmrCarrierSeen cs; cs.freqHz = 922.1e6; cs.levelDb = -40;
    g.gsmr.carriers = {cs};
    const std::string m = onair::resultsJson(g, true);
    CHECK(!has(m, "e+0"), "no exponent anywhere: %s", m.substr(0, 300).c_str());
    CHECK(has(m, "922.142 MHz") && has(m, "921.400 MHz") && has(m, "922.100 MHz"), "the centre, the cell and the carrier in MHz");
    return testSummary("android_results_hdr");
}
