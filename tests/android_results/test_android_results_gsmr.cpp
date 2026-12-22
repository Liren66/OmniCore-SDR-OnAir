// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #999: the phone's GSM-R Cells table (android/native/src/results_json.cpp). BSIC as NCC-BCC like the desktop (no separate NCC, BCC and Fn
// columns), MCC and MNC, and a hidden Details column with the carriers of SI 1 and the neighbour lists of SI 2 / 2bis / 2ter that the app shows
// when the row is tapped. Built on the desktop so the CI checks it without an Android build.
#include "../../android/native/src/results_json.h"
#include <string>
#include "../common/test_util.h"

using namespace dect2;

static bool has(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

int main() {
    RxTelemetry rx;
    rx.standard = 40;
    GsmrCell c;
    c.freqHz = 921.4e6; c.arfcn = 976; c.railway = true;
    c.bsic = 29; c.ncc = 3; c.bcc = 5; c.fn = 1234567;
    c.hasLai = true; c.mcc = 228; c.mnc = 6; c.mncDigits = 2; c.lac = 1234; c.op = "SBB";
    c.hasSi3 = true; c.cellId = 5678;
    c.hasSi1 = true; c.cellAlloc = {976, 980};
    c.hasSi2 = true; c.neigh = {955, 961, 970};
    c.neighBis = {512};
    c.levelDb = -41.5f; c.snrDb = 22;
    GsmrCell bare;
    bare.freqHz = 923.0e6; bare.arfcn = 985; bare.bsic = 7; bare.ncc = 0; bare.bcc = 7;
    rx.gsmr.cells = {c, bare};
    const std::string j = onair::resultsJson(rx, true);
    CHECK(has(j, "\"cols\":[\"Freq\",\"ARFCN\",\"BSIC\",\"MCC\",\"MNC\",\"Op\",\"LAC\",\"Cell ID\",\"Level dB\",\"Details\"]"), "the Cells columns: %s", j.substr(0, 600).c_str());
    CHECK(!has(j, "\"Ncc\"") && !has(j, "\"Bcc\"") && !has(j, "\"Fn\""), "no separate NCC, BCC or Fn column");
    CHECK(has(j, "[\"921.400 MHz\",\"976\",\"3-5\",\"228\",\"06\",\"SBB\",\"1234\",\"5678\",\"-41.5\","), "the row: BSIC as NCC-BCC, MNC with its two digits");
    CHECK(has(j, "SI 1, cell carriers (ARFCN): 976, 980"), "SI 1 carriers in the details");
    CHECK(has(j, "SI 2, neighbour cells (ARFCN): 955, 961, 970"), "SI 2 neighbours in the details");
    CHECK(has(j, "SI 2bis, more neighbours (ARFCN): 512"), "SI 2bis neighbours in the details");
    CHECK(has(j, "Frame number 1234567: the cell's TDMA frame counter"), "the frame number explained");
    CHECK(has(j, "MCC 228, MNC 06 (SBB), LAC 1234"), "the network in the details");
    CHECK(has(j, "[\"923.000 MHz\",\"985\",\"0-7\",\"\",\"\",\"\",\"\",\"\",\"\",") && has(j, "SI 1, cell carriers (ARFCN): not received yet"),
          "a cell whose system information has not come in yet");
    rx.gsmr.cells[0].mncDigits = 3; rx.gsmr.cells[0].mnc = 30;
    CHECK(has(onair::resultsJson(rx, true), "\"228\",\"030\""), "a three-digit MNC keeps its leading zero");
    return testSummary("android_results_gsmr");
}
