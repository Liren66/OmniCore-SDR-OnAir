// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The DMR call log as CSV: exact lines, whole-span frequencies, quoting, every finished call once, and the bit error rate against errors put in.
#include "dect2/dmr/dmr_csv.h"
#include "dect2/dmr/dmr_gen.h"
#include "dect2/dmr/dmr_rx.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <set>

using namespace dect2;

static int fails = 0;
#define CHECK(x) do { if (!(x)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)

int main() {
    const auto z = timefmt::Zone::Utc;
    DmrCall c;
    c.slot = 2; c.cc = 7; c.kind = 0; c.src = 2601234; c.dst = 91; c.idsKnown = true; c.terminated = true;
    c.startSec = 3; c.endSec = 7.5; c.unixSec = 1798725600; c.voiceFrames = 225; c.fecErrors = 4; c.bitErrors = 30; c.bitsChecked = 2000;
    c.alias = "=1+1, \"x\""; c.system = kTrunkCapPlus; c.freqHz = 446106250;
    std::string got = dmrcsv::line(dmrcsv::row(c, 0, z, false));
    const std::string want = "2026-12-31T14:00:00Z,2026-12-31 14:00:00,446.10625,7,2,Group voice,91,2601234,\"'=1+1, \"\"x\"\"\",4.5,1.50,Capacity Plus,no,2601234,91,,3.0,225,4,\r\n";
    if (got != want) printf("got  %s", got.c_str());
    CHECK(got == want);
    // whole span: a call carries its carrier's frequency; one without takes the caller's
    DmrCall d = c; d.freqHz = 438512500; d.carrierId = 1;
    CHECK(dmrcsv::row(d, 1.0, z, false)[2] == "438.51250");
    d.freqHz = 0;
    CHECK(dmrcsv::row(d, 439.0, z, false)[2] == "439.00000");
    // nothing known stays empty, and formulas from radios or lists are disarmed
    DmrCall e; e.kind = 1; e.privacy = true;
    const auto r = dmrcsv::row(e, 0, z, false);
    CHECK(r[0].empty() && r[2].empty() && r[3].empty() && r[6].empty() && r[7].empty() && r[10].empty() && r[11].empty() && r[12] == "yes");
    for (const char* bad : {"+x", "-x", "@x", "=x"}) CHECK(dmrcsv::safeText(bad) == "'" + std::string(bad));

    // the daily file: header once; a repeated terminator of the same call is not a second row
    const std::filesystem::path dir = std::filesystem::temp_directory_path() / "onair_dmr_csv_test";
    std::filesystem::remove_all(dir);
    dmrcsv::File f; f.setBase((dir / "calls.csv").string());
    std::string err;
    CHECK(f.append(c, 0, z, false, {}, err));
    DmrCall rep = c; rep.voiceFrames = 0; rep.unixSec = c.unixSec + 6; rep.endSec = rep.startSec;
    CHECK(f.append(rep, 0, z, false, {}, err));
    DmrCall other = c; other.unixSec += 60; other.src = 5;
    CHECK(f.append(other, 0, z, false, {}, err));
    {
        std::ifstream in(dir / "calls-2026-12-31.csv");
        std::string l; int n = 0, heads = 0;
        while (std::getline(in, l)) { n++; heads += l.rfind("time_utc,", 0) == 0; }
        CHECK(n == 3 && heads == 1);
    }
    dmrcsv::File nf; nf.setBase((dir / "calls-2026-12-31.csv" / "no.csv").string());   // below a file: cannot be written
    CHECK(!nf.append(c, 0, z, false, {}, err) && !err.empty());
    std::filesystem::remove_all(dir);

    // a generated signal with bit errors put into the vocoder frames and the rest of every burst
    for (const double p : {0.0, 0.01, 0.03}) {
        DmrGenConfig g; g.seed = 5; g.snrDb = 60; g.bitErrorRate = p;
        DmrSignal gen(g);
        dmrcsv::Queue q;
        DmrReceiver rx;
        rx.setSilent(true);
        rx.setCallQueue(&q);
        rx.setChannelHz(446106250);
        rx.configure(g.rate);
        std::vector<cf32> buf(48000);
        for (int i = 0; i < 600; i++) { gen.generate(buf.data(), buf.size()); rx.feed(buf.data(), buf.size()); }
        rx.finishCalls();
        const auto calls = q.take();
        long long err_ = 0, bits = 0; int voice = 0;
        std::set<std::string> seen;
        for (const DmrCall& k : calls) {
            if (k.kind <= 2) { voice++; err_ += k.bitErrors; bits += k.bitsChecked; CHECK(k.freqHz == 446106250 && k.unixSec > 0 && !k.active); }
            seen.insert(std::to_string(k.kind) + "/" + std::to_string(k.slot) + "/" + std::to_string(k.startSec));
        }
        const double ber = bits ? (double)err_ / bits : -1;
        printf("put in %.3f: calls %zu voice %d, reported %.4f over %lld bits\n", p, calls.size(), voice, ber, bits);
        CHECK(voice > 0 && seen.size() == calls.size());
        if (p == 0) CHECK(ber >= 0 && ber < 0.001);
        else CHECK(ber > 0.6 * p && ber < 1.4 * p);
        // once: a restart and a retune add nothing
        rx.reset(); rx.finishCalls();
        CHECK(q.take().empty());
    }
    printf("%s\n", fails ? "FAILED" : "all passed");
    return fails ? 1 : 0;
}
