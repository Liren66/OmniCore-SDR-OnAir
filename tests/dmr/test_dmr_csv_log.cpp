// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The DMR call log as CSV: exact lines, whole-span frequencies, quoting, every finished call once, and the bit error rate against errors put in.
#include "dect2/dmr/dmr_csv.h"
#include "dect2/dmr/dmr_gen.h"
#include "dect2/dmr/dmr_rx.h"
#include "dect2/results/results_io.h"
#include "dect2/voice/voice_monitor.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <set>

using namespace dect2;

static int fails = 0;
#define CHECK(x) do { if (!(x)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)

static constexpr double kHz = 446106250;

// A generator feeding a receiver, 20 ms at a time
struct Air {
    DmrSignal gen;
    std::vector<cf32> buf = std::vector<cf32>(48000);
    explicit Air(const DmrGenConfig& g) : gen(g) {}
    void run(DmrReceiver& rx, int blocks) { for (int i = 0; i < blocks; i++) { gen.generate(buf.data(), buf.size()); rx.feed(buf.data(), buf.size()); } }
    void skip(double toSec) { while (gen.seconds() < toSec) gen.generate(buf.data(), buf.size()); }
};
static void start(DmrReceiver& rx, const DmrGenConfig& g, dmrcsv::Queue* q) {
    rx.setSilent(true);
    rx.setCallQueue(q);
    rx.setChannelHz(kHz);
    rx.configure(g.rate);
}
static int activeCalls(DmrReceiver& rx) {
    DmrTelemetry t;
    int n = 0;
    if (rx.telemetry(t, 0)) for (const DmrCall& c : t.callLog) n += c.active;
    return n;
}
static int lines(const std::filesystem::path& p, int& heads) {
    std::ifstream in(p);
    std::string l; int n = 0;
    for (heads = 0; std::getline(in, l); n++) heads += l.rfind("time_utc,", 0) == 0;
    return n;
}

// every finished call once, with what was sent
static void testAgainstSent() {
    DmrGenConfig g; g.seed = 5; g.snrDb = 60; g.cc = 7;
    Air air(g);
    dmrcsv::Queue q;
    DmrReceiver rx;
    start(rx, g, &q);
    const double began = (double)std::time(nullptr);
    air.run(rx, 1000);
    const auto calls = q.take();
    int matched = 0;
    for (const DmrTruth& t : air.gen.truth()) {
        if (t.kind > 2 || !t.finished || t.startSec < 1.0 || t.endSec > air.gen.seconds() - 1.0) continue;
        int hits = 0;
        for (const DmrCall& c : calls) {
            if (c.kind > 2 || c.slot != t.slot || std::fabs(c.startSec - t.startSec) > 0.5) continue;
            hits++;
            const auto r = dmrcsv::row(c, 0, timefmt::Zone::Utc, false);
            CHECK(r[2] == "446.10625" && r[3] == std::to_string(t.cc) && r[4] == std::to_string(t.slot) && r[5] == dmrcsv::kindName(t.kind));
            CHECK(r[6] == (t.kind == 1 ? "" : std::to_string(t.dst)) && r[7] == std::to_string(t.src) && r[12] == "no");
            CHECK(std::fabs(std::atof(r[9].c_str()) - (t.endSec - t.startSec)) < 0.3);
            CHECK(!r[0].empty() && c.unixSec > began - 2 && c.unixSec < (double)std::time(nullptr) + 1);
        }
        CHECK(hits == 1);
        matched++;
    }
    printf("sent and logged: %d calls\n", matched);
    CHECK(matched >= 3);
}

// a call still going when the receiver stops, restarts or goes away is logged once
static void testStillGoing() {
    DmrGenConfig g; g.seed = 5; g.snrDb = 60;
    for (int how = 0; how < 3; how++) {
        Air air(g);
        dmrcsv::Queue q;
        int active = 0;
        {
            DmrReceiver rx;
            start(rx, g, &q);
            for (int i = 0; i < 500 && !active; i++) { air.run(rx, 1); active = activeCalls(rx); }
            CHECK(active > 0);
            q.take();
            if (how == 0) { rx.finishCalls(); CHECK((int)q.take().size() == active); rx.finishCalls(); rx.reset(); rx.finishCalls(); }
            if (how == 1) { rx.reset(); CHECK((int)q.take().size() == active); rx.reset(); rx.finishCalls(); }
        }
        CHECK((int)q.take().size() == (how == 2 ? active : 0));
    }
}

// ids that only the terminator told come with its service options
static void testEncryptedLateEnd() {
    DmrGenConfig g; g.seed = 5; g.snrDb = 60; g.encrypted = true;
    Air first(g);
    first.skip(12);
    std::vector<double> ends;
    for (const DmrTruth& t : first.gen.truth()) if (t.kind <= 2 && t.finished && t.startSec > 1.0) ends.push_back(t.endSec);
    CHECK(!ends.empty());
    int seen = 0;
    for (size_t k = 0; k < ends.size() && k < 2; k++)
        for (const double lead : {0.25, 0.35, 0.45, 0.55, 0.65}) {
            Air air(g);
            dmrcsv::Queue q;
            DmrReceiver rx;
            start(rx, g, &q);
            air.skip(ends[k] - lead);
            air.run(rx, 40);
            for (const DmrCall& c : q.take()) if (c.kind <= 2 && c.idsKnown) { seen++; CHECK(dmrcsv::row(c, 0, timefmt::Zone::Utc, false)[12] == "yes"); }
        }
    CHECK(seen > 0);
}

// a retune ends the carrier in the voice monitor, although the log reads the frequency too
static void testRetuneMonitor() {
    DmrGenConfig g; g.seed = 5; g.snrDb = 60;
    Air air(g);
    DmrReceiver rx;
    rx.setMuted(true);
    rx.setChannelHz(kHz);
    rx.configure(g.rate);
    voice::Monitor& m = voice::monitor("dmr");
    auto at = [&](double hz) { int n = 0; for (const auto& e : m.calls()) n += std::fabs(e.info.carrierHz - hz) < 100; return n; };
    for (int i = 0; i < 500 && !at(kHz); i++) air.run(rx, 1);
    CHECK(at(kHz) > 0);
    rx.setChannelHz(kHz + 100000);
    for (int i = 0; i < 500 && !at(kHz + 100000); i++) air.run(rx, 1);
    CHECK(at(kHz + 100000) > 0 && at(kHz) == 0);
}

// the list keeps as many calls as asked for
static void testListLimit() {
    DmrGenConfig g; g.seed = 5; g.snrDb = 60;
    for (const int keep : {100, 2000}) {
        dmrCallLimit() = keep;
        std::vector<DmrCall> old(2500);
        for (size_t i = 0; i < old.size(); i++) { old[i].src = (uint32_t)i + 1; old[i].idsKnown = true; }
        Air air(g);
        dmrcsv::Queue q;
        DmrReceiver rx;
        start(rx, g, &q);
        CHECK(rx.loadResults(results::pack(0.0, old, std::vector<DmrMessage>(), (uint64_t)old.size())));
        int added = 0;
        for (int i = 0; i < 40 && !added; i++) { air.run(rx, 25); added = (int)q.take().size(); }
        CHECK(added > 0);
        DmrTelemetry t;
        CHECK(rx.telemetry(t, 0) && (int)t.callLog.size() == keep && t.callLog.front().src > 2500u - (unsigned)keep);
    }
    dmrCallLimit() = 100;
}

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
    // "no" only once the service options were heard
    DmrCall h; h.kind = 0;
    CHECK(dmrcsv::row(h, 0, z, false)[12].empty());
    h.idsKnown = true;
    CHECK(dmrcsv::row(h, 0, z, false)[12] == "no");
    CHECK(dmrcsv::line({"a\r\nb", "c,d", "e\"f", "g"}) == "\"a\r\nb\",\"c,d\",\"e\"\"f\",g\r\n");
    DmrCall br = c; br.alias = "one\r\ntwo"; br.note = "a\nb";
    const std::string one = dmrcsv::line(dmrcsv::row(br, 0, z, false));
    CHECK(one.find('\n') == one.size() - 1 && one.find('\r') == one.size() - 2);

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
    int heads = 0;
    CHECK(lines(dir / "calls-2026-12-31.csv", heads) == 3 && heads == 1);
    // the next start appends without a second header; the next day has its own file with one
    dmrcsv::File next; next.setBase((dir / "calls.csv").string());
    DmrCall later = other; later.unixSec += 60;
    CHECK(next.append(later, 0, z, false, {}, err));
    CHECK(lines(dir / "calls-2026-12-31.csv", heads) == 4 && heads == 1);
    later.unixSec += 86400;
    CHECK(next.append(later, 0, z, false, {}, err));
    CHECK(lines(dir / "calls-2027-01-01.csv", heads) == 2 && heads == 1);
    dmrcsv::File nf; nf.setBase((dir / "calls-2026-12-31.csv" / "no.csv").string());   // below a file: cannot be written
    CHECK(!nf.append(c, 0, z, false, {}, err) && !err.empty());
    std::filesystem::remove_all(dir);

    // a generated signal with bit errors put into the vocoder frames and the rest of every burst
    for (const double p : {0.0, 0.01, 0.03}) {
        DmrGenConfig g; g.seed = 5; g.snrDb = 60; g.bitErrorRate = p; g.testBasic = 0;   // clear voice made of real code words
        Air air(g);
        dmrcsv::Queue q;
        DmrReceiver rx;
        start(rx, g, &q);
        air.run(rx, 600);
        rx.finishCalls();
        const auto calls = q.take();
        long long err_ = 0, bits = 0; int voice = 0;
        std::set<std::string> seen;
        for (const DmrCall& k : calls) {
            if (k.kind <= 2) { voice++; err_ += k.bitErrors; bits += k.bitsChecked; CHECK(k.freqHz == kHz && k.unixSec > 0 && !k.active); }
            seen.insert(std::to_string(k.kind) + "/" + std::to_string(k.slot) + "/" + std::to_string(k.startSec));
        }
        const double ber = bits ? (double)err_ / bits : -1;
        printf("put in %.3f: calls %zu voice %d, reported %.4f over %lld bits\n", p, calls.size(), voice, ber, bits);
        CHECK(voice > 0 && seen.size() == calls.size());
        if (p == 0) CHECK(ber >= 0 && ber < 0.001);
        else CHECK(ber > 0.6 * p && ber < 1.4 * p);
    }
    testAgainstSent();
    testStillGoing();
    testEncryptedLateEnd();
    testListLimit();
    testRetuneMonitor();
    printf("%s\n", fails ? "FAILED" : "all passed");
    return fails ? 1 : 0;
}
