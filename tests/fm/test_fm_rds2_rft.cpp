// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RDS2 file transfer (the station logo) and tunnelled groups: the groups alone, with lost and damaged pieces, and the whole way from the FM transmitter to the
// FM receiver.
#include "dect2/fm/fm_gen.h"
#include "dect2/fm/fm_rx.h"
#include "dect2/fm/fm_tel.h"
#include "dect2/fm/rds2_rft.h"
#include <algorithm>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static std::vector<uint8_t> file(size_t n) {
    std::mt19937 rng((unsigned)n);
    std::vector<uint8_t> v(n);
    for (auto& b : v) b = (uint8_t)rng();
    return v;
}
static bool isData(const uint16_t b[4]) { return (b[0] >> 12) == 2; }

int main() {
    // every size class of the checksums, whole
    for (size_t n : {(size_t)1, (size_t)5, (size_t)81, (size_t)4096, (size_t)41000, (size_t)90001, kRds2MaxFile}) {
        const auto d = file(n);
        Rds2FileSender s(d, 3, 7, 2);
        Rds2Receiver r;
        size_t g = 0;
        for (; g < 200000 && (r.files().empty() || !r.files()[0].data); g += 50)
            for (int i = 0; i < 50; i++) { uint16_t b[4]; s.next(b); r.group(b); }
        const auto f = r.files();
        CHECK(f.size() == 1 && f[0].data && *f[0].data == d && f[0].pipe == 3 && f[0].id == 7 && f[0].version == 2 && f[0].crc, "a file of %zu bytes after %zu groups", n, g);
        CHECK(r.applications().size() == 1 && r.applications()[0] == std::make_pair(3, kRds2AidRft), "the application is listed");
    }
    {   // one group in four lost, and one piece damaged on its first pass: the checksum finds it
        const auto d = file(3000);
        Rds2FileSender s(d);
        Rds2Receiver r;
        std::mt19937 rng(4);
        bool hurt = false;
        for (int i = 0; i < 6000; i++) {
            uint16_t b[4]; s.next(b);
            if (isData(b) && !hurt && i > 100) { b[2] ^= 0x10; hurt = true; }
            else if (rng() % 4 == 0) continue;
            r.group(b);
            for (const auto& f : r.files()) if (f.data) CHECK(*f.data == d, "a damaged file was shown");
        }
        const auto f = r.files();
        CHECK(f.size() == 1 && f[0].data && *f[0].data == d && f[0].serial == 1, "the file comes through losses, once");
    }
    {   // an encoder without checksums that turns the toggle bit at every pass; then new contents under a new version
        Rds2Receiver r;
        std::vector<uint8_t> d = file(200);
        for (int pass = 0; pass < 4; pass++) {
            if (pass == 2) d = file(200 + 1);
            const int ver = pass / 2;
            for (int twice = 0; twice < 2; twice++) { const uint16_t m[4] = {0x8000, 0xFF7F, (uint16_t)(ver << 8), (uint16_t)d.size()}; r.group(m); }
            for (size_t at = 0; at < (d.size() + 4) / 5; at++) {
                auto v = [&](size_t i) { return at * 5 + i < d.size() ? d[at * 5 + i] : 0; };
                const uint16_t b[4] = {(uint16_t)(0x2000 | (pass & 1) << 7), (uint16_t)(at << 8 | v(0)), (uint16_t)(v(1) << 8 | v(2)), (uint16_t)(v(3) << 8 | v(4))};
                r.group(b);
            }
            const auto f = r.files();
            CHECK(f.size() == 1 && f[0].data && *f[0].data == d && f[0].serial == (uint64_t)(ver + 1), "pass %d without checksums", pass);
        }
    }
    {   // groups that are not a file: tunnelled ones go back to the caller, random ones never make a file
        Rds2Receiver r;
        const uint16_t t[4] = {0, 0x0408, 0xCDCD, 0x4142};
        CHECK(!r.group(t), "a tunnelled group");
        std::mt19937 rng(9);
        for (int i = 0; i < 200000; i++) { uint16_t b[4]; for (auto& x : b) x = (uint16_t)rng(); r.group(b); }
        for (const auto& f : r.files()) CHECK(!f.data, "a file out of noise");
    }
    for (double cnr : {45.0, 25.0}) {   // on the air: the logo, the name and the text over the three subcarriers, and the ordinary RDS unharmed
        FmGenConfig c;
        c.rate = 1e6; c.cnrDb = cnr; c.ps = "ONAIRFM "; c.rt = "RDS2 test"; c.pi = 0x2A21;   // a PI that looks like an RDS2 header
        c.rds2 = true; c.logo = file(600);
        FmGenerator gen(c);
        FmReceiver rx;
        rx.setSilent(true);
        rx.configure(c.rate);
        std::vector<cf32> buf;
        FmTelemetry t, last;
        uint64_t seq = 0;
        double at = 0;
        for (; at < 30; at += 0.1) {
            buf.clear();
            gen.generate((size_t)(c.rate / 10), buf);
            rx.feed(buf.data(), buf.size());
            if (rx.telemetry(t, seq)) { seq = t.seq; last = t; }
            if (!last.sub.files.empty() && last.sub.files[0].data && last.sub.rds2[0].rt == "RDS2 test" && last.sub.rds2[0].ps == "ONAIRFM ") break;
        }
        const auto& s = last.sub;
        printf("CNR %.0f dB: %.1f s, streams %.0f / %.0f / %.0f %%, files %zu, name '%s' text '%s'\n", cnr, at, s.rds2[0].okPct, s.rds2[1].okPct, s.rds2[2].okPct, s.files.size(),
               s.rds2[0].ps.c_str(), s.rds2[0].rt.c_str());
        CHECK(s.files.size() == 1 && s.files[0].data && *s.files[0].data == c.logo, "the logo arrives at %.0f dB", cnr);
        CHECK(s.rds2[0].ps == "ONAIRFM " && s.rds2[0].rt == "RDS2 test", "the tunnelled name and text at %.0f dB", cnr);
        CHECK(s.rds2[1].ps.empty() && s.rds2[1].rt.empty(), "logo pieces are not read as text");
        CHECK(last.psName == "ONAIRFM " && last.piCode == 0x2A21, "the ordinary RDS: '%s' %04X", last.psName.c_str(), last.piCode);
    }
    printf(fails ? "%d failure(s)\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
