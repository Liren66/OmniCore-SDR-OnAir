// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Long selective calls (#1097): a radio that sends 500 ms of bare carrier and then two ZVEI1 telegrams without a gap, with group tones and repeat
// tones, on an FM channel with noise; the same for every tone plan, with tones 5 % short and long and transmitters a few Hz off; calls of more than
// 12 tones; no calls out of speech and noise.
#include "dect2/tones/seq_decoder.h"
#include "dect2/tones/tones_gen.h"
#include "dect2/tones/tones_proto.h"
#include "dect2/tones/tones_rx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static const tones::SeqSet& plan(const char* id) {
    for (int i = 0; i < tones::kSeqSetN; i++) if (!std::strcmp(tones::kSeqSets[i].id, id)) return tones::kSeqSets[i];
    return tones::kSeqSets[0];
}
// the tones as sent ("020E02"), one after the other with no gap
static void send(ToneScene& s, const char* id, const std::string& sent, double t, double ms, double offHz, double amp) {
    for (char c : sent) { s.tone(tones::seqToneHz(plan(id), c) + offHz, t, ms / 1000, amp); t += ms / 1000; }
}
static std::string seqEvents(const TonesTelemetry& t) {
    std::string o;
    for (const auto& e : t.events) if (e.kind == TkSeq) o += (o.empty() ? "" : "|") + e.text;
    return o;
}
static TonesTelemetry runFm(const ToneScene& s, double snrDb, uint32_t seed) {
    const std::vector<cf32> iq = toneSceneFm(s, 1e6, -50000.0, snrDb, seed);
    TonesReceiver rx;
    rx.configure(1e6);
    rx.setSignalOffset(-50000.0);
    for (size_t i = 0; i < iq.size(); i += 50000) rx.feed(iq.data() + i, std::min<size_t>(50000, iq.size() - i));
    TonesTelemetry t;
    rx.telemetry(t, 0);
    return t;
}
// carrier alone for 0.5 s, the call, the carrier for another second
static void fm(const char* id, const std::string& sent, const std::string& digits, double ms, double offHz, double snrDb, uint32_t seed) {
    ToneScene s(48000, seed);
    send(s, id, sent, 0.5, ms, offHz, 0.5);
    s.pad(s.seconds() + 1.0);
    const TonesTelemetry t = runFm(s, snrDb, seed);
    CHECK(seqEvents(t) == digits, "%s %s, %.1f ms, %+.0f Hz, snr %.0f: read '%s'", id, sent.c_str(), ms, offHz, snrDb, seqEvents(t).c_str());
}
static std::vector<SeqCall> runAudio(const ToneScene& s) {
    SeqToneDecoder d;
    std::vector<SeqCall> got;
    d.setCallback([&](const SeqCall& c) { got.push_back(c); });
    std::vector<float> a(s.audio());
    for (auto& x : a) x *= 5000.f;
    for (size_t i = 0; i < a.size(); i += 777) d.feed(a.data() + i, std::min<size_t>(777, a.size() - i));
    return got;
}
static void audio(const char* id, const std::string& sent, const std::string& digits, double ms, double offHz) {
    ToneScene s(8000, 7);
    send(s, id, sent, 0.5, ms, offHz, 0.3);
    s.pad(s.seconds() + 0.5);
    s.noise(0, s.seconds(), 0.02);
    const auto c = runAudio(s);
    CHECK(c.size() == 1 && c[0].digits == digits && c[0].tones == (int)digits.size(), "%s %s, %.1f ms, %+.0f Hz: %zu calls, '%s'", id, sent.c_str(), ms, offHz,
          c.size(), c.empty() ? "" : c[0].digits.c_str());
}

int main() {
    // ---- the radio of #1097: "02(A1A2A3A4)" and "020002" back to back. The brackets are read three ways: four digits of the number, four group
    // tones (the second of two equal tones goes out as the repeat tone), and the group tone before each digit.
    struct R { const char* sent; const char* digits; };
    const R radio[] = {{"021345020E02", "021345020002"}, {"02AEAE020E02", "02AAAA020002"}, {"02A1A2A3A4020E02", "02A1A2A3A4020002"}};
    for (const R& r : radio)
        for (double ms : {66.5, 70.0, 73.5})
            for (double off : {0.0, 3.0, -5.0}) fm("zvei1", r.sent, r.digits, ms, off, 18, 5);
    fm("zvei1", "020E02", "020002", 70, 0, 14, 6);
    // the digits of the high tones (2400 and 2200 Hz) at the usual deviation of a radio
    fm("zvei1", "90909", "90909", 70, 0, 20, 7);

    // ---- every plan: two calls without a gap, equal digits, a group tone, 5 % short and long, a few Hz off, and more than 12 tones
    for (int i = 0; i < tones::kSeqSetN; i++) {
        const tones::SeqSet& p = tones::kSeqSets[i];
        if (!std::strcmp(p.id, "dzvei")) continue;      // the ZVEI1 tones shifted by one digit: read as ZVEI1, as before
        for (double k : {0.95, 1.0, 1.05})
            for (double off : {0.0, 2.0, -4.0}) {
                audio(p.id, "1E3E569E0E", "1133569900", p.toneMs * k, off);
                audio(p.id, "146593E8E146593E8E", "146593388146593388", p.toneMs * k, off);
            }
        // the second call starts on the last tone of the first: one tone of double length
        audio(p.id, "1E34554321", "1134554321", p.toneMs, 0);
    }
    audio("ccir", "14A6B", "14A6B", 100, 0);
    audio("eea", "14A6B", "14A6B", 40, 0);
    audio("eia", "14A6B", "14A6B", 33, 0);
    audio("zvei1", "14A6B", "14A6B", 70, 0);
    audio("zvei2", "1EA6B", "11A6B", 70, 0);

    // ---- no calls out of a minute of speech and of noise
    for (int k = 0; k < 2; k++) {
        ToneScene s(8000, 40 + (uint32_t)k);
        if (k == 0) s.speech(0, 60, 0.5);
        s.pad(60);
        s.noise(0, 60, k == 0 ? 0.03 : 0.3);
        const size_t n = runAudio(s).size();
        CHECK(n == 0, "%s: %zu false calls", k == 0 ? "speech" : "noise", n);
    }
    return testSummary("tones_selcall_long");
}
