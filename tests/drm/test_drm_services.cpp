// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Two audio services, a programme guide and a second data service (TPEG) in one DRM multiplex (#1022), from the generator into the receiver, in DRM30 and DRM+:
// both labels, the guide's programmes, the bytes of the TPEG service, and the sound of each audio service when it is chosen; the order of the services in the FAC
// (ES 201 980 Table 20); and what cannot fit is refused.
#include "dect2/drm/drm_dec.h"
#include "dect2/drm/drm_gen.h"
#include "dect2/drm/drm_rx.h"
#include "../common/test_util.h"
#include <cmath>
#include <memory>
#include <string>
#include <vector>
using namespace dect2;

namespace {
std::vector<uint8_t> tpegFrames() {   // test bytes in the shape of transport frames, no traffic content
    std::vector<uint8_t> b;
    for (int f = 0; f < 3; f++) {
        for (int v : {0xFF, 0x0F, 0, 40, 0, 0, 0}) b.push_back((uint8_t)v);
        for (int i = 0; i < 40; i++) b.push_back((uint8_t)(f * 40 + i));
    }
    return b;
}

// live sound that is one tone
std::unique_ptr<DrmAudioSource> tone(const DrmTxConfig& c, double hz) {
    auto n = std::make_shared<uint64_t>(0);
    return makeDrmAacPullSource(c, [n, hz](float* st, int frames) {
        for (int i = 0; i < frames; i++) st[2 * i] = st[2 * i + 1] = (float)(0.4 * std::sin(2 * M_PI * hz * (double)(*n)++ / 48000.0));
        return frames;
    });
}
// the part of the power of the last second of x that is at hz (Goertzel), 0..1
double toneShare(const std::vector<float>& x, double hz) {
    const size_t n = 48000;
    if (x.size() < n) return 0;
    const double c = 2 * std::cos(2 * M_PI * hz / 48000.0);
    double s1 = 0, s2 = 0, all = 0;
    for (size_t i = x.size() - n; i < x.size(); i++) { const double v = x[i], s = v + c * s1 - s2; s2 = s1; s1 = s; all += v * v; }
    return all > 1e-3 ? 2 * (s1 * s1 + s2 * s2 - c * s1 * s2) / ((double)n * all) : 0;
}

void testMux(int mode) {
    DrmTxConfig c;
    c.mode = mode;
    if (mode == drm::kModeE) { c.mscQam = 16; c.protB = 2; } else c.occupancy = 5;
    c.label = "FIRST"; c.audio2.on = true; c.audio2.label = "SECOND"; c.audio2.programmeType = 1; c.audio2.sharePercent = 40;
    std::vector<int> bad;
    const auto list = drmParseGuide("20:00 60 Evening news | What happened today\n2026-12-24\n21:30 45 A concert with a rather long title\nnonsense\n", drm::dateToMjd(2026, 12, 23), bad);
    CHECK(list.size() == 2 && bad.size() == 1 && bad[0] == 4, "the list: %zu programmes, %zu bad lines", list.size(), bad.size());
    c.dataApp = 0x007; c.dataPackets = 4; c.dataLabel = "GUIDE";
    c.dataSource = makeDrmEpgSource({{c.serviceId, "FIRST", list}, {c.audio2.serviceId, "SECOND", {{drm::dateToMjd(2026, 12, 23), 600, 30, "Second talk", ""}}}});
    DrmMoreData t;
    t.app = 0x004; t.packets = 2; t.label = "TPEG"; t.source = makeDrmTpegSource(tpegFrames());
    const bool page = mode == drm::kModeE;   // DRM+: the second data service is a text page, whose bytes the receiver shows
    const std::string body = "The bytes of the second data service, 0123456789.";
    if (page) {
        DrmMotObject o;
        o.name = "index.txt"; o.contentType = 1; o.subtype = 0; o.body.assign(body.begin(), body.end());
        t.app = 0x003; t.source = makeDrmMotSource({o}, 256, true);
    }
    c.moreData = {t};
    DrmTransmitter tx(c, tone(c, 1000), tone(drmSecondAudioConfig(c), 1700));
    CHECK(tx.ok(), "mode %d: the multiplex fits", mode);
    if (!tx.ok()) return;
    DrmReceiver rx;
    rx.setSilent(true);
    std::vector<float> pcm;
    rx.setAudioTap([&pcm](const float* l, const float*, size_t n) { pcm.insert(pcm.end(), l, l + n); });
    rx.configure(tx.sampleRate());
    DrmTelemetry tel;
    DrmEpgView g1, g2;
    DrmDataView tp;
    uint64_t seq = 0;
    std::vector<cf32> x;
    const DrmService *a = nullptr, *b = nullptr;
    bool done = false;
    for (int k = 0; k < (mode == drm::kModeE ? 100 : 40) && !done; k++) {
        x.clear();
        tx.superFrame(x);
        rx.feed(x.data(), x.size());
        if (rx.telemetry(tel, seq)) seq = tel.seq;
        rx.epgView(1, c.serviceId, g1); rx.epgView(1, c.audio2.serviceId, g2); rx.dataView(2, tp);
        a = b = nullptr;
        for (const DrmService& s : tel.services) { if (s.shortId == 0) a = &s; if (s.shortId == 3) b = &s; }
        done = a && b && a->label == "FIRST" && b->label == "SECOND" && g1.programmes.size() == 2 && g2.programmes.size() == 1 && (page ? !tp.objects.empty() : tp.tpegFrames >= 3);
    }
    printf("mode %d: %d audio, %d data services, guide %zu + %zu, %llu TPEG frames\n", mode, tel.numAudioServices, tel.numDataServices, g1.programmes.size(), g2.programmes.size(), (unsigned long long)tp.tpegFrames);
    CHECK(done, "mode %d: everything arrives", mode);
    CHECK(tel.numAudioServices == 2 && tel.numDataServices == 2, "mode %d: %d + %d services", mode, tel.numAudioServices, tel.numDataServices);
    CHECK(a && a->audio && b && b->audio && b->id == c.audio2.serviceId && a->id == c.serviceId, "mode %d: the audio services", mode);
    if (g1.programmes.size() == 2) {
        CHECK(g1.programmes[0].title == "Evening news" && g1.programmes[0].description == "What happened today" && g1.programmes[0].duration == 3600, "mode %d: '%s'", mode, g1.programmes[0].title.c_str());
        CHECK(g1.programmes[1].title == "A concert with a rather long title" && g1.programmes[1].start - g1.programmes[0].start == 25 * 3600 + 1800, "mode %d: the next day", mode);
    }
    if (g2.programmes.size() == 1) CHECK(g2.programmes[0].title == "Second talk", "mode %d: the second service's guide says '%s'", mode, g2.programmes[0].title.c_str());
    for (const int which : {0, 3, 0}) {   // the sound of the chosen service, there and back
        rx.selectService(which);
        pcm.clear();
        for (int k = 0; k < (mode == drm::kModeE ? 25 : 10); k++) { x.clear(); tx.superFrame(x); rx.feed(x.data(), x.size()); }
        const double t1 = toneShare(pcm, 1000), t2 = toneShare(pcm, 1700);
        printf("mode %d, service %d: %zu samples, 1000 Hz %.3f, 1700 Hz %.3f\n", mode, which, pcm.size(), t1, t2);
        CHECK(which ? t2 > 0.8 && t1 < 0.05 : t1 > 0.8 && t2 < 0.05, "mode %d: the sound of service %d (1000 Hz %.3f, 1700 Hz %.3f)", mode, which, t1, t2);
    }
    if (page) CHECK(tp.userApp == 0x003 && !tp.objects.empty() && tp.objects[0].content == body, "mode %d: the text page", mode);
    else CHECK(tp.userApp == 0x004 && tp.tpegBytes > 0 && tp.tpegBytes % tpegFrames().size() == 0 && tp.mot.groupsBad == 0, "mode %d: %llu TPEG bytes", mode, (unsigned long long)tp.tpegBytes);
}

// the FAC cells of the transmission frame that starts at sample `at`
template <class Lay> drm::CellGrid facGrid(const std::vector<cf32>& x, size_t at, const Lay& L, const drm::ModeParams& mp, int N, int G) {
    drm::CellGrid g;
    g.resize(mp.ns, L.kmin, L.kmax);
    for (const auto& cell : L.facCells) {   // one DFT bin for each FAC cell; the size of the cells is that of the whole signal
        const cf32* u = x.data() + at + (size_t)cell.first * (size_t)(N + G) + (size_t)G;
        std::complex<double> s = 0;
        for (int i = 0; i < N; i++) s += std::complex<double>(u[i]) * std::polar(1.0, -2 * M_PI * cell.second * i / N);
        const size_t j = (size_t)cell.first * (size_t)g.width() + (size_t)(cell.second - g.kmin);
        g.z[j] = cf32((float)(s.real() / std::abs(s)), (float)(s.imag() / std::abs(s)));
        g.w[j] = 100.f;
    }
    return g;
}

// The FAC blocks of a clean signal, read back from the samples: which service each set of parameters describes ("A1A2 A1D1", one word per block)
void testFacOrder(int mode, int nData, const std::string& want) {
    DrmTxConfig c;
    c.mode = mode;
    if (mode == drm::kModeE) { c.mscQam = 16; c.protB = 2; } else c.occupancy = 5;
    c.audio2.on = true;
    auto src = makeDrmTpegSource(tpegFrames());
    if (nData > 0) { c.dataApp = 0x004; c.dataPackets = 1; c.dataSource = src; }
    if (nData > 1) { DrmMoreData t; t.app = 0x004; t.packets = 1; t.source = src; c.moreData = {t}; }
    DrmTransmitter tx(c, nullptr);
    CHECK(tx.ok(), "mode %d, 2 audio + %d data services fit", mode, nData);
    if (!tx.ok()) return;
    const auto L = drm::layout(mode, mode == drm::kModeE ? 0 : c.occupancy);
    const drm::ModeParams& mp = drm::modeParams(mode);
    const int perT = tx.sampleRate() / 12000, N = mp.tu12 * perT, G = mp.tg12 * perT;
    std::string got;
    drm::DrmBackend dec;
    dec.setMode(mode);
    dec.onFac = [&](const drm::FacInfo& f) {
        if (!got.empty()) got += ' ';
        for (int k = 0; k < (mode == drm::kModeE ? 2 : 1); k++) {
            const drm::FacService& v = f.svc[k];
            CHECK(v.data == (v.id != c.serviceId && v.id != c.audio2.serviceId), "mode %d: audio or data", mode);
            CHECK(v.id != c.audio2.serviceId || v.shortId == 1 + nData, "mode %d: short id %d of the second audio service", mode, v.shortId);
            got += v.id == c.serviceId ? "A1" : v.id == c.audio2.serviceId ? "A2" : v.id == c.serviceId + 1 ? "D1" : v.id == c.serviceId + 2 ? "D2" : "?";
        }
    };
    std::vector<cf32> x;
    for (int k = 0; k < 4; k++) tx.superFrame(x);
    for (size_t at = 0; got.size() < want.size() && at + (size_t)(mp.ns * (N + G)) <= x.size(); at += (size_t)(mp.ns * (N + G))) {
        dec.frame(facGrid(x, at, *L, mp, N, G));
    }
    printf("mode %d, 2 + %d: %s\n", mode, nData, got.c_str());
    CHECK(got == want, "mode %d, 2 + %d: the FAC says '%s', Table 20 '%s'", mode, nData, got.c_str(), want.c_str());
}

// The FAC's CRC has 8 bits: one wrong block in 256 passes. A single block that names another service must not touch the known one (its sound,
// label and messages would go with it); a service that really changed is taken from its second block on.
void testOneWrongFac() {
    DrmTxConfig c, other;
    c.mode = other.mode = drm::kModeB;
    c.occupancy = other.occupancy = 5;
    other.serviceId = c.serviceId + 0x111;
    DrmTransmitter ta(c, nullptr), tb(other, nullptr);
    const auto L = drm::layout(c.mode, c.occupancy);
    const drm::ModeParams& mp = drm::modeParams(c.mode);
    const int perT = ta.sampleRate() / 12000, N = mp.tu12 * perT, G = mp.tg12 * perT;
    const size_t frame = (size_t)(mp.ns * (N + G));
    std::vector<cf32> a, b;
    for (int k = 0; k < 4; k++) { ta.superFrame(a); tb.superFrame(b); }
    std::string got;
    drm::DrmBackend dec;
    dec.setMode(c.mode);
    dec.onFac = [&](const drm::FacInfo& f) { got += f.svc[0].id == c.serviceId ? 'a' : f.svc[0].id == other.serviceId ? 'b' : '?'; };
    const std::string sent = "aabaaabbb";
    for (size_t k = 0; k < sent.size(); k++) dec.frame(facGrid(sent[k] == 'a' ? a : b, k * frame, *L, mp, N, G));
    CHECK(got == "aaaaaaabb", "blocks %s are read as %s", sent.c_str(), got.c_str());
}

void testRefused() {
    DrmTxConfig c;
    c.audio2.on = true;
    CHECK(DrmTransmitter(c, nullptr).ok(), "two audio services in 10 kHz");
    c.audio2.serviceId = c.serviceId;
    CHECK(!DrmTransmitter(c, nullptr).ok(), "one service id for two services");
    c.audio2.serviceId = 0xABCDEF; c.occupancy = 0; c.mscQam = 16; c.protB = 0; c.audio2.sharePercent = 10;
    CHECK(!DrmTransmitter(c, nullptr).ok(), "no room in 4.5 kHz");
    CHECK(!makeDrmEpgSource({{1, "x", {}}}) && !makeDrmTpegSource({}), "nothing to send");
}
} // namespace

int main() {
    testMux(drm::kModeB);
    testMux(drm::kModeE);
    testFacOrder(drm::kModeB, 0, "A1 A2 A1 A2");
    testFacOrder(drm::kModeB, 1, "A1 A2 A1 A2 D1 A1");
    testFacOrder(drm::kModeB, 2, "A1 A2 A1 A2 D1 A1 A2 A1 A2 D2 A1");
    testFacOrder(drm::kModeE, 0, "A1A2 A1A2");
    testFacOrder(drm::kModeE, 1, "A1A2 D1A1 A2D1 A1A2");
    testFacOrder(drm::kModeE, 2, "A1A2 A1D1 A2D2 A1A2");
    testOneWrongFac();
    testRefused();
    return testSummary("drm_services");
}
