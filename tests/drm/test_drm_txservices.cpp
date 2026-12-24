// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The second station and the further data services of the DRM transmitter with the settings of the transmit panel (#1022), from the rows of the table through
// the signal into the receiver: both names, the sound of the second station from a file, the guide's titles, TPEG, a second slide show, and a note in plain words
// for everything that is left out. With the rows off, the texts typed in them change nothing.
#include "dect2/drm/drm_gen.h"
#include "dect2/drm/drm_rx.h"
#include "dect2/tx/tx.h"
#include "dect2/tx/tx_params.h"
#include "../common/test_util.h"
#include "../common/tmp_path.h"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <random>
#include <set>
#include <string>
#include <vector>
using namespace dect2;
namespace fs = std::filesystem;

namespace {

using Opt = std::map<std::string, double>;
using Txt = std::map<std::string, std::string>;

struct Got {
    DrmTelemetry tel;
    DrmEpgView guide;                      // of the first station, from any data service
    std::map<int, DrmDataView> views;      // by short id
    std::set<std::string> slides;
    std::vector<float> pcm;
    std::string note;
    bool ok = false;
};

// as the panel does it: the numbers, then the texts of the rows that are shown
TxRequest request(const Opt& values, const Txt& texts) {
    const TxModeSpec* m = txModeById("drm");
    const auto& rows = txParams(*m, TxParamCtx());
    TxRequest r;
    r.modeId = "drm";
    r.synth.snrDb = 200;
    r.audioSrc = 2;
    r.name = "FIRST";
    txParamsApplyNumbers(rows, values, r);
    for (const auto& kv : texts) {
        const TxParamDef* d = txParamFind(rows, kv.first);
        CHECK(d && d->field == TxPField::KeyedText, "%s is a text row of its own", kv.first.c_str());
        if (d && txParamShown(*d, rows, values)) txParamApply(*d, 0, kv.second, r);
    }
    txParamsSanitize(*m, TxParamCtx(), r);
    return r;
}

Got send(TxRequest r, double secs, int listen, const std::function<bool(const Got&)>& enough = nullptr) {
    Got g;
    std::string err;
    auto gen = makeTxGenerator(*txModeById("drm"), r, 192000, err);
    CHECK(gen != nullptr, "no generator: %s", err.c_str());
    if (!gen) return g;
    g.note = r.fileNote;
    const double rate = gen->sampleRate();
    DrmReceiver rx;
    rx.setSilent(true);
    rx.configure(rate);
    rx.selectService(listen);
    rx.setAudioTap([&g](const float* l, const float*, size_t n) { g.pcm.insert(g.pcm.end(), l, l + n); });
    std::vector<cf32> buf(19200);
    uint64_t seq = 0;
    for (double t = 0; t < secs; t += (double)buf.size() / rate) {
        gen->generate(buf.data(), buf.size());
        rx.feed(buf.data(), buf.size());
        if (rx.telemetry(g.tel, seq)) seq = g.tel.seq;
        int sid = 0;
        DrmSlide s;
        while (rx.takeSlide(sid, s)) g.slides.insert(s.name);
        for (int i = 0; i < 4; i++) {
            DrmDataView v;
            if (rx.dataView(i, v)) g.views[i] = v;
            DrmEpgView e;
            if (rx.epgView(i, 0xE12345, e) && !e.programmes.empty()) g.guide = e;
        }
        if (enough && enough(g)) { g.ok = true; break; }
    }
    return g;
}

bool hasLabel(const Got& g, const std::string& label) {
    for (const DrmService& s : g.tel.services) if (s.audio && s.label == label) return true;
    return false;
}
const DrmDataView* app(const Got& g, int userApp) {
    for (const auto& kv : g.views) if (kv.second.userApp == userApp) return &kv.second;
    return nullptr;
}
bool said(const Got& g, const char* what) { return g.note.find(what) != std::string::npos; }
bool title(const Got& g, const std::string& t) {
    for (const auto& p : g.guide.programmes) if (p.title == t) return true;
    return false;
}

// share of the power of the last n samples at hz
double toneShare(const std::vector<float>& x, size_t n, double hz) {
    if (x.size() < n) return 0;
    double c = 0, s = 0, all = 0;
    for (size_t i = x.size() - n; i < x.size(); i++) {
        const double a = 2 * M_PI * std::fmod(hz * (double)i / 48000.0, 1.0);
        c += x[i] * std::cos(a); s += x[i] * std::sin(a); all += (double)x[i] * x[i];
    }
    return all > 0 ? 2 * (c * c + s * s) / ((double)n * all) : 0;
}

void write(const fs::path& p, const std::vector<uint8_t>& b) { std::ofstream(p, std::ios::binary).write(reinterpret_cast<const char*>(b.data()), (std::streamsize)b.size()); }
std::string u8(const fs::path& p) { const auto s = p.u8string(); return std::string(s.begin(), s.end()); }

std::vector<uint8_t> wavTone(double hz) {   // one second, 48 kHz mono, 16 bit
    std::vector<uint8_t> b;
    auto le = [&b](uint32_t v, int n) { for (int i = 0; i < n; i++) b.push_back((uint8_t)(v >> (8 * i))); };
    auto tag = [&b](const char* t) { b.insert(b.end(), t, t + 4); };
    tag("RIFF"); le(36 + 96000, 4); tag("WAVE"); tag("fmt "); le(16, 4); le(1, 2); le(1, 2); le(48000, 4); le(96000, 4); le(2, 2); le(16, 2); tag("data"); le(96000, 4);
    for (int i = 0; i < 48000; i++) le((uint32_t)(int32_t)std::lround(12000 * std::sin(2 * M_PI * hz * i / 48000.0)) & 0xFFFF, 2);
    return b;
}

const char* kGuide = "20:00 60 Evening news | The day in the world\nthis is no programme\n21:00 30 Late music\n";

void testStations(const fs::path& dir) {
    const Opt on = {{"drm.width", 5}, {"drm.st2", 1}, {"drm.more", 1}};
    const Txt texts = {{"drm.st2name", "SECOND"}, {"drm.st2file", u8(dir / "tone.wav")}, {"drm.guide", kGuide}, {"drm.tpeg", u8(dir / "t.tpeg")}, {"drm.slides2", u8(dir / "b.png")}};
    // two stations leave two data services: the guide and TPEG; the second slide show is left out with a note
    const Got g = send(request(on, texts), 90, 3, [](const Got& x) {
        const DrmDataView* t = app(x, 0x004);
        return hasLabel(x, "FIRST") && hasLabel(x, "SECOND") && x.guide.programmes.size() >= 2 && t && t->tpegBytes > 0 && x.pcm.size() > 240000;
    });
    printf("two stations: %d audio and %d data services, %zu programmes, note '%s'\n", g.tel.numAudioServices, g.tel.numDataServices, g.guide.programmes.size(), g.note.c_str());
    CHECK(g.ok, "both names, the guide, TPEG and the second station's sound arrive");
    CHECK(g.tel.numAudioServices == 2 && g.tel.numDataServices == 2, "%d audio, %d data services", g.tel.numAudioServices, g.tel.numDataServices);
    CHECK(title(g, "Evening news") && title(g, "Late music") && g.guide.programmes.size() == 2, "the titles of the guide");
    CHECK(toneShare(g.pcm, 48000, 1500) > 0.7, "the second station plays its file (%.3f)", toneShare(g.pcm, 48000, 1500));
    CHECK(said(g, "Line 2 of the programme guide is not a programme: this is no programme."), "the bad line is named");
    CHECK(said(g, "Not sent: the second slide show or website. A signal with two stations has at most two data services."), "what is left out is said");
    CHECK(g.slides.empty(), "no slide show");
}

void testData(const fs::path& dir) {   // one station: three of the four data services
    TxRequest r = request({{"drm.width", 5}, {"drm.more", 1}, {"drm.moreRate", 1}, {"drm.dataRate", 0}}, {{"drm.guide", kGuide}, {"drm.slides2", u8(dir / "b.png")}});
    r.path = u8(dir / "a.png");
    const Got g = send(r, 90, -1, [](const Got& x) { return x.slides.size() >= 2 && x.guide.programmes.size() >= 2; });
    CHECK(g.ok && g.slides.count("a.png") && g.slides.count("b.png"), "both slide shows (%zu pictures) and the guide", g.slides.size());
    CHECK(g.tel.numAudioServices == 1 && g.tel.numDataServices == 3 && !said(g, "Not sent"), "%d data services, note '%s'", g.tel.numDataServices, g.note.c_str());
    r = request({{"drm.width", 5}, {"drm.more", 1}, {"drm.moreRate", 0}, {"drm.dataRate", 0}}, {{"drm.guide", kGuide}, {"drm.tpeg", u8(dir / "t.tpeg")}, {"drm.slides2", u8(dir / "b.png")}});
    r.path = u8(dir / "a.png");
    CHECK(said(send(r, 0.1, -1), "Not sent: the second slide show or website. A signal has at most three data services."), "the fourth data service is left out with a note");
}

void testNotes(const fs::path& dir) {
    // 4.5 kHz with the strongest protection has no room for two sounds: the first station goes on alone, in the channel that was chosen
    const Got g = send(request({{"drm.width", 0}, {"drm.st2", 1}, {"drm.qam", 1}, {"drm.prot", 1}, {"drm.rate", 1}, {"drm.st2share", 10}}, {{"drm.st2name", "SECOND"}}), 20, -1, [](const Got& x) { return hasLabel(x, "FIRST"); });
    CHECK(g.ok && g.tel.numAudioServices == 1 && said(g, "no room for the sound of the second station") && !said(g, "the usual signal"), "left out with a note: '%s'", g.note.c_str());
    CHECK(said(send(request({{"drm.width", 5}, {"drm.st2", 1}}, {}), 0.1, -1), "no sound file: it sends the test melody"), "no file says so");
    CHECK(said(send(request({{"drm.width", 5}, {"drm.st2", 1}}, {{"drm.st2file", u8(dir / "nothing.wav")}}), 0.1, -1), "cannot be used"), "a missing file says so");
    CHECK(said(send(request({{"drm.width", 5}, {"drm.st2", 1}, {"drm.st2sid", 0xE12346}}, {}), 0.1, -1), "E12349 is sent"), "a taken ID says so");
    CHECK(said(send(request({{"drm.more", 1}}, {{"drm.guide", "nothing here"}}), 0.1, -1), "has no programme"), "a guide without a programme says so");
}

void testOff(const fs::path& dir) {
    const Txt texts = {{"drm.st2name", "SECOND"}, {"drm.st2file", u8(dir / "tone.wav")}, {"drm.guide", kGuide}, {"drm.tpeg", u8(dir / "t.tpeg")}, {"drm.slides2", u8(dir / "b.png")}};
    const TxRequest r = request({{"drm.width", 5}}, texts);
    CHECK(r.texts.empty(), "%zu texts of rows that are off reach the request", r.texts.size());
    TxRequest t = r;
    t.texts = texts;   // even when they do, nothing is sent of them
    const Got g = send(t, 15, -1);
    CHECK(hasLabel(g, "FIRST") && g.tel.services.size() == 1 && g.tel.numAudioServices == 1 && g.tel.numDataServices == 0 && g.note.empty(), "one station and nothing else (%zu services, note '%s')", g.tel.services.size(), g.note.c_str());
    TxRequest other = t;
    txParamsSanitize(*txModeById("rtty"), TxParamCtx(), other);
    CHECK(other.texts.empty(), "the texts do not reach another mode");
}

} // namespace

int main() {
    const fs::path dir = fs::path(std::string(tmpPath("onair_drm_txservices_" + std::to_string(std::random_device()()))));
    fs::create_directories(dir);
    write(dir / "a.png", drmGenPng(16, 12, 1));
    write(dir / "b.png", drmGenPng(16, 12, 2));
    write(dir / "tone.wav", wavTone(1500));
    write(dir / "t.tpeg", std::vector<uint8_t>(200, 0x55));
    testStations(dir);
    testData(dir);
    testNotes(dir);
    testOff(dir);
    std::error_code ec;
    fs::remove_all(dir, ec);
    return testSummary("drm_txservices");
}
