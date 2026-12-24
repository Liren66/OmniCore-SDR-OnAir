// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The DRM transmitter with the settings of the transmit panel (#1022), from the request through the signal into the receiver: stereo AAC keeps left and right
// apart, the main part of the sound with its own protection, the SDC as 4-QAM, country, date and time, other frequencies, several text messages in turn, and the
// data services from files: a folder of pictures, a website, news pages, two of them at once, in DRM30 and in DRM+. Files that cannot be sent say why.
#include "dect2/dab/dab_journaline.h"
#include "dect2/drm/drm_aac.h"
#include "dect2/drm/drm_gen.h"
#include "dect2/drm/drm_rx.h"
#include "dect2/tx/tx.h"
#include "dect2/tx/tx_params.h"
#include "../common/test_util.h"
#include "../common/tmp_path.h"
#include <cmath>
#include <cstdio>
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

struct Got {
    DrmTelemetry tel;
    std::set<std::string> texts;
    std::map<std::string, DrmSlide> slides;
    DrmDataView view;                      // of short id 1
    std::vector<JlObject> news;
    std::vector<float> left, right;
    std::string note;
    bool ok = false;
};

using Opt = std::map<std::string, double>;   // values as the panel stores them (choices: the index)

TxRequest request(const Opt& values) {
    const TxModeSpec* m = txModeById("drm");
    TxRequest r;
    r.modeId = "drm";
    r.synth.snrDb = 200;
    r.audioSrc = 2;
    txParamsApplyNumbers(txParams(*m, TxParamCtx()), values, r);
    r.name = "TX DATA";
    return r;
}

// sends `r` for `secs` seconds of signal, or until `enough` says so
Got send(TxRequest r, double secs, const std::function<bool(const Got&)>& enough = nullptr) {
    Got g;
    const TxModeSpec* m = txModeById("drm");
    std::string err;
    auto gen = makeTxGenerator(*m, r, 192000, err);
    CHECK(gen != nullptr, "no generator: %s", err.c_str());
    if (!gen) return g;
    g.note = r.fileNote;
    const double fs = gen->sampleRate();
    DrmReceiver rx;
    rx.setSilent(true);
    rx.configure(fs);
    rx.setAudioTap([&g](const float* l, const float* rr, size_t n) { g.left.insert(g.left.end(), l, l + n); g.right.insert(g.right.end(), rr, rr + n); });
    std::vector<cf32> buf(19200);
    uint64_t seq = 0;
    for (double t = 0; t < secs; t += (double)buf.size() / fs) {
        gen->generate(buf.data(), buf.size());
        rx.feed(buf.data(), buf.size());
        if (rx.telemetry(g.tel, seq)) { seq = g.tel.seq; if (!g.tel.textMessage.empty()) g.texts.insert(g.tel.textMessage); }
        int sid = 0;
        DrmSlide s;
        while (rx.takeSlide(sid, s)) g.slides[s.name] = s;
        rx.dataView(1, g.view);
        g.news = rx.journaline().all();
        if (enough && enough(g)) { g.ok = true; break; }
    }
    return g;
}

const DrmService* service(const Got& g, int shortId) {
    for (const DrmService& s : g.tel.services) if (s.shortId == shortId) return &s;
    return nullptr;
}

// share of the power of x at hz, over its last n samples
double toneShare(const std::vector<float>& x, size_t n, double hz) {
    if (x.size() < n) return 0;
    const double w = 2 * M_PI * hz / 48000.0, c = 2 * std::cos(w);
    double s1 = 0, s2 = 0, all = 0;
    for (size_t i = x.size() - n; i < x.size(); i++) { const double s = x[i] + c * s1 - s2; s2 = s1; s1 = s; all += (double)x[i] * x[i]; }
    return all > 0 ? 2 * (s1 * s1 + s2 * s2 - c * s1 * s2) / ((double)n * all) : 0;
}

void write(const fs::path& p, const std::vector<uint8_t>& b) { std::ofstream(p, std::ios::binary).write(reinterpret_cast<const char*>(b.data()), (std::streamsize)b.size()); }
void write(const fs::path& p, const std::string& s) { write(p, std::vector<uint8_t>(s.begin(), s.end())); }

std::function<int(float*, int)> twoTones(double leftHz, double rightHz) {
    return [leftHz, rightHz, n0 = (uint64_t)0](float* st, int n) mutable {
        for (int i = 0; i < n; i++, n0++) {
            st[2 * i] = (float)(0.4 * std::sin(2 * M_PI * std::fmod(leftHz * (double)n0 / 48000.0, 1.0)));
            st[2 * i + 1] = (float)(0.4 * std::sin(2 * M_PI * std::fmod(rightHz * (double)n0 / 48000.0, 1.0)));
        }
        return n;
    };
}

void testStereo() {
    for (const int rate : {24000, 12000}) {   // the frames alone: every one decodes, and each side holds its own tone
        DrmTxConfig tc;
        tc.audioRateHz = rate; tc.audioMode = 2;
        auto src = makeDrmAacPullSource(tc, twoTones(1000, 2200));
        CHECK(src != nullptr, "a stereo source at %d Hz", rate);
        drm::AacCoreDecoder dec;
        if (!src || !dec.configure(rate, true)) continue;
        const int n = rate == 24000 ? 10 : 5;
        std::vector<float> pcm;
        int bad = 0;
        for (int k = 0; k < 12; k++) {
            std::vector<std::vector<uint8_t>> fr; std::vector<uint8_t> crc;
            src->nextSuperFrame(n, n * 160, fr, crc);
            for (int f = 0; f < n; f++) if (dec.frame(fr[(size_t)f].data(), (int)fr[(size_t)f].size(), crc[(size_t)f], pcm) != drm::AacFrameStatus::kOk) bad++;
        }
        std::vector<float> l, r;
        for (size_t i = 0; i + 1 < pcm.size(); i += 2) for (int k = 0; k < 48000 / rate; k++) { l.push_back(pcm[i]); r.push_back(pcm[i + 1]); }   // held to 48 kHz
        const double ll = toneShare(l, 48000, 1000), lr = toneShare(l, 48000, 2200), rl = toneShare(r, 48000, 1000), rr = toneShare(r, 48000, 2200);
        printf("stereo %d Hz: %d bad frames, left %.3f / %.4f, right %.4f / %.3f\n", rate, bad, ll, lr, rl, rr);
        CHECK(bad == 0, "%d Hz: %d stereo frames did not decode", rate, bad);
        CHECK(ll > 0.7 && rr > 0.7, "%d Hz: each side has its tone (%.3f, %.3f)", rate, ll, rr);
        CHECK(lr < 0.01 && rl < 0.01, "%d Hz: the other side's tone stays out (%.4f, %.4f)", rate, lr, rl);
    }
    TxRequest r = request({{"drm.width", 5}, {"drm.stereo", 1}});   // 20 kHz
    r.audioSrc = 0; r.pullAudio = twoTones(1000, 2200);
    const Got g = send(r, 14);
    const DrmService* s = service(g, 0);
    CHECK(s && s->audioMode == 2 && g.tel.audioState == 2, "stereo is signalled and plays (state %d)", g.tel.audioState);
    CHECK(toneShare(g.left, 48000, 1000) > 0.7 && toneShare(g.right, 48000, 2200) > 0.7, "through the channel: left %.3f, right %.3f", toneShare(g.left, 48000, 1000), toneShare(g.right, 48000, 2200));
}

void testSettings() {
    TxRequest r = request({{"drm.uep", 1}, {"drm.sdcq", 1}, {"drm.af1", 6050}, {"drm.af2", 95300}, {"drm.sound", 1}, {"audio.tone", 1500}, {"drm.toneDb", -20}});
    r.opt["drm.country"] = 11 * 26 + 19 + 1;   // lt
    r.text = "First message | Second message";
    const Got g = send(r, 60, [](const Got& x) { return x.texts.size() >= 2 && x.tel.altFreqs.size() >= 2 && x.tel.timeValid && x.left.size() > 200000 && !x.tel.services.empty() && !x.tel.services[0].country.empty(); });
    const DrmService* s = service(g, 0);
    CHECK(g.texts.count("First message") && g.texts.count("Second message"), "both text messages came (%zu)", g.texts.size());
    CHECK(s && s->country == "lt" && s->label == "TX DATA", "country '%s', label '%s'", s ? s->country.c_str() : "", s ? s->label.c_str() : "");
    CHECK(g.tel.timeValid, "the date and time are sent");
    std::set<int> af;
    for (const auto& a : g.tel.altFreqs) af.insert((int)std::lround(a.khz));
    CHECK(af.count(6050) && af.count(95300), "other frequencies: %zu", af.size());
    CHECK(g.tel.sdcQam == 4 && g.tel.sdcBad == 0, "the SDC is 4-QAM (%d, %llu bad)", g.tel.sdcQam, (unsigned long long)g.tel.sdcBad);
    CHECK(g.tel.protA == 0 && g.tel.protB == 1 && g.tel.streamLenA[0] > 0, "part A: level %d, %d bytes", g.tel.protA, g.tel.streamLenA[0]);
    CHECK(g.tel.audioState == 2 && g.tel.blocksBad == 0, "the sound plays with two protection levels (state %d, %llu bad)", g.tel.audioState, (unsigned long long)g.tel.blocksBad);
    double rms = 0;
    for (size_t i = g.left.size() > 48000 ? g.left.size() - 48000 : 0; i < g.left.size(); i++) rms += (double)g.left[i] * g.left[i];
    rms = std::sqrt(rms / 48000);
    CHECK(toneShare(g.left, 48000, 1500) > 0.8 && std::fabs(20 * std::log10(rms + 1e-9) + 23.0) < 2, "test tone at 1500 Hz, -20 dB (share %.3f, rms %.4f)", toneShare(g.left, 48000, 1500), rms);

    TxRequest off = request({{"drm.time", 0}, {"drm.textOn", 0}});
    const Got o = send(off, 12);
    const DrmService* os = service(o, 0);
    CHECK(!o.tel.timeValid && o.texts.empty() && os && !os->textMessage && os->country.empty(), "no clock, text or country when they are off");
}

void testText() {
    CHECK(drmTextMessages("").empty() && drmTextMessages(" | |\n").empty(), "nothing to say");
    const auto m = drmTextMessages(" one |two\r\nthree ");
    CHECK(m.size() == 3 && m[0] == "one" && m[1] == "two" && m[2] == "three", "%zu messages", m.size());
    std::string cjk;
    for (int i = 0; i < 100; i++) cjk += "\xE4\xB8\xAD";
    const auto c = drmTextMessages(cjk);
    std::string joined;
    for (const auto& s : c) { CHECK(s.size() <= 128 && s.size() % 3 == 0, "a letter was cut (%zu bytes)", s.size()); joined += s; }
    CHECK(joined == cjk, "a long text loses nothing");
}

void testJournaline() {
    auto feed = [](const std::string& text) {
        JournalineDecoder d;
        if (auto s = makeDrmJournalineSource(text)) for (int i = 0; i < 260; i++) { const auto u = s->nextUnit(); d.feedDataGroup(u.data(), u.size()); }
        CHECK(d.stats().badCrc == 0 && d.stats().badObjects == 0 && d.stats().rejected == 0, "every news object parses");
        return d.all();
    };
    const auto a = feed("City Radio\n\n# Weather\nSunny,\t30 degrees.\nWind from the sea.\n#Traffic\n# \nNo title\n");
    CHECK(a.size() == 4 && a[0].type == 1 && a[0].title == "City Radio" && a[0].links.size() == 3, "%zu objects", a.size());
    if (a.size() == 4) {
        CHECK(a[0].links[0].text == "Weather" && a[0].links[0].target == a[1].id && a[1].title == "Weather" && a[1].body == "Sunny, 30 degrees.\nWind from the sea.", "page 1: '%s'", a[1].body.c_str());
        CHECK(a[2].title == "Traffic" && a[3].title == "Page 3" && a[3].body == "No title", "pages 2 and 3: '%s' '%s'", a[2].title.c_str(), a[3].title.c_str());
    }
    std::string big;
    for (int i = 0; i < 2000; i++) big += "word ";
    const auto b = feed("Name\n" + big);
    CHECK(b.size() == 4 && b[1].title == "Name" && b[2].title == "Name (2)", "a long page is split (%zu objects)", b.size());
    CHECK(!makeDrmJournalineSource("") && !makeDrmJournalineSource("\n\n"), "an empty text is not a service");
    std::string many;
    for (int i = 0; i < 400; i++) many += "# A fairly long page title number " + std::to_string(i) + "\ntext\n";
    CHECK(feed(many).size() <= 101 && feed(many).size() > 50, "a menu holds no more than fits");
}

void testData(const fs::path& dir) {
    write(dir / "pics" / "a.png", drmGenPng(24, 18, 1));
    write(dir / "pics" / "b.png", drmGenPng(24, 18, 2));
    write(dir / "pics" / "notes.txt", "not a picture");
    write(dir / "site" / "index.html", "<html><body>Hello</body></html>");
    write(dir / "site" / "sub" / "page.html", "<html>Second</html>");
    write(dir / "news.txt", "City Radio\n# Weather\nSunny.\n# Traffic\nA jam.\n");
    write(dir / "empty.txt", "");
    write(dir / "empty" / "x.bin", "123");
    auto u8 = [](const fs::path& p) { const auto s = p.u8string(); return std::string(s.begin(), s.end()); };
    auto done = [](const Got& x) { return x.slides.size() >= 2 && x.news.size() >= 3 && x.tel.audioState == 2 && x.tel.services.size() >= 3 && !x.tel.services[2].label.empty(); };
    for (const int mode : {1, 4}) {   // B in 20 kHz, and DRM+: pictures and news pages at once
        TxRequest r = request({{"drm.mode", (double)mode}, {"drm.width", 5}, {"drm.dataRate", mode == 4 ? 1.0 : 3.0}, {"drm.newsRate", 1}});
        r.path = u8(dir / "pics"); r.logo = u8(dir / "news.txt"); r.network = "TX NEWS";
        const Got g = send(r, 60, done);
        printf("mode %s: %zu pictures, %zu news objects, %zu services, audio %d, note '%s'\n", mode == 4 ? "E" : "B", g.slides.size(), g.news.size(), g.tel.services.size(), g.tel.audioState, g.note.c_str());
        CHECK(g.ok, "mode %d: the pictures, the news pages and the sound all arrive", mode);
        CHECK(g.slides.count("a.png") && g.slides.count("b.png"), "mode %d: both pictures by name", mode);
        CHECK(g.view.badPackets == 0 && g.view.lostPackets == 0, "mode %d: %llu bad and %llu lost packets", mode, (unsigned long long)g.view.badPackets, (unsigned long long)g.view.lostPackets);
        const DrmService *a = service(g, 1), *b = service(g, 2);
        CHECK(a && !a->audio && a->appName == "MOT slide show" && a->id == 0xE12346 && a->label == "TX NEWS", "mode %d: the slide show service", mode);
        CHECK(b && !b->audio && b->appName == "Journaline" && b->id == 0xE12347, "mode %d: the news service", mode);
        CHECK(g.tel.numDataServices == 2 && g.tel.numAudioServices == 1, "mode %d: %d data services", mode, g.tel.numDataServices);
        CHECK(g.note.empty(), "mode %d: nothing to complain about: '%s'", mode, g.note.c_str());
    }
    {   // a website by its folder
        TxRequest r = request({{"drm.width", 5}, {"drm.dataRate", 3}});
        r.path = u8(dir / "site");
        const Got g = send(r, 60, [](const Got& x) { return x.view.objects.size() >= 2; });
        std::set<std::string> names;
        for (const auto& o : g.view.objects) names.insert(o.name);
        CHECK(g.view.userApp == 0x003 && names.count("index.html") && names.count("sub/page.html"), "the website's pages: %zu", names.size());
    }
    int app = 0;
    std::string err;
    CHECK(!makeDrmFileSource(u8(dir / "nothing.png"), app, err) && !err.empty(), "a missing picture says so");
    CHECK(!makeDrmFileSource(u8(dir / "empty"), app, err) && !err.empty(), "a folder with nothing to send says so");
    CHECK(!makeDrmFileSource(u8(dir / "empty.txt"), app, err) && !err.empty(), "an empty text says so");
    CHECK(makeDrmFileSource(u8(dir / "pics" / "a.png"), app, err) && app == 0x002 && err.empty(), "one picture");
    CHECK(makeDrmFileSource(u8(dir / "site" / "index.html"), app, err) && app == 0x003 && err.empty(), "a website by its page");
    TxRequest wrong = request({});
    wrong.logo = u8(dir / "pics" / "a.png");
    CHECK(!send(wrong, 0.1).note.empty(), "a picture as news pages says so");
}

void testCountry() {
    CHECK(txCountryCode(0).empty() && txCountryCode(-3).empty() && txCountryCode(5000).empty() && txCountryCode(1) == "aa" && txCountryCode(676) == "zz", "country codes");
    const TxParamDef* d = txParamFind(txParams(*txModeById("drm"), TxParamCtx()), "drm.country");
    CHECK(d && d->choices.size() == d->values.size() && d->choices.size() > 150, "the list of countries");
    if (!d) return;
    std::set<std::string> seen;
    for (size_t i = 1; i < d->values.size(); i++) CHECK(seen.insert(txCountryCode((int)d->values[i])).second, "%s has a code of its own", d->choices[i]);
    CHECK(seen.count("lt") && seen.count("ae") && seen.count("cn"), "known codes");
}

} // namespace

int main() {
    const fs::path dir = fs::path(std::string(tmpPath("onair_drm_txdata_" + std::to_string(std::random_device()()))));
    for (const char* s : {"pics", "site/sub", "empty"}) fs::create_directories(dir / s);
    testText();
    testJournaline();
    testCountry();
    testStereo();
    testSettings();
    testData(dir);
    std::error_code ec;
    fs::remove_all(dir, ec);
    return testSummary("drm_txdata");
}
