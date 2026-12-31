// The search for a DVB-S/S2 carrier in noise: a weak or strong signal that comes up after noise, with a steady carrier and the DC spike of a radio
// beside it, or that rises slowly from under its threshold; noise that is not flat, whose false carrier must rest; the same result however the caller cuts the input; a reset receiver that does what
// a new one does; samples that are none; and the weakest DVB-S2X carrier in the spectrum. Simulated signals only.
#include "dect2/dvbs/dvbs_testkit.h"
#include "../../core/src/dvbs/dvbs_s2rx.h"
#include "../../core/src/dvbs/dvbs_spec.h"
#include "../common/jobs.h"
#include "dect2/common/stable_random.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace dect2;
using namespace dect2::dvbs;
using testjobs::jprintf;

static std::atomic<int> fails{0};
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL: "); jprintf(__VA_ARGS__); jprintf("\n"); fails++; } } while (0)

// `wait` seconds of noise, then a QPSK 1/2 signal of rs in the same noise. hump: the noise is 1.5 dB stronger in a quarter of the band.
struct Input { double rs, fs, esn0, wait, secs; unsigned seed; double cw, dc; bool hump; bool pilots = false; double cfo = 0; };
static std::vector<cf32> make(const Input& in) {
    const size_t W = (size_t)(in.fs * in.wait), N = (size_t)(in.fs * in.secs);
    std::vector<cf32> x(W + N);
    float sd = 0.1f;
    if (N) {
        RunConfig rc = makeRun(2, kQpsk, 3, in.rs, in.fs, 200, in.secs);
        rc.sig.tx.rollOff = 0.20; rc.sig.seed = in.seed; rc.sig.tx.pilots = in.pilots; rc.sig.cfoHz = in.cfo;
        uint64_t pn = 0;
        rc.sig.ts = [&](uint8_t* p) { testPacket(pn++, p); };
        DvbsSignal sg(rc.sig);
        for (size_t i = 0; i < N; i += 65536) sg.generate(&x[W + i], std::min<size_t>(65536, N - i));
        double P = 0;
        for (size_t i = W + N / 4; i < W + N / 4 + 100000; i++) P += std::norm(x[i]);
        sd = (float)std::sqrt(P / 1e5 * in.fs / in.rs / std::pow(10.0, in.esn0 / 10) / 2);
    }
    std::mt19937_64 g(in.seed * 1000 + 5);
    std::normal_distribution<float> nd(0.f, sd);
    cf32 lp1(0, 0), lp2(0, 0);
    const double A = in.cw != 0 ? sd * 1.414 * std::pow(10, in.cw / 20) : 0;
    for (size_t i = 0; i < x.size(); i++) {
        cf32 z(nd(g), nd(g));
        if (in.hump) { lp1 += 0.3f * (z - lp1); lp2 += 0.3f * (lp1 - lp2); z += 0.19f * lp2; }
        const double w = -2 * M_PI * 0.31 * (double)i;
        x[i] += z + cf32((float)(A * std::cos(w) + in.dc * sd), (float)(A * std::sin(w) + in.dc * sd));
    }
    return x;
}

// A signal of rs that is there from the start, `below` dB under its threshold, and from second t0 on rises to 1.5 dB over it within `over` seconds
struct Rise { double below, t0, over; double threshold() const { return t0 + over * below / (below + 1.5); } };
static std::vector<cf32> makeRise(double rs, double fs, const Rise& up, double secs, unsigned seed) {
    RunConfig rc = makeRun(2, kQpsk, 3, rs, fs, 200, secs);
    rc.sig.tx.rollOff = 0.20; rc.sig.seed = seed;
    uint64_t pn = 0;
    rc.sig.ts = [&](uint8_t* p) { testPacket(pn++, p); };
    DvbsSignal sg(rc.sig);
    std::vector<cf32> x((size_t)(fs * secs));
    for (size_t i = 0; i < x.size(); i += 65536) sg.generate(&x[i], std::min<size_t>(65536, x.size() - i));
    double P = 0;
    for (size_t i = 100000; i < 200000; i++) P += std::norm(x[i]);
    const double esn0 = s2QefEsN0(0, 3, false) - up.below;
    std::mt19937_64 g(seed * 1000 + 5);
    std::normal_distribution<float> nd(0.f, (float)std::sqrt(P / 1e5 * fs / rs / std::pow(10.0, esn0 / 10) / 2));
    float a = 1;
    for (size_t i = 0; i < x.size(); i++) {
        const double t = (double)i / fs - up.t0;
        if (i % 1024 == 0) a = (float)std::pow(10.0, (up.below + 1.5) * (t <= 0 ? 0 : t >= up.over ? 1 : t / up.over) / 20);
        x[i] = a * x[i] + cf32(nd(g), nd(g));
    }
    return x;
}

struct Seen {
    uint64_t good = 0, bad = 0, hash = 1469598103934665603ull;
    uint64_t first = 0;                    // number of the first good packet
    // Seconds of the signal that went by before it. The time of the callback is no measure: the decoder's thread lags behind the input on a busy machine.
    double lost(double rs) const { return good ? (double)first * 1504.0 / dvbsNetBitrate(makeRun(2, kQpsk, 3, rs, 2 * rs, 200, 1).sig.tx) : 99; }
    std::vector<std::pair<double, std::string>> log;
};
static void watch(DvbsReceiver& rx, Seen& s, const uint64_t& fed, double fs) {
    rx.setLogCallback([&, fs](const std::string& m) { s.log.push_back({(double)fed / fs, m}); });
    rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
        for (size_t i = 0; i < n; i++, p += 188) {
            const uint64_t ix = ((uint64_t)p[4] << 24) | (uint64_t)(p[5] << 16) | (uint64_t)(p[6] << 8) | p[7];
            uint8_t e[188];
            testPacket(ix, e);
            if ((p[1] & 0x80) || memcmp(p, e, 188)) { s.bad++; continue; }
            if (!s.good) s.first = ix;
            s.good++;
            s.hash = (s.hash ^ ix) * 1099511628211ull;
        }
    });
}
static void setup(DvbsReceiver& rx, double fs, double manual) {
    rx.setBlocking(true);
    rx.setComputeMode(0);
    rx.configure(fs);
    if (manual > 0) rx.setSymbolRate(manual);
}
// blk 0: cut at random
static void feed(DvbsReceiver& rx, const std::vector<cf32>& x, uint64_t& fed, size_t blk = 16384) {
    std::mt19937 cut(9);
    for (size_t i = 0; i < x.size();) {
        size_t m = blk;
        if (!m) { const bool few = cut() % 3 != 0; m = 1 + cut() % (few ? 5000 : 200000); }
        m = std::min(m, x.size() - i);
        fed += m;
        rx.feed(&x[i], m);
        i += m;
    }
}
static Seen run(const std::vector<cf32>& x, double fs, double manual, size_t blk = 16384) {
    Seen s; uint64_t fed = 0;
    DvbsReceiver rx;
    setup(rx, fs, manual);
    watch(rx, s, fed, fs);
    feed(rx, x, fed, blk);
    rx.flush();
    return s;
}
static double timeOf(const Seen& s, const char* what, double after = -1) {
    for (const auto& l : s.log) if (l.first > after && l.second.find(what) != std::string::npos) return l.first;
    return -1;
}

int main() {
    testjobs::Jobs jobs;
    // a signal after noise, with a steady carrier (their beat is not the symbol rate) and DC
    // (the later start is in the middle of a look: its spectrum holds a part of the level only, and the rise after it is no reason to begin again)
    for (double at : {1.0, 1.05}) for (unsigned seed = 1; seed <= 3; seed++) jobs.add([at, seed] {
        const Seen s = run(make({0.3e6, 10e6, s2QefEsN0(0, 3, false) + 0.7, at, 2.5, seed, -10, 0.3, false}), 10e6, 0);
        CHECK(s.good > 300 && s.bad == 0 && s.lost(0.3e6) < 2.0, "0.3 Msym/s, weak, from %.2f s, seed %u: lock after %.2f s, %d good, %d bad", at, seed, s.lost(0.3e6), (int)s.good, (int)s.bad);
    });
    // One that comes up in the middle of a look is measured too wide or too narrow: only its cyclic line gives the rate, and at 1 dB of Es/N0 the first
    // 26 ms of it show no line. Most of them must lock without the slow round of rates.
    {
        auto quick = std::make_shared<std::atomic<int>>(0);
        auto left = std::make_shared<std::atomic<int>>(12);
        for (double at : {1.04, 1.08, 1.12, 1.16}) for (unsigned seed = 1; seed <= 3; seed++) jobs.add([=] {
            const Seen s = run(make({1e6, 10e6, s2QefEsN0(0, 3, false) + 0.7, at, 1.0, seed, -10, 0.3, false}), 10e6, 0);
            if (s.bad == 0 && s.lost(1e6) < 0.6) ++*quick;
            if (--*left == 0) CHECK(*quick >= 8, "1 Msym/s, weak, from the middle of a look: %d of 12 locked within 0.6 s", quick->load());
        });
    }
    jobs.add([] {
        const Seen s = run(make({2e6, 10e6, 13, 4.0, 1.0, 1, -10, 0.3, false}), 10e6, 0);
        CHECK(s.good > 900 && s.bad == 0 && s.lost(2e6) < 0.5, "2 Msym/s, strong: lock after %.2f s, %d good, %d bad", s.lost(2e6), (int)s.good, (int)s.bad);
    });
    // a hump of the noise passes for a carrier: without frames it rests, and a signal that comes up there meanwhile is received at once
    jobs.add([] {
        const double fs = 2e6, rs = 0.5e6;
        std::vector<cf32> x = make({rs, fs, 0, 14.0, 0, 3, 0, 0.3, true});
        const Seen n = run(x, fs, rs);
        const double end = timeOf(n, "measuring the spectrum again"), again = timeOf(n, "carrier found", end);
        CHECK(end > 0, "the hump was not tried");
        CHECK(again < 0 || again - end > 0.95, "the false carrier was tried again after %.2f s", again - end);
        if (end <= 0) return;
        x.resize((size_t)(fs * end) + 200000);
        const std::vector<cf32> sig = make({rs, fs, 6, 0, 1.5, 4, 0, 0.3, true});
        float g = 0, h = 0;                                 // the noise under the signal as strong as before it
        for (size_t i = 0; i < 100000; i++) { g += std::norm(x[i]); h += std::norm(sig[i]); }
        g = std::sqrt(g / h) * 1.45f;
        for (const cf32& z : sig) x.push_back(z * g);
        const Seen s = run(x, fs, rs);
        CHECK(s.good > 200 && s.bad == 0 && s.lost(rs) < 0.9, "a signal on the resting candidate: lock after %.2f s, %d good, %d bad", s.lost(rs), (int)s.good, (int)s.bad);
    });
    // The same false carrier for longer: a person turning a dish waits 4 s for the next try at most
    jobs.add([] {
        const double fs = 2e6, rs = 0.5e6;
        const Seen n = run(make({rs, fs, 0, 32.0, 0, 3, 0, 0.3, true}), fs, rs);
        double longest = 0, end = -1;
        int tries = 0;
        for (const auto& l : n.log) {
            if (l.second.find("no frames") != std::string::npos) end = l.first;
            else if (end >= 0 && l.second.find("carrier found") != std::string::npos) { longest = std::max(longest, l.first - end); tries++; end = -1; }
        }
        if (end >= 0) longest = std::max(longest, 32.0 - end);
        CHECK(tries >= 4 && longest > 3 && longest < 5.5, "a false carrier: %d tries, %.2f s without one", tries, longest);
    });
    // A dish being turned: a signal under the threshold that rises, in one step and slowly, 1.5 dB under it (frame headers are seen there) and 7 dB (only
    // the spectrum shows it, and it rests). The best of three: headers followed under the threshold end in a wrong lock now and then.
    for (const Rise up : {Rise{1.5, 6, 0}, Rise{1.5, 3, 10}, Rise{7, 9, 0}, Rise{7, 3, 17}}) {
        auto late = std::make_shared<std::array<std::atomic<double>, 3>>();
        auto left = std::make_shared<std::atomic<int>>(3);
        for (unsigned seed = 1; seed <= 3; seed++) jobs.add([=] {
            const double fs = 2e6, rs = 0.5e6;
            const Seen s = run(makeRise(rs, fs, up, up.threshold() + 2.5, seed), fs, rs);
            (*late)[seed - 1] = s.good ? s.lost(rs) - up.threshold() : 99;
            if (--*left) return;
            const double best = std::min({(*late)[0].load(), (*late)[1].load(), (*late)[2].load()});
            CHECK(best < 0.6, "a signal rising from %.1f dB under the threshold within %.0f s: first packet %.2f s after it", up.below, up.over, best);
        });
    }
    // The same with a clock that slips more than forty symbols within a frame, and with a carrier frequency that one header alone gives too far off
    for (unsigned seed : {8u, 23u, 94u, 102u, 108u, 118u}) jobs.add([seed] {
        const bool pilots = seed > 100;
        const Seen s = run(make({0.5e6, 2e6, pilots ? 1.2 : 1.3, 0, 1.5, seed % 100, 0, 0, false, pilots, pilots ? 20e3 : 0}), 2e6, 0.5e6, 65536);
        CHECK(s.good > 100 && s.lost(0.5e6) < 0.5, "0.5 Msym/s from the start%s, seed %u: lock after %.2f s, %d good", pilots ? ", pilots" : "", seed % 100, s.lost(0.5e6), (int)s.good);
    });
    // Locks that decode nothing: a limited number of searches in a row, each asked for once however many frames are still in the decoders, then one every
    // few seconds, and all of them again once the signal is stronger
    jobs.add([] {
        S2Searches q;
        const auto locks = [&](int n, bool guess, double over, double sinceLock) {
            int searches = 0;
            for (int i = 0; i < n; i++) {
                if (q.ask(true, guess, over, sinceLock)) searches++;
                for (int late = 0; late < 60; late++) if (q.ask(false, guess, over + 2, sinceLock)) searches += 100;
            }
            return searches;
        };
        const int guess = locks(20, true, 0.2, 0.5), sure = locks(20, false, 0.2, 0.5), later = locks(20, true, 0.2, 6), stronger = locks(20, true, 1.2, 0.5);
        CHECK(guess == S2Searches::kGuess && sure == S2Searches::kSure, "searches in a row: %d and %d", guess, sure);
        CHECK(later == 20 && stronger == S2Searches::kGuess, "searches later: %d of 20, of a stronger signal: %d", later, stronger);
    });
    // Near its threshold a signal that is there from the start: the symbol clock slips in the first frames, and the carrier frequency has to come from a
    // later one. Left to the loop it is up to a dozen cycles per frame off, and nothing decodes for one or two seconds.
    {
        auto late = std::make_shared<std::atomic<int>>(0);
        auto left = std::make_shared<std::atomic<int>>(20);
        for (unsigned seed = 20; seed < 40; seed++) jobs.add([=] {
            const Seen s = run(make({0.5e6, 2e6, 1.3, 0, 1.5, seed, 0, 0, false}), 2e6, 0.5e6, 65536);
            if (s.lost(0.5e6) > 0.5) ++*late;
            if (--*left == 0) CHECK(*late <= 1, "0.5 Msym/s at 1.3 dB from the start: %d of 20 later than 0.5 s", late->load());
        });
    }
    // Hunting goes on for up to 13 s at the place and rate measured when the signal was weakest: a rise during the hunt ends it
    jobs.add([] {
        const double fs = 2e6, rs = 0.5e6;
        const Seen s = run(makeRise(rs, fs, {7, 10, 17}, 23, 10), fs, rs);
        double longest = 0, from = -1;
        for (const auto& l : s.log) {
            if (from >= 0) longest = std::max(longest, l.first - from);
            from = l.second.find("carrier found") != std::string::npos ? l.first : -1;
        }
        if (from >= 0) longest = std::max(longest, 23 - from);
        CHECK(longest < 6, "a rising signal was hunted for %.2f s where it had been found", longest);
    });
    // The spectrum of a resting candidate: a rise too slow for one look to show it is seen against the level at the start of the rest; noise, a gain that
    // changes, a steady carrier and a fall are no rise.
    jobs.add([] {
        const double fs = 2e6;
        std::mt19937_64 g(5);
        std::normal_distribution<float> nd(0.f, 0.1f);
        std::vector<cf32> x(4096);
        SpectrumEstimator e;
        e.configure(fs);
        cf32 l1(0, 0), l2(0, 0);
        const auto look = [&](float level, float gain, float tone) {
            e.reset();
            for (int s = 0; s < 48; s++) {
                for (int i = 0; i < 4096; i++) {
                    l1 += 0.4f * (cf32(nd(g), nd(g)) - l1); l2 += 0.4f * (l1 - l2);
                    x[(size_t)i] = gain * (cf32(nd(g), nd(g)) + level * l2 + tone * cf32((float)std::cos(0.2 * i), (float)std::sin(0.2 * i)));
                }
                e.push(x.data(), x.size());
            }
        };
        const auto rests = [&] { look(1.f, 1.f, 0.f); e.setReference(e.averaged(), e.segments()); };
        rests();
        int wrong = 0, noticed = 0, risenAt = 0;
        for (int l = 0; l < 300; l++) { look(1.f, 1.f + 0.01f * (float)l, l % 2 ? 0.5f : 0.f); wrong += e.risen(-50e3, 50e3); if (l % 2 == 0) e.updateReference(-50e3, 50e3); }
        CHECK(wrong == 0, "a rise without one in %d of 300 looks", wrong);
        rests();
        for (int l = 1; l <= 400 && !risenAt; l++) {             // 0.01 dB more at every look
            look((float)std::pow(10.0, 0.01 * l / 20), 1.f, 0.f);
            const SpectrumResult r = e.analyseChange();
            noticed += r.zscore >= 8.f;
            if (e.risen(-50e3, 50e3)) risenAt = l;
            if (r.zscore < 5.f) e.updateReference(-50e3, 50e3);
        }
        CHECK(risenAt >= 70 && risenAt <= 250 && !noticed, "a slow rise is seen after %d looks (0: never), %d looks showed it by themselves", risenAt, noticed);
    });
    // the caller's block sizes
    jobs.add([] {
        const std::vector<cf32> x = make({2e6, 10e6, 3, 0.6, 0.8, 2, 0, 0, false});
        const Seen a = run(x, 10e6, 0, 65536), b = run(x, 10e6, 0, 0), c = run(x, 10e6, 0, 1000);
        CHECK(a.good > 600 && a.good == b.good && a.hash == b.hash && a.good == c.good && a.hash == c.hash, "block sizes: %d, %d, %d packets", (int)a.good, (int)b.good, (int)c.good);
    });
    // reset, another sample rate and back, another symbol rate and back: as a new receiver
    for (int how = 0; how < 3; how++) jobs.add([how] {
        const double fs = 2e6, rs = 0.5e6;
        const std::vector<cf32> before = make({rs, fs, 0, 11.0, 0, 3, 0, 0.3, true}), after = make({rs, fs, 6, 0.5, 1.5, 5, 0, 0.3, true});
        const Seen fresh = run(after, fs, rs, 1000);
        Seen s; uint64_t fed = 0;
        DvbsReceiver rx;
        setup(rx, fs, rs);
        feed(rx, before, fed);
        feed(rx, std::vector<cf32>(before.begin(), before.begin() + 5000), fed);       // and a part of a block
        if (how == 0) rx.reset();
        else if (how == 1) { rx.configure(4e6); rx.configure(fs); }
        else { rx.setSymbolRate(0.3e6); rx.setSymbolRate(rs); }
        fed = 0;
        watch(rx, s, fed, fs);
        feed(rx, after, fed, 1000);
        rx.flush();
        bool same = s.log.size() == fresh.log.size();           // the transport stream lock is told by a thread of its own
        for (size_t i = 0; same && i < s.log.size(); i++) same = s.log[i].second == fresh.log[i].second && (s.log[i].second.find("lock") != std::string::npos || s.log[i].first == fresh.log[i].first);
        CHECK(fresh.good > 200 && s.good == fresh.good && s.hash == fresh.hash && same,
              "after a reset (%d): %d packets, a new receiver %d", how, (int)s.good, (int)fresh.good);
    });
    // samples that are none
    jobs.add([] {
        std::vector<cf32> x = make({2e6, 10e6, 13, 0.3, 1.0, 2, 0, 0, false});
        const float bad[4] = {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), 1e18f, -3e7f};
        for (size_t i = 100000, k = 0; i < x.size() * 3 / 4; i += 700001, k++) x[i] = cf32(bad[k % 4], bad[(k + 1) % 4]);
        const Seen s = run(x, 10e6, 0);
        CHECK(s.good > 1000 && s.lost(2e6) < 0.6, "broken samples: lock after %.2f s, %d good, %d bad", s.lost(2e6), (int)s.good, (int)s.bad);
    });
    // The averaged spectrum of 48 segments: the weakest DVB-S2X carrier (Es/N0 -9.9 dB) is found, noise alone is not a carrier
    jobs.add([] {
        std::mt19937_64 g(7);
        std::gamma_distribution<double> gam(48.0, 1.0 / 48.0);
        int found = 0, none = 0, high = 0;
        for (int l = 0; l < 100; l++) {
            std::vector<double> p(4096), q(4096);
            for (int k = 0; k < 4096; k++) { p[(size_t)k] = gam(g); q[(size_t)k] = gam(g) * (std::abs(k - 2300) < 600 ? 1.1023 : 1.0); }
            const SpectrumResult r = analysePsd(q, 10e6, 48);
            found += r.valid && r.zscore >= 8.f && std::fabs(r.centerHz / 10e6 * 4096 - 252) < 60;
            high += analysePsd(p, 10e6, 48).zscore >= 8.f;
            none++;
        }
        CHECK(found == 100, "carrier at -9.9 dB found in %d of 100 looks", found);
        CHECK(high == 0, "a carrier in noise in %d of %d looks", high, none);
    });
    // Beside a carrier, nearer the centre: a faint hump of the noise (5 to 10 % over it, the fit of which can end up at any level), and the carrier's own
    // skirt when an echo has cut its spectrum in two. Neither is the one to receive; a second carrier with a gap between them is.
    jobs.add([] {
        std::mt19937_64 g(11);
        std::gamma_distribution<double> gam(50.0, 1.0 / 50.0);
        const double fs = 10e6, bin = fs / 131072;
        int hump = 0;
        for (int l = 0; l < 40; l++) {
            std::vector<double> p(131072);
            for (int k = 0; k < 131072; k++) {
                const int f = k - 65536;
                p[(size_t)k] = gam(g) * (std::abs(f - 15727) < 210 ? 4.9 : std::abs(f - 10675) < 830 ? 1.075 : std::abs(f + 7616) < 260 ? 1.10 : 1.0);
            }
            hump += std::fabs(analysePsd(p, fs, 50).centerHz - 15727 * bin) > 60 * bin;
        }
        CHECK(hump == 0, "a hump of the noise instead of the carrier in %d of 40 looks", hump);
        const auto pick = [&](bool gap) {
            std::gamma_distribution<double> g48(48.0, 1.0 / 48.0);
            std::vector<double> p(4096);
            for (int k = 0; k < 4096; k++) {
                const int f = k - 2048;
                p[(size_t)k] = g48(g) * (f >= 1050 && f < 1600 ? 1.0 : f >= 750 && f < 1050 && !(gap && f >= 1000) ? 0.3 : 0.01);
            }
            return analysePsd(p, fs, 48).centerHz / fs * 4096;
        };
        const double skirt = pick(false), second = pick(true);
        CHECK(skirt > 1000, "the carrier's skirt was taken: centre at bin %.0f", skirt);
        CHECK(second < 1000, "a second carrier beside a stronger one: centre at bin %.0f", second);
    });
    // A weak carrier well away from a stronger and wider one is no skirt of it, however weak: its level is mostly noise, which the bare noise between the two
    // is not much under. And when the user has chosen the weak one, a look that does not show it gives nothing, not the strong one.
    for (int segments : {48, 200}) jobs.add([segments] {
        std::mt19937_64 g(5);
        std::gamma_distribution<double> gam(segments, 1.0 / segments);
        const auto look = [&](double weakDb) {
            std::vector<double> p(4096);
            for (int k = 0; k < 4096; k++) {
                const double f = (k - 2048) / 4096.0;
                p[(size_t)k] = gam(g) * (1 + (std::fabs(f - 0.2) < 0.15 ? 25.1 : 0) + (std::fabs(f + 0.25) < 0.05 ? std::pow(10.0, weakDb / 10) : 0));
            }
            return p;
        };
        for (double db : {-4.0, -5.0, -6.0, -7.0}) {
            int listed = 0, chosen = 0;
            for (int l = 0; l < 60; l++) {
                const std::vector<double> p = look(db);
                bool there = false;
                for (const SpectrumResult& r : analyseAllPsd(p, 1.0, segments)) there = there || std::fabs(r.centerHz + 0.25) < 0.03;
                listed += there;
                chosen += std::fabs(analysePsd(p, 1.0, segments, -0.25, true).centerHz + 0.25) < 0.03;
            }
            CHECK(listed == 60 && chosen == 60, "%.0f dB beside a strong carrier, %d segments: listed in %d, chosen in %d of 60 looks", db, segments, listed, chosen);
        }
        int other = 0, own = 0;
        for (int l = 0; l < 60; l++) {
            const std::vector<double> p = look(-90);
            const SpectrumResult r = analysePsd(p, 1.0, segments, -0.25, true), q = analysePsd(p, 1.0, segments, 0.15, true);
            other += r.valid && r.centerHz > 0;
            own += q.valid && std::fabs(q.centerHz - 0.2) < 0.03;
        }
        CHECK(other == 0 && own == 60, "the chosen carrier is not there: another one in %d of 60 looks; chosen 0.05 beside its centre: found in %d", other, own);
    });
    // at the lowest sample rate the receiver waits for 20 ms of input at most
    jobs.add([] {
        const double fs = 2e6;
        const std::vector<cf32> x = make({0.5e6, fs, 0, 0.2, 0, 6, 0, 0, false});
        DvbsReceiver rx;
        setup(rx, fs, 0);
        DvbsTelemetry t;
        size_t fed = 0;
        while (fed < x.size() && !rx.telemetry(t, 0)) { rx.feed(&x[fed], 1000); fed += 1000; }
        CHECK((double)fed / fs < 0.022, "the first telemetry after %.3f s", (double)fed / fs);
    });
    // ---- the user chose a carrier that is not on the air yet: the other one is not received in its place, a wide one less than its own width away
    // or one of the same rate beside it, and the chosen one is received when it comes up
    struct Other { double rate, hz, chosenRate, chosenHz, up, secs; };
    for (const Other& c : {Other{1.2e6, 0.35e6, 250e3, -0.82e6, 1.5, 4.5}, Other{30e3, 145e3, 30e3, 100e3, 0, 3.0}}) for (unsigned seed = 1; seed <= 3; seed++) jobs.add([=] {
        const double fs = 2.5e6;
        std::vector<cf32> x((size_t)(fs * c.secs));
        const auto add = [&](double rate, double hz, double from, uint64_t firstPacket) {
            RunConfig rc = makeRun(2, kQpsk, 3, rate, fs, 200, c.secs);
            rc.sig.tx.rollOff = 0.20; rc.sig.seed = seed + (unsigned)(firstPacket != 0); rc.sig.cfoHz = hz;
            uint64_t pn = firstPacket;
            rc.sig.ts = [&](uint8_t* p) { testPacket(pn++, p); };
            DvbsSignal sg(rc.sig);
            std::vector<cf32> y(x.size() - (size_t)(fs * from));
            for (size_t i = 0; i < y.size(); i += 65536) sg.generate(&y[i], std::min<size_t>(65536, y.size() - i));
            double P = 0;
            for (size_t i = y.size() / 4; i < y.size() / 4 + 100000; i++) P += std::norm(y[i]);
            const float g = (float)std::sqrt(10.0 * rate / fs / (P / 1e5));          // 10 dB over noise of power 1
            for (size_t i = 0; i < y.size(); i++) x[x.size() - y.size() + i] += g * y[i];
        };
        add(c.rate, c.hz, 0, 1000000);
        if (c.up > 0) add(c.chosenRate, c.chosenHz, c.up, 0);
        std::mt19937_64 g(seed);
        dect2::normal_distribution<float> nd(0.f, std::sqrt(0.5f));
        for (cf32& v : x) { const float re = nd(g), im = nd(g); v = 0.05f * (v + cf32(re, im)); }
        DvbsReceiver rx;
        setup(rx, fs, 0);
        rx.selectCarrier(true, c.chosenHz);
        uint64_t fed = 0, own = 0, wrong = 0;
        double first = -1, found = -1;
        rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
            for (size_t i = 0; i < n; i++, p += 188) {
                const uint64_t idx = ((uint64_t)p[4] << 24) | ((uint64_t)p[5] << 16) | ((uint64_t)p[6] << 8) | p[7];
                (idx < 1000000 ? own : wrong)++;
                if (idx < 1000000 && first < 0) first = (double)fed / fs;
            }
        });
        rx.setLogCallback([&](const std::string& m) { if (found < 0 && m.find("carrier found") != std::string::npos) found = (double)fed / fs; });
        feed(rx, x, fed);
        rx.flush();
        CHECK(wrong == 0 && (found < 0 || (c.up > 0 && found > c.up)), "chosen carrier not on the air: %llu packets of the other one, a carrier found at %.2f s", (unsigned long long)wrong, found);
        CHECK(c.up == 0 || (own > 0 && first < c.up + 2.6), "chosen carrier comes up at %.1f s: %llu packets, the first at %.2f s", c.up, (unsigned long long)own, first);
        jprintf("chosen %.0f kBd at %+.0f kHz beside %.0f kBd at %+.0f kHz: up at %.1f s, first packet %.2f s\n", c.chosenRate / 1e3, c.chosenHz / 1e3, c.rate / 1e3, c.hz / 1e3, c.up, first);
    });
    {
        // a narrow carrier close to the edge of a wide one: once both were seen, the wide one alone is known not to be the chosen one
        CarrierChoice c;
        c.on = true; c.centerHz = -1.04e6;
        const std::vector<CarrierChoice::Seen> wide{{1.5e6, 5e6}}, both{{-1.04e6, 50e3}, {1.5e6, 5e6}};
        CHECK(c.find(wide, 10e6) == 0 && c.find(both, 10e6) == 0, "chosen carrier beside a wide one: not found");
        c.others = wide;
        CHECK(c.find(wide, 10e6) == -1 && c.find(both, 10e6) == 0, "chosen carrier beside a wide one seen before: the wide one is taken for it");
    }
    // ---- the chosen carrier (50 ksym/s, 10 dB, chosen at +100 kHz) is not where it was
    struct Part { double hz, from, to, drift; };        // drift in Hz/s
    struct Moved { const char* name; std::vector<Part> parts; double secs; bool inverted = false; };
    const std::vector<Moved> moved{
        {"moved before the start", {{160e3, 0, 7, 0}}, 7},
        {"drifts by 1 kHz/s", {{100e3, 0, 20, 1000}}, 20},
        {"a gap and a jump", {{100e3, 0, 6, 0}, {160e3, 8, 14, 0}}, 14},
        {"another one in its place, then the chosen one", {{160e3, 0, 14, 0}, {100e3, 6, 14, 0}}, 14},
        {"inverted, drifts by 1 kHz/s", {{100e3, 0, 12, 1000}}, 12, true}};
    for (size_t k = 0; k < moved.size(); k++) jobs.add([&moved, k] {
        const Moved& m = moved[k];
        const double fs = 2e6, rs = 50e3;
        double bitrate = 0;
        std::vector<cf32> x((size_t)(fs * m.secs));
        for (size_t q = 0; q < m.parts.size(); q++) {
            const Part& p = m.parts[q];
            RunConfig rc = makeRun(2, kQpsk, 3, rs, fs, 200, m.secs);
            rc.sig.tx.rollOff = 0.20; rc.sig.seed = 1 + (unsigned)q; rc.sig.cfoHz = m.inverted ? -p.hz : p.hz;
            uint64_t pn = 1000000 * q;
            rc.sig.ts = [&](uint8_t* t) { testPacket(pn++, t); };
            bitrate = dvbsNetBitrate(rc.sig.tx);
            DvbsSignal sg(rc.sig);
            std::vector<cf32> y((size_t)(fs * (p.to - p.from)));
            for (size_t i = 0; i < y.size(); i += 65536) sg.generate(&y[i], std::min<size_t>(65536, y.size() - i));
            double P = 0;
            for (size_t i = y.size() / 2; i < y.size() / 2 + 100000; i++) P += std::norm(y[i]);
            const float g = (float)std::sqrt(10.0 * rs / fs / (P / 1e5));
            for (size_t i = 0; i < y.size(); i++) {
                const double t = (double)i / fs, turns = 0.5 * p.drift * t * t, a = 2 * 3.14159265358979 * (turns - std::floor(turns));
                x[(size_t)(fs * p.from) + i] += g * (m.inverted ? std::conj(y[i]) : y[i]) * cf32((float)std::cos(a), (float)std::sin(a));
            }
        }
        std::mt19937_64 g(k + 1);
        dect2::normal_distribution<float> nd(0.f, std::sqrt(0.5f));
        for (cf32& v : x) { const float re = nd(g), im = nd(g); v = 0.05f * (v + cf32(re, im)); }
        DvbsReceiver rx;
        setup(rx, fs, 0);
        rx.selectCarrier(true, 100e3);
        uint64_t fed = 0;
        // all by the time a packet was sent: when it is delivered depends on how fast the decoder threads get on (a busy computer: 1.7 s, no packet lost)
        double first[2] = {-1, -1}, last = 0, longest = 0;         // the first packet received of each part; the longest time without one
        int found = 0;
        rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
            for (size_t i = 0; i < n; i++, p += 188) {
                const uint64_t idx = ((uint64_t)p[4] << 24) | ((uint64_t)p[5] << 16) | ((uint64_t)p[6] << 8) | p[7];
                const size_t part = idx < 1000000 ? 0 : 1;
                const double sent = m.parts[part].from + (double)(idx % 1000000) * 1504 / bitrate;
                if (first[part] < 0) first[part] = sent;
                if (last > 0) longest = std::max(longest, sent - last);
                last = sent;
            }
        });
        rx.setLogCallback([&](const std::string& t) { found += t.find("carrier found") != std::string::npos; });
        feed(rx, x, fed);
        rx.flush();
        jprintf("chosen carrier %s: first packets %.2f, %.2f s, last %.2f s, longest without %.2f s\n", m.name, first[0], first[1], last, longest);
        CHECK(first[0] >= 0 && first[0] < 3 && last > m.secs - 1.5, "chosen carrier %s: first packet %.2f s, last %.2f s", m.name, first[0], last);
        if (m.parts.size() > 1) CHECK(first[1] >= 0 && first[1] < m.parts[1].from + 4, "chosen carrier %s: the first packet after it %.2f s", m.name, first[1]);
        if (m.inverted) {
            DvbsTelemetry t;
            const double at = m.parts[0].hz + m.parts[0].drift * m.secs;
            CHECK(rx.telemetry(t, 0) && t.inverted && std::fabs(t.cfoHz - at) < 1000, "an inverted carrier at %.0f Hz is shown at %.0f Hz", at, t.cfoHz);
        }
        if (k != 1) return;
        CHECK(longest < 0.1 && found == 1, "chosen carrier %s: %.2f s without a packet, found %d times", m.name, longest, found);
        // chosen again, as at first and where it is now: it goes on
        rx.selectCarrier(true, 100e3);
        rx.selectCarrier(true, 120e3);
        const std::vector<cf32> tail(1000);
        rx.feed(tail.data(), tail.size());
        rx.flush();
        DvbsTelemetry t;
        CHECK(rx.telemetry(t, 0) && t.state == 2 && t.carrierPickHz == 120e3, "chosen again after a drift: state %d", t.state);
    });
    {
        // one carrier a little beside the chosen place is the chosen one that moved; a neighbour or one of several is not
        CarrierChoice c;
        c.on = true; c.centerHz = 100e3;
        CHECK(c.findMoved({{160e3, 50e3}}, 2e6) == 0 && c.find({{160e3, 50e3}}, 2e6) == -1, "a carrier that moved: not taken");
        CHECK(c.findMoved({{160e3, 50e3}, {-300e3, 50e3}}, 2e6) == -1, "one of two carriers beside the chosen place is taken");
        CHECK(c.findMoved({{250e3, 100e3}}, 10e6) == -1, "the neighbour in a row of carriers is taken");
        c.rateHz = 50e3;
        CHECK(c.findMoved({{190e3, 100e3}}, 10e6) == -1, "a carrier of another rate is taken");
        c.others = {{160e3, 50e3}};
        CHECK(c.findMoved({{160e3, 50e3}}, 2e6) == -1, "a carrier seen beside the chosen one is taken for it");
    }
    jobs.run();
    if (!fails) printf("dvbs noise: all passed\n");
    return fails ? 1 : 0;
}
