// DVB-S2 carrier loop: it takes the data symbols in blocks. The blocks belong to the frame, not to the portions in which the symbols come in: the
// same symbols in other portions give the same packets, the same noise figure and the same carrier frequency to the last bit.
#include "dect2/dvbs/dvbs_testkit.h"
#include "dect2/dvbs/dvbs_tx.h"
#include "../../core/src/dvbs/dvbs_s2hunt.h"
#include "../../core/src/dvbs/dvbs_s2rx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

using namespace dect2;
using namespace dect2::dvbs;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

struct Got { std::vector<uint8_t> ts; S2Stats st; };

static Got receive(const std::vector<cf32>& x, double rs, size_t portion) {
    Got g;
    S2Rx rx;
    rx.setSymbolRate(rs); rx.setBlocking(true);
    rx.setPacketCallback([&](const uint8_t* p, size_t n, double) { g.ts.insert(g.ts.end(), p, p + 188 * n); });
    const size_t win = 110000;
    const S2HuntResult h = s2Hunt(x.data(), win);
    if (!h.ok) return g;
    rx.start(h, x.data(), win);
    for (size_t at = win; at < x.size(); at += portion) rx.push(x.data() + at, std::min(portion, x.size() - at));
    rx.drain();
    g.st = rx.stats();
    return g;
}

int main() {
    const struct { const char* name; int mod, rate; bool pilots; double rs; } cases[] = {
        {"8PSK 2/3, pilots, 10 Msym/s", k8psk, 5, true, 10e6}, {"QPSK 9/10, 1 Msym/s", kQpsk, 10, false, 1e6}, {"16APSK 2/3, pilots, 1 Msym/s", k16apsk, 5, true, 1e6}};
    for (const auto& c : cases) {
        DvbsTxConfig t;
        t.standard = 2; t.mod = c.mod; t.rate = c.rate; t.pilots = c.pilots; t.symbolRate = c.rs;
        uint64_t pn = 0;
        auto tx = makeDvbsTx(t, [&](uint8_t* p) { testPacket(pn++, p); });
        std::vector<cf32> x(600000);
        tx->generate(x.data(), x.size());
        std::mt19937 rg(7);
        std::normal_distribution<float> nd(0.f, (float)std::sqrt(0.5 * std::pow(10.0, -0.1 * (s2QefEsN0(c.mod, c.rate, false) + 2))));
        for (size_t i = 0; i < x.size(); i++) x[i] = x[i] * std::polar(1.f, (float)std::fmod(0.003 * (double)i, 6.283185307179586)) + cf32(nd(rg), nd(rg));
        const Got a = receive(x, c.rs, 65536);
        CHECK(a.ts.size() > 188 * 100, "%s: only %d packets", c.name, (int)(a.ts.size() / 188));
        for (size_t portion : {(size_t)1, (size_t)1001, (size_t)30011}) {
            const Got b = receive(x, c.rs, portion);
            CHECK(a.ts == b.ts, "%s: other packets in portions of %d (%d, not %d)", c.name, (int)portion, (int)(b.ts.size() / 188), (int)(a.ts.size() / 188));
            CHECK(a.st.merDb == b.st.merDb && a.st.carrierRadPerSym == b.st.carrierRadPerSym, "%s: other numbers in portions of %d: %.9f dB, not %.9f; %.12f a symbol, not %.12f",
                  c.name, (int)portion, (double)b.st.merDb, (double)a.st.merDb, b.st.carrierRadPerSym, a.st.carrierRadPerSym);
        }
    }
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
