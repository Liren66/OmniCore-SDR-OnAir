// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-T from a radio that is tuned exactly right: the pilot in the middle of the signal then stands at 0 Hz, and the filter that takes out the
// radio's own spike there takes the pilot too. The channel around it must still be measured right, with and without a spike. It used to come
// out many decibels too weak, so a few carriers were wrong in every symbol and kept the Viterbi decoder busy on a clean signal.
#include "dect2/dsp/gen_util.h"
#include "dect2/dvbt/dvbt_gen.h"
#include "dect2/dvbt/dvbt_rx.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <vector>
using namespace dect2;

static void check(const char* name, int mode, double cfoHz, double spikeDb) {   // spikeDb: over one carrier
    dvbt::Params p;
    p.mode = mode; p.mod = dvbt::k64Qam; p.guard = dvbt::kGi4; p.crHp = p.crLp = dvbt::kR78;
    dvbt::Generator gen(p);
    std::vector<cf32> x, y;
    for (int s = 0; s < 68 * (mode == dvbt::k8K ? 5 : 20); s++) { gen.nextSymbol(y); x.insert(x.end(), y.begin(), y.end()); }
    double power = 0;
    for (const cf32& v : x) power += std::norm(v);
    power /= (double)x.size();
    const double fn = 64e6 / 7, K = dvbt::carriersK(mode);
    const cf32 spike((float)std::sqrt(power / K * std::pow(10.0, spikeDb / 10)), 0.f);
    genutil::NoiseSource noise(5);
    for (size_t i = 0; i < x.size(); i++) x[i] *= cf32(std::polar(1.0, 2 * M_PI * cfoHz / fn * (double)i));
    noise.add(x.data(), x.size(), (float)std::sqrt(0.5 * power * 1e-3));   // 30 dB below the signal
    for (cf32& v : x) v += spike;
    DvbtReceiver rx;
    rx.configure(fn, 8);
    size_t good = 0, bad = 0;
    rx.setPacketCallback([&](const uint8_t* q, size_t n, double) { for (size_t i = 0; i < n; i++) (q[188 * i + 1] & 0x80 ? bad : good)++; });
    for (size_t i = 0; i < x.size(); i += 16384) rx.feed(&x[i], std::min<size_t>(16384, x.size() - i));
    rx.flush();
    RxTelemetry t;
    CHECK(rx.telemetry(t, 0) && t.chMagDb.size() > 1000, "%s: no channel", name);
    if (t.chMagDb.size() <= 1000) return;
    std::vector<float> h = t.chMagDb;
    std::nth_element(h.begin(), h.begin() + (std::ptrdiff_t)(h.size() / 2), h.end());
    const float usual = h[h.size() / 2];
    float worst = 0;
    const size_t mid = t.chMagDb.size() / 2;
    for (size_t k = mid - 20; k <= mid + 20; k++) worst = std::max(worst, std::fabs(t.chMagDb[k] - usual));
    printf("  %s: %.2f dB off around the middle, %zu good packets, %zu bad\n", name, worst, good, bad);
    CHECK(worst < 0.8f, "%s: the channel around the middle is %.1f dB off", name, worst);
    CHECK(good > 1000 && bad == 0, "%s: %zu good packets, %zu bad", name, good, bad);
}

int main() {
    check("8K", dvbt::k8K, 0, -100);
    check("8K, 3 Hz off", dvbt::k8K, 3, -100);
    check("8K, a spike of 30 dB", dvbt::k8K, 0, 30);
    check("8K, 100 Hz off, a spike of 30 dB", dvbt::k8K, 100, 30);
    check("2K", dvbt::k2K, 0, -100);
    check("2K, a spike of 30 dB", dvbt::k2K, 0, 30);
    return testSummary("dvbt middle");
}
