// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ExpressLRS on all hop channels: weak packets, two at once, block sizes, the end of a recording, samples that are not numbers, and the processor time
// against one channel's filter and demodulators in the same run.
#include "dect2/rclink/rc_rx.h"
#include "rc_test_gen.h"
#include <cmath>
#include <ctime>
#include <limits>
#include <set>
using namespace dect2;
using namespace dect2::rclink;
using namespace rctest;
#include "../common/test_util.h"

static double gFs = 8e6;
static const std::vector<uint8_t> kUid = [] { const auto u = elrsUidFromPhrase("onair test"); return std::vector<uint8_t>(u.begin(), u.end()); }();

static lora::Params params(int sf) {
    lora::Params p;
    p.sf = sf; p.bwHz = 500000; p.cr = 7; p.preamble = sf >= 8 ? 10 : 8; p.syncWord = 0x12; p.crc = false; p.implicitHdr = true; p.implicitLen = 8;
    return p;
}
static std::vector<uint8_t> packet(int id) {
    std::vector<uint8_t> v = {0, (uint8_t)id, 0xCD, 0x12, 0x34, 0x56, 0x80, 0};
    const uint16_t c = elrsCrc(14, kElrsCrc14Poly, v.data(), 7, (uint16_t)(elrsCrcInit(kUid[4], kUid[5]) ^ 9));
    v[0] = (uint8_t)((c >> 8) << 2); v[7] = (uint8_t)c;
    return v;
}
static double channelHz(int i) { const auto& d = rcElrsDomains()[2]; return d.startHz + i * (d.stopHz - d.startHz) / (d.channels - 1) - 0.5 * (d.startHz + d.stopHz); }
static void add(std::vector<cf32>& x, int id, int sf, double at, int channel, double cfo, double snrDb, bool inv) {
    std::vector<cf32> part((size_t)((lora::airSeconds(params(sf), 8) + 0.001) * gFs), cf32(0, 0));
    const size_t o = (size_t)(at * gFs);
    addLora(part, gFs, params(sf), packet(id), 0.0, channelHz(channel) + cfo, (float)std::sqrt(500e3 / gFs * std::pow(10, snrDb / 10)), inv);
    for (size_t i = 0; i < part.size() && o + i < x.size(); i++) x[o + i] += part[i];
}
static std::multiset<std::string> packets(const std::vector<cf32>& x, size_t block) {
    RcLinkReceiver rx; rx.setProtocols(Elrs); rx.setElrsDomain(2); rx.setBindingPhrase("onair test"); rx.configure(gFs);
    for (size_t i = 0; i < x.size(); i += block) rx.feed(x.data() + i, std::min(block, x.size() - i));
    rx.flush();
    RcTelemetry t; rx.telemetry(t, ~0ull);
    std::multiset<std::string> s;
    for (const auto& f : t.frames) s.insert(f.hex);
    return s;
}
static int heard(const std::multiset<std::string>& s, int from, int to) { int n = 0; for (int i = from; i < to; i++) n += s.count(hexOf(packet(i).data(), 8)) > 0; return n; }

int main() {
    const float unit = (float)std::sqrt(0.5);
    std::vector<cf32> noise((size_t)(0.25 * gFs), cf32(0, 0));
    addNoise(noise, unit);
    {   // weak packets (1.5 to 2 dB above where half of them are lost), at any moment, in pairs on two channels, both polarities
        const double snr[4] = {-3, -6, -9, -12};
        for (int sf = 6; sf <= 9; sf++) {
            const double gap = lora::airSeconds(params(sf), 8) + 0.0041;
            std::vector<cf32> x((size_t)((12 * gap + 0.004) * gFs), cf32(0, 0));
            for (int i = 0; i < 24; i++) add(x, i, sf, 0.001 + (i / 2) * gap + i * 37e-6, (i * 5 + (i & 1) * 4) % 13, (i % 3 - 1) * 60e3, snr[sf - 6], i % 4 > 1);
            addNoise(x, unit, 11);
            const auto a = packets(x, 65536);
            CHECK(heard(a, 0, 24) >= 21, "SF%d at %.0f dB: %d of 24 packets", sf, snr[sf - 6], heard(a, 0, 24));
            if (sf == 7) CHECK(packets(x, 4096) == a && packets(x, x.size()) == a, "blocks of 4096 samples and of everything at once give the same packets");
        }
    }
    for (const double rate : {2.4e6, 10e6}) {   // 2.4 and 2.5 samples per chip: the chips are made between the samples
        gFs = rate;
        for (int sf = 6; sf <= 9; sf += 3) {
            const double gap = lora::airSeconds(params(sf), 8) + 0.0021;
            std::vector<cf32> x((size_t)((12 * gap + 0.004) * gFs), cf32(0, 0));
            for (int i = 0; i < 12; i++) add(x, i, sf, 0.001 + i * gap + i * 37e-6, 5 + i % 3, (i % 3 - 1) * 60e3, sf == 6 ? -2 : -11, i % 4 > 1);
            addNoise(x, unit, 13);
            const int n = heard(packets(x, 65536), 0, 12);
            CHECK(n >= 11, "SF%d at %.1f Msps: %d of 12 packets", sf, gFs / 1e6, n);
        }
        gFs = 8e6;
    }
    {   // the shortest preamble at its threshold, on the channel and 100 kHz beside it
        const double gap = lora::airSeconds(params(6), 8) + 0.0021;
        std::vector<cf32> x((size_t)((60 * gap + 0.004) * gFs), cf32(0, 0));
        for (int i = 0; i < 60; i++) add(x, i, 6, 0.001 + i * gap + i * 37e-6, (i * 5) % 13, (i % 3 - 1) * 100e3, -4, i % 4 > 1);
        addNoise(x, unit, 12);
        const int n = heard(packets(x, 65536), 0, 60);
        std::printf("SF6 at -4 dB: %d of 60\n", n);
        CHECK(n >= 52, "SF6 at -4 dB: %d of 60 packets", n);
    }
    {   // the stream's clock: a setter and a flush in the middle, and packets that end at almost the same moment, the later one on the channel that is seen to first
        gFs = 2.4e6;
        std::vector<cf32> x((size_t)(3.3 * gFs), cf32(0, 0));
        std::vector<double> end;
        const auto send = [&](int sf, double to, int channel) { add(x, (int)end.size(), sf, to - lora::airSeconds(params(sf), 8), channel, 0, 10, false); end.push_back(to); };
        for (int i = 0; i < 59; i++) { const double to = 0.05 + 0.05001 * i; send(6, to, 5); send(6, to - 1e-4, 7); }
        addNoise(x, unit);
        RcLinkReceiver rx; rx.setProtocols(Elrs); rx.setElrsDomain(2); rx.setBindingPhrase("onair test"); rx.configure(gFs);
        const size_t block = 24000, retune = (size_t)(1.52 * gFs) / block * block, stop = (size_t)(2.52 * gFs) / block * block;
        for (size_t i = 0; i < x.size(); i += block) {
            if (i == retune) rx.setCenterHz(0.5 * (rcElrsDomains()[2].startHz + rcElrsDomains()[2].stopHz));   // the frequency assumed before
            if (i == stop) rx.flush();
            rx.feed(x.data() + i, std::min(block, x.size() - i));
        }
        RcTelemetry t; rx.telemetry(t, ~0ull);
        double worst = 0; int n = 0; bool ordered = true;
        for (size_t f = 0; f < t.frames.size(); f++) {
            ordered = ordered && (f == 0 || t.frames[f].timeSec <= t.frames[f - 1].timeSec);
            for (size_t i = 0; i < end.size(); i++)
                if (t.frames[f].hex == hexOf(packet((int)i).data(), 8)) { worst = std::max(worst, std::fabs(t.frames[f].timeSec - end[i])); n++; }
        }
        float graph = 0;
        for (const float v : t.elrsPerSec) graph += v;
        std::printf("time: %d of %d packets, worst error %.1f ms, graph %.0f\n", n, (int)end.size(), worst * 1e3, graph);
        CHECK(n == (int)end.size(), "%d of %d packets", n, (int)end.size());
        CHECK(worst < 0.001, "a packet's time is %.1f ms off", worst * 1e3);
        CHECK(graph == (float)end.size(), "the graph holds %.0f of %d packets", graph, (int)end.size());
        CHECK(ordered, "the packets are listed in the order of their time");
        gFs = 8e6;
    }
    {   // the frequency shown, in both polarities
        const double gap = lora::airSeconds(params(7), 8) + 0.002, cfo[2] = {40e3, -60e3};
        std::vector<cf32> x((size_t)((8 * gap + 0.004) * gFs), cf32(0, 0));
        for (int i = 0; i < 8; i++) add(x, i, 7, 0.001 + i * gap, i, cfo[i / 2 % 2], 10, i & 1);
        addNoise(x, unit);
        RcLinkReceiver rx; rx.setProtocols(Elrs); rx.setElrsDomain(2); rx.setBindingPhrase("onair test"); rx.configure(gFs);
        rx.feed(x.data(), x.size()); rx.flush();
        RcTelemetry t; rx.telemetry(t, ~0ull);
        CHECK(t.frames.size() == 8, "%zu of 8 packets", t.frames.size());
        for (const auto& f : t.frames)
            for (int i = 0; i < 8; i++)
                if (f.hex == hexOf(packet(i).data(), 8)) CHECK(std::fabs(f.freqHz - channelHz(i) - cfo[i / 2 % 2]) < 2000, "packet %d%s is shown %.1f kHz off", i, i & 1 ? " (inverted)" : "", (f.freqHz - channelHz(i) - cfo[i / 2 % 2]) / 1e3);
    }
    {   // a recording that ends with the packet, and one sample at a time
        std::vector<cf32> x((size_t)((0.002 + lora::airSeconds(params(6), 8)) * gFs), cf32(0, 0));
        add(x, 77, 6, 0.002, 3, 400, 5, false);
        addNoise(x, unit);
        CHECK(heard(packets(x, 8192), 77, 78) == 1, "a packet that ends with the recording");
        CHECK(heard(packets(x, 1), 77, 78) == 1, "one sample at a time");
        // samples that are not numbers, before and within the packet
        x[5000] = cf32(std::numeric_limits<float>::quiet_NaN(), 0); x[9000] = cf32(0, std::numeric_limits<float>::infinity());
        for (size_t i = 20000; i < 20004; i++) x[i] = cf32(std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN());
        CHECK(heard(packets(x, 8192), 77, 78) == 1, "a packet with samples that are not numbers");
    }
    {   // processor time in noise: 13 channels in both polarities against one channel in one polarity with a demodulator per setting
        const auto time = [](const auto& f) { double best = 1e9; for (int i = 0; i < 3; i++) { const std::clock_t a = std::clock(); f(); best = std::min(best, (double)(std::clock() - a)); } return best; };
        const double all = time([&] { packets(noise, 65536); });
        const double single = time([&] {
            lora::Channelizer ch(gFs, channelHz(3), 500000);
            lora::ChanBuf buf; buf.clear(0);
            auto cs = std::make_shared<lora::ChipStream>(ch.outRate() / 500000);
            std::vector<std::unique_ptr<lora::Demod>> dm;
            for (int sf : {6, 7, 8, 9, 6}) { dm.push_back(std::make_unique<lora::Demod>(params(sf), ch.outRate(), 1, cs)); dm.back()->reset(0); }
            std::vector<lora::RxFrame> out;
            for (size_t i = 0; i < noise.size(); i += 65536) {
                ch.process(noise.data() + i, std::min<size_t>(65536, noise.size() - i), buf);
                cs->extend(buf);
                int64_t keep = buf.end();
                for (auto& d : dm) { d->process(buf, out); keep = std::min(keep, d->oldestNeeded()); }
                buf.trim(keep); cs->trimToSample(keep);
            }
        });
        std::printf("noise: all channels cost %.1f times one\n", all / single);
        CHECK(all < 7 * single, "26 channels cost %.1f times one", all / single);
    }
    return testSummary("rclink_elrsfront");
}
