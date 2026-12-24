// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV recording: the generator's PAL signal is received while the recorder runs, once as one .mkv with picture and sound and once as a picture
// .mkv plus a .flac / .wav; the files are read back with FFmpeg and checked for the picture count, the picture size and the sound length.
#include "dect2/atv/atv_rec.h"
#include "dect2/atv/atv_testkit.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
}
#ifdef _WIN32
#include <process.h>
#define GETPID _getpid
#else
#include <unistd.h>
#define GETPID getpid
#endif

using namespace dect2;
using namespace dect2::atvkit;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

struct Back { bool ok = false; int vFrames = 0, w = 0, h = 0; long long aSamples = 0; int aRate = 0, aCh = 0; double vStart = -1, aStart = -1; std::string vCodec, aCodec; };

// every picture packet and every decoded sound sample of the file
static Back readBack(const std::string& path) {
    Back b;
    AVFormatContext* ic = nullptr;
    if (avformat_open_input(&ic, path.c_str(), nullptr, nullptr) < 0) return b;
    avformat_find_stream_info(ic, nullptr);
    AVCodecContext* ax = nullptr; int ai = -1, vi = -1;
    for (unsigned i = 0; i < ic->nb_streams; i++) {
        AVCodecParameters* cp = ic->streams[i]->codecpar;
        if (cp->codec_type == AVMEDIA_TYPE_VIDEO && vi < 0) { vi = (int)i; b.w = cp->width; b.h = cp->height; b.vCodec = avcodec_get_name(cp->codec_id); }
        if (cp->codec_type == AVMEDIA_TYPE_AUDIO && ai < 0) {
            ai = (int)i; b.aRate = cp->sample_rate; b.aCh = cp->ch_layout.nb_channels; b.aCodec = avcodec_get_name(cp->codec_id);
            const AVCodec* c = avcodec_find_decoder(cp->codec_id);
            ax = avcodec_alloc_context3(c); avcodec_parameters_to_context(ax, cp); avcodec_open2(ax, c, nullptr);
        }
    }
    AVPacket* pk = av_packet_alloc(); AVFrame* fr = av_frame_alloc();
    while (av_read_frame(ic, pk) >= 0) {
        AVStream* s = ic->streams[pk->stream_index];
        const double t = pk->pts == AV_NOPTS_VALUE ? -1 : pk->pts * av_q2d(s->time_base);
        if (pk->stream_index == vi) { if (b.vStart < 0) b.vStart = t; b.vFrames++; }
        else if (pk->stream_index == ai && ax) {
            if (b.aStart < 0) b.aStart = t;
            if (avcodec_send_packet(ax, pk) >= 0) while (avcodec_receive_frame(ax, fr) >= 0) b.aSamples += fr->nb_samples;
        }
        av_packet_unref(pk);
    }
    if (ax) { avcodec_send_packet(ax, nullptr); while (avcodec_receive_frame(ax, fr) >= 0) b.aSamples += fr->nb_samples; avcodec_free_context(&ax); }
    av_frame_free(&fr); av_packet_free(&pk); avformat_close_input(&ic);
    b.ok = true;
    return b;
}

static std::string tmpBase(const char* tag) {
    const char* t = getenv("TMPDIR"); if (!t) t = getenv("TEMP"); if (!t) t = "/tmp";
    return std::string(t) + "/onair_atvrec_" + std::to_string((int)GETPID()) + "_" + tag;
}

int main() {
    AtvGenConfig c; c.sys = kAtvG; c.colour = kAtvPal; c.cnrDb = 45; c.rate = 10e6; c.sound = 4;
    struct Case { const char* tag; AtvRecOptions o; };
    AtvRecOptions one; one.oneFile = true; one.flac = true;
    AtvRecOptions sep; sep.oneFile = false; sep.flac = false;
    AtvRecOptions pic; pic.sound = false;
    AtvRecOptions snd; snd.picture = false; snd.oneFile = false; snd.flac = true;
    const Case cases[] = {{"one", one}, {"sep", sep}, {"pic", pic}, {"snd", snd}};
    for (const Case& k : cases) {
        const std::string base = tmpBase(k.tag);
        std::string err;
        AtvRecorder& rec = AtvRecorder::instance();
        CHECK(rec.start(base, k.o, err), "%s: start: %s", k.tag, err.c_str());
        if (!rec.active()) continue;
        const Run r = run(c, 4.0);
        rec.stop();
        const AtvRecStats st = rec.stats();
        CHECK(!st.active && st.error.empty(), "%s: stats active %d error '%s'", k.tag, (int)st.active, st.error.c_str());
        const double secs = 4.0, fps = 25.0;
        const size_t want = (k.o.picture && k.o.sound && k.o.oneFile) ? 1 : (k.o.picture && k.o.sound ? 2 : 1);
        CHECK(st.paths.size() == want, "%s: %zu files, expected %zu", k.tag, st.paths.size(), want);
        for (const std::string& p : st.paths) {
            const Back b = readBack(p);
            printf("%s: %s picture %d frames %dx%d %s, sound %lld samples %d Hz %d ch %s\n", k.tag, p.c_str(), b.vFrames, b.w, b.h, b.vCodec.c_str(), b.aSamples, b.aRate, b.aCh, b.aCodec.c_str());
            CHECK(b.ok, "%s: %s does not open", k.tag, p.c_str());
            const bool hasPic = b.vFrames > 0, hasSnd = b.aSamples > 0;
            const bool mkv = p.size() > 4 && p.compare(p.size() - 4, 4, ".mkv") == 0;
            CHECK(hasPic == mkv, "%s: picture present %d in %s", k.tag, (int)hasPic, p.c_str());
            if (k.o.oneFile && k.o.picture && k.o.sound) CHECK(hasSnd, "%s: the shared file has no sound", k.tag);
            if (hasPic) {
                CHECK(b.w == 768 && b.h == 576, "%s: picture %dx%d", k.tag, b.w, b.h);
                CHECK(b.vCodec == "mpeg2video", "%s: picture codec %s", k.tag, b.vCodec.c_str());
                CHECK(b.vFrames == (int)st.frames, "%s: %d pictures in the file, %llu written", k.tag, b.vFrames, (unsigned long long)st.frames);
                CHECK(b.vFrames >= (int)(0.6 * secs * fps) && b.vFrames <= (int)(secs * fps) + 2, "%s: %d pictures in %.0f s of PAL", k.tag, b.vFrames, secs);
                CHECK(st.dropped == 0, "%s: %llu pictures dropped", k.tag, (unsigned long long)st.dropped);
            }
            if (hasSnd) {
                CHECK(b.aRate == 48000 && b.aCh == 2, "%s: sound %d Hz %d ch", k.tag, b.aRate, b.aCh);
                CHECK(std::llabs(b.aSamples - (long long)r.audio.size()) <= 1920, "%s: %lld sound samples, the receiver made %zu (one picture is 1920)", k.tag, b.aSamples, r.audio.size());
                CHECK(b.aCodec == (k.o.flac ? "flac" : "pcm_s16le"), "%s: sound codec %s", k.tag, b.aCodec.c_str());
            }
            if (hasPic && hasSnd) CHECK(std::fabs(b.vStart - b.aStart) < 0.5, "%s: picture starts at %.3f s, sound at %.3f s", k.tag, b.vStart, b.aStart);
            std::remove(p.c_str());
        }
        CHECK(k.o.sound ? r.audio.size() > 48000 * 3 : true, "%s: the receiver made %zu sound samples", k.tag, r.audio.size());
    }
    // The first sound block can arrive after the first picture but start two PAL frames earlier.
    {
        AtvRecorder& rec = AtvRecorder::instance();
        std::string err;
        const bool started = rec.start(tmpBase("origin"), one, err);
        CHECK(started, "origin: start: %s", err.c_str());
        if (started) {
            auto f = std::make_shared<AtvFrame>();
            f->width = 160; f->height = 120; f->fieldRate = 50;
            f->rgba.resize(f->width * f->height * 4, 128);
            const std::vector<float> samples(4800);
            AtvRecorder::offerFrame(f, 1.08);
            AtvRecorder::offerAudio(samples.data(), nullptr, samples.size(), 1.10);
            AtvRecorder::offerFrame(f, 1.12);
            rec.stop();
            const AtvRecStats st = rec.stats();
            CHECK(st.error.empty() && st.paths.size() == 1, "origin: shared recording: %s", st.error.c_str());
            for (const auto& path : st.paths) {
                const Back b = readBack(path);
                CHECK(b.ok && b.vFrames == 2 && b.aSamples == 4800, "origin: %d pictures, %lld samples", b.vFrames, b.aSamples);
                CHECK(b.aStart >= 0 && std::fabs(b.vStart - b.aStart - 0.08) < 0.002, "origin: picture %.3f s, sound %.3f s", b.vStart, b.aStart);
                std::remove(path.c_str());
            }
        }
    }
    printf(fails ? "atv_rec: %d FAILED\n" : "atv_rec: ok\n", fails);
    return fails ? 1 : 0;
}
