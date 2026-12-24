// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/atv/atv_rec.h"
#include "dect2/atv/atv_tel.h"
#include "dect2/common/diag.h"
#include "dect2/common/thread_name.h"
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/channel_layout.h>
#include <libavutil/imgutils.h>
#include <libswscale/swscale.h>
}
#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <mutex>
#include <thread>

namespace dect2 {

namespace {
constexpr int kRate = 48000;
constexpr size_t kMaxQueuedFrames = 30;   // ~1.3 MB each; the encoder is much faster than this on any machine that runs the receiver

// the frame rates MPEG-2 can carry
struct Fps { int num, den; };
constexpr Fps kFps[] = {{24000, 1001}, {24, 1}, {25, 1}, {30000, 1001}, {30, 1}, {50, 1}, {60000, 1001}, {60, 1}};
Fps snapFps(double hz) {
    Fps best = kFps[2]; double bd = 1e9;
    for (const Fps& f : kFps) { const double d = std::fabs((double)f.num / f.den - hz); if (d < bd) { bd = d; best = f; } }
    return best;
}

int16_t toS16(float v) { return (int16_t)std::lrintf(std::max(-1.f, std::min(1.f, v)) * 32767.f); }
}  // namespace

struct AtvRecorder::Impl {
    AtvRecOptions opt;
    std::string base, err;

    // ---- shared with the receiver thread (m)
    std::mutex m;
    std::condition_variable cv;
    struct InFrame { std::shared_ptr<const AtvFrame> f; double t; };
    std::deque<InFrame> frames;
    std::vector<int16_t> aq;           // interleaved stereo waiting for the worker
    double aStartT = 0; bool haveA = false;   // the receiver clock at the first sound sample
    bool haveT0 = false; double t0 = 0;
    bool stopping = false;
    uint64_t dropped = 0;
    std::thread th;

    // ---- worker only
    struct Out { AVFormatContext* oc = nullptr; AVStream *vs = nullptr, *as = nullptr; bool header = false; std::string path; };
    Out vOut, aOut;                    // one file: only vOut is used for both; separate: vOut picture, aOut sound
    Out* soundOut = nullptr;
    AVCodecContext *vx = nullptr, *ax = nullptr;
    SwsContext* sws = nullptr;
    AVFrame* vf = nullptr; AVFrame* af = nullptr;
    int W = 0, H = 0; Fps fps{25, 1};
    bool vOpen = false, aOpen = false;
    int64_t nextIdx = 0, vBase = 0, aPts = 0, aOff = 0;
    std::shared_ptr<const AtvFrame> last;
    std::vector<int16_t> apend;
    int aFrameSize = 1024;
    uint64_t written = 0, nFrames = 0, aSamples = 0;
    std::vector<std::string> paths;
    std::string werr;
    mutable std::mutex sm;             // the stats the interface reads
    AtvRecStats st;

    void fail(const std::string& s) { if (werr.empty()) werr = s; }

    void publishStats() {
        std::lock_guard<std::mutex> lk(sm);
        st.frames = nFrames; st.bytes = written; st.paths = paths; st.error = werr;
        st.seconds = nFrames ? (double)nextIdx * fps.den / fps.num - (double)vBase * fps.den / fps.num : (double)aSamples / kRate;
    }

    bool openOut(Out& o, const char* fmt, const std::string& ext) {
        o.path = base + ext;
        if (avformat_alloc_output_context2(&o.oc, nullptr, fmt, o.path.c_str()) < 0 || !o.oc) { fail(std::string("this FFmpeg cannot write ") + fmt + " files"); return false; }
        return true;
    }

    void writePackets(AVCodecContext* cx, Out& o, AVStream* s) {
        AVPacket* pk = av_packet_alloc();
        while (avcodec_receive_packet(cx, pk) >= 0) {
            av_packet_rescale_ts(pk, cx->time_base, s->time_base);
            pk->stream_index = s->index;
            written += (uint64_t)pk->size;
            if (av_interleaved_write_frame(o.oc, pk) < 0) fail("the disk write failed");
            av_packet_unref(pk);
        }
        av_packet_free(&pk);
    }

    // the video encoder and its stream, once the picture size and rate are known
    bool openVideo(const AtvFrame& f, Fps r) {
        const AVCodec* c = avcodec_find_encoder(AV_CODEC_ID_MPEG2VIDEO);
        if (!c) { fail("this FFmpeg has no MPEG-2 video encoder"); return false; }
        W = f.width & ~1; H = f.height & ~1; fps = r;
        vx = avcodec_alloc_context3(c);
        vx->width = W; vx->height = H; vx->pix_fmt = AV_PIX_FMT_YUV420P;
        vx->time_base = AVRational{fps.den, fps.num}; vx->framerate = AVRational{fps.num, fps.den};
        vx->bit_rate = (int64_t)W * H * 14;   // ~6 Mbit/s at 768 x 576: noisy off-air pictures need room
        vx->gop_size = 12; vx->max_b_frames = 0;
        vx->sample_aspect_ratio = AVRational{1, 1};
        if (vOut.oc->oformat->flags & AVFMT_GLOBALHEADER) vx->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
        if (avcodec_open2(vx, c, nullptr) < 0) { fail("the MPEG-2 encoder did not open"); avcodec_free_context(&vx); return false; }
        vOut.vs = avformat_new_stream(vOut.oc, nullptr);
        if (!vOut.vs) { fail("could not add the picture stream"); return false; }
        avcodec_parameters_from_context(vOut.vs->codecpar, vx); vOut.vs->time_base = vx->time_base;
        vOut.vs->avg_frame_rate = vx->framerate;
        vf = av_frame_alloc(); vf->format = AV_PIX_FMT_YUV420P; vf->width = W; vf->height = H;
        av_frame_get_buffer(vf, 0);
        vOpen = true;
        return true;
    }

    bool openAudio(Out& o) {
        const AVCodec* c = avcodec_find_encoder(opt.flac ? AV_CODEC_ID_FLAC : AV_CODEC_ID_PCM_S16LE);
        if (!c) { fail("this FFmpeg has no sound encoder for the file"); return false; }
        ax = avcodec_alloc_context3(c);
        ax->sample_rate = kRate; ax->time_base = AVRational{1, kRate};
        av_channel_layout_default(&ax->ch_layout, 2);
        ax->sample_fmt = AV_SAMPLE_FMT_S16;
        if (o.oc->oformat->flags & AVFMT_GLOBALHEADER) ax->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
        if (avcodec_open2(ax, c, nullptr) < 0) { fail("the sound encoder did not open"); avcodec_free_context(&ax); return false; }
        o.as = avformat_new_stream(o.oc, nullptr);
        if (!o.as) { fail("could not add the sound stream"); return false; }
        avcodec_parameters_from_context(o.as->codecpar, ax); o.as->time_base = ax->time_base;
        aFrameSize = ax->frame_size > 0 ? ax->frame_size : 1024;
        af = av_frame_alloc(); af->format = AV_SAMPLE_FMT_S16; af->sample_rate = kRate; av_channel_layout_default(&af->ch_layout, 2);
        aOpen = true;
        return true;
    }

    bool beginFile(Out& o) {
        if (o.header) return true;
        if (!(o.oc->oformat->flags & AVFMT_NOFILE) && avio_open(&o.oc->pb, o.path.c_str(), AVIO_FLAG_WRITE) < 0) { fail("could not create " + o.path); return false; }
        if (avformat_write_header(o.oc, nullptr) < 0) { fail("could not write the header of " + o.path); return false; }
        o.header = true; paths.push_back(o.path);
        return true;
    }

    void encodeVideo(const AtvFrame& f, int64_t pts) {
        if (!beginFile(vOut) || f.rgba.size() < (size_t)f.width * f.height * 4) return;
        sws = sws_getCachedContext(sws, f.width, f.height, AV_PIX_FMT_RGBA, W, H, AV_PIX_FMT_YUV420P, SWS_BILINEAR, nullptr, nullptr, nullptr);
        if (!sws) return;
        av_frame_make_writable(vf);
        const uint8_t* src[4] = {f.rgba.data(), nullptr, nullptr, nullptr};
        const int ls[4] = {f.width * 4, 0, 0, 0};
        sws_scale(sws, src, ls, 0, f.height, vf->data, vf->linesize);
        vf->pts = pts;
        if (avcodec_send_frame(vx, vf) >= 0) writePackets(vx, vOut, vOut.vs);
        nFrames++;
    }

    // frames in order: a gap in the receiver's clock repeats the last picture so the picture keeps the sound's time
    void putFrame(const InFrame& in, double origin) {
        if (!vOpen) return;
        const int64_t idx = (int64_t)std::llround((in.t - origin) * fps.num / fps.den);
        if (nFrames == 0) {
            vBase = (opt.sound && opt.oneFile) ? 0 : idx;
            nextIdx = vBase;
        }
        if (idx < nextIdx) return;   // two pictures in one slot (a bob-deinterlaced signal at half rate): the later one is dropped
        for (int guard = 0; nextIdx < idx && last && guard < 250; guard++, nextIdx++) encodeVideo(*last, nextIdx - vBase);
        if (nextIdx < idx) nextIdx = idx;
        encodeVideo(*in.f, nextIdx - vBase);
        nextIdx++;
        last = in.f;
    }

    void encodeAudioFrame(int n) {
        if (af->nb_samples != n) { av_frame_unref(af); af->format = AV_SAMPLE_FMT_S16; af->sample_rate = kRate; av_channel_layout_default(&af->ch_layout, 2); af->nb_samples = n; av_frame_get_buffer(af, 0); }
        else av_frame_make_writable(af);
        memcpy(af->data[0], apend.data(), (size_t)n * 4);
        af->pts = aPts; aPts += n; aSamples += (uint64_t)n;
        if (avcodec_send_frame(ax, af) >= 0) writePackets(ax, *soundOut, soundOut->as);
        apend.erase(apend.begin(), apend.begin() + (size_t)n * 2);
    }
    void putAudio(bool flush) {
        if (!aOpen) return;
        if (!flush && opt.picture && opt.oneFile && !vOpen) return;   // a shared file gets its header when the picture stream is there
        if (!beginFile(*soundOut)) return;
        while ((int)(apend.size() / 2) >= aFrameSize) encodeAudioFrame(aFrameSize);
        if (flush && !apend.empty()) encodeAudioFrame((int)(apend.size() / 2));
    }

    void closeAll() {
        if (vOpen) { avcodec_send_frame(vx, nullptr); writePackets(vx, vOut, vOut.vs); }
        if (aOpen) { avcodec_send_frame(ax, nullptr); writePackets(ax, *soundOut, soundOut->as); }
        for (Out* o : {&vOut, &aOut}) {
            if (!o->oc) continue;
            if (o->header) av_write_trailer(o->oc);
            if (o->oc->pb && !(o->oc->oformat->flags & AVFMT_NOFILE)) avio_closep(&o->oc->pb);
            avformat_free_context(o->oc); o->oc = nullptr;
        }
        avcodec_free_context(&vx); avcodec_free_context(&ax);
        av_frame_free(&vf); av_frame_free(&af);
        sws_freeContext(sws); sws = nullptr;
    }

    // the worker: takes what the receiver queued and encodes it
    void run() {
        setThreadName("onair-atvrec");
        std::deque<InFrame> mine;       // frames waiting for the second one (it tells the rate)
        bool soundStarted = false;
        if (opt.sound) openAudio(*soundOut);   // the stream has to exist before the header of a shared file is written
        for (;;) {
            std::deque<InFrame> fr; std::vector<int16_t> au; double aT = 0, origin = 0; bool stop;
            {
                std::unique_lock<std::mutex> lk(m);
                cv.wait(lk, [&] { return stopping || !frames.empty() || !aq.empty(); });
                // A later sound block can move t0 earlier. Use the origin captured with this batch for both streams.
                fr.swap(frames); au.swap(aq); aT = aStartT; origin = t0; stop = stopping;
            }
            for (auto& f : fr) mine.push_back(std::move(f));
            if (aOpen && !au.empty()) {
                if (!soundStarted) { soundStarted = true; aOff = opt.picture && opt.oneFile ? (int64_t)std::llround((aT - origin) * kRate) : 0; aPts = std::max<int64_t>(0, aOff); }
                apend.insert(apend.end(), au.begin(), au.end());
            }
            if (opt.picture && !mine.empty() && !vOpen && !(mine.size() < 2 && !stop)) {
                const AtvFrame& f0 = *mine.front().f;
                const double fh = f0.fieldRate > 1 ? f0.fieldRate : 50;
                double hz = fh / 2;                                   // a weaved picture per two fields
                if (mine.size() >= 2) {                               // a bob-deinterlaced signal publishes a picture per field
                    const double dt = mine[1].t - mine[0].t;
                    if (dt > 0 && std::fabs(1 / dt - fh) < std::fabs(1 / dt - fh / 2)) hz = fh;
                }
                if (!openVideo(f0, snapFps(hz))) mine.clear();
            }
            if (vOpen) { for (auto& f : mine) putFrame(f, origin); mine.clear(); }
            if (aOpen) putAudio(false);
            publishStats();
            if (stop) {
                std::lock_guard<std::mutex> lk(m);
                if (frames.empty() && aq.empty()) break;
            }
        }
        // a recording whose only picture never came out still gets its sound; one whose sound never came still gets its picture
        if (aOpen) putAudio(true);
        closeAll();
        publishStats();
        std::lock_guard<std::mutex> lk(sm);
        st.active = false;
    }
};

AtvRecorder::AtvRecorder() : p_(new Impl) {}
AtvRecorder::~AtvRecorder() { stop(); }
AtvRecorder& AtvRecorder::instance() { static AtvRecorder r; return r; }

bool AtvRecorder::start(const std::string& base, const AtvRecOptions& o, std::string& err) {
    if (active()) { err = "already recording"; return false; }
    if (p_->th.joinable()) p_->th.join();
    if (!o.picture && !o.sound) { err = "choose the picture, the sound or both"; return false; }
    Impl& i = *p_;
    i.opt = o; i.base = base; i.err.clear();
    i.frames.clear(); i.aq.clear(); i.aStartT = 0; i.haveA = false; i.haveT0 = false; i.t0 = 0; i.stopping = false; i.dropped = 0;
    i.vOut = Impl::Out(); i.aOut = Impl::Out(); i.soundOut = nullptr;
    i.vOpen = i.aOpen = false; i.nextIdx = i.vBase = i.aPts = i.aOff = 0; i.last.reset(); i.apend.clear();
    i.written = i.nFrames = i.aSamples = 0; i.paths.clear(); i.werr.clear(); i.W = i.H = 0;
    const bool one = o.picture && o.sound && o.oneFile;
    const std::string sx = o.flac ? ".flac" : ".wav";
    if (o.picture && !i.openOut(i.vOut, "matroska", ".mkv")) { err = i.werr; return false; }
    if (o.sound) {
        if (one) i.soundOut = &i.vOut;
        else { if (!i.openOut(i.aOut, o.flac ? "flac" : "wav", sx)) { err = i.werr; if (i.vOut.oc) { avformat_free_context(i.vOut.oc); i.vOut.oc = nullptr; } return false; } i.soundOut = &i.aOut; }
    }
    { std::lock_guard<std::mutex> lk(i.sm); i.st = AtvRecStats(); i.st.active = true; }
    active_.store(true, std::memory_order_release);
    i.th = std::thread([this] { p_->run(); });
    return true;
}

void AtvRecorder::stop() {
    if (!p_->th.joinable()) { active_.store(false, std::memory_order_release); return; }
    active_.store(false, std::memory_order_release);   // the receiver stops offering first
    { std::lock_guard<std::mutex> lk(p_->m); p_->stopping = true; }
    p_->cv.notify_all();
    p_->th.join();
}

AtvRecStats AtvRecorder::stats() const {
    std::lock_guard<std::mutex> lk(p_->sm);
    AtvRecStats s = p_->st;
    if (active_.load(std::memory_order_acquire)) s.active = true;
    { std::lock_guard<std::mutex> lm(p_->m); s.dropped = p_->dropped; }
    return s;
}

void AtvRecorder::pushFrame(const std::shared_ptr<const AtvFrame>& f, double tSec) {
    if (!f || !p_->opt.picture) return;
    {
        std::lock_guard<std::mutex> lk(p_->m);
        if (!p_->haveT0) { p_->haveT0 = true; p_->t0 = tSec; }
        if (p_->frames.size() >= kMaxQueuedFrames) { p_->dropped++; return; }
        p_->frames.push_back({f, tSec});
    }
    p_->cv.notify_one();
}

void AtvRecorder::pushAudio(const float* l, const float* r, size_t n, double tSec) {
    if (!n || !p_->opt.sound) return;
    {
        std::lock_guard<std::mutex> lk(p_->m);
        const double start = tSec - (double)n / kRate;
        if (!p_->haveT0 || start < p_->t0) { p_->haveT0 = true; p_->t0 = start; }
        if (!p_->haveA) { p_->haveA = true; p_->aStartT = start; }
        const size_t o = p_->aq.size();
        p_->aq.resize(o + n * 2);
        for (size_t k = 0; k < n; k++) { p_->aq[o + 2 * k] = toS16(l[k]); p_->aq[o + 2 * k + 1] = toS16(r ? r[k] : l[k]); }
    }
    p_->cv.notify_one();
}

std::string AtvRecorder::baseName(const std::string& modeId, double freqHz) {
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    char stamp[32];
    strftime(stamp, sizeof stamp, "%Y%m%d-%H%M%S", &tm);
    std::string id = modeId.empty() ? "atv" : modeId;
    for (auto& c : id) if (!isalnum((unsigned char)c)) c = '-';
    char b[200];
    if (freqHz > 0) snprintf(b, sizeof b, "onair_tv_%s_%.3fMHz_%s", id.c_str(), freqHz / 1e6, stamp);
    else snprintf(b, sizeof b, "onair_tv_%s_%s", id.c_str(), stamp);
    return b;
}

}  // namespace dect2
