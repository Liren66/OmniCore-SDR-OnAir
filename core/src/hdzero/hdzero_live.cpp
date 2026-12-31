// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdzero/hdzero_live.h"
#include "dect2/hdzero/hdzero_gen.h"
#include "dect2/hdzero/hdzero_picture.h"
#include "dect2/hdzero/hdzero_picture_gen.h"
#include "dect2/hdzero/hdzero_rx.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <thread>

namespace dect2 {

namespace {
struct Job {
    hdzero::PictureShape shape;
    double dar = 0;
    std::vector<uint8_t> cells, rel;
    uint64_t gen = 0;
};
constexpr size_t kQueue = 2;
} // namespace

struct HdzeroLive::Impl {
    std::mutex mu;   // everything shared with the interface and picture threads
    std::condition_variable cv;
    std::deque<Job> jobs;
    std::shared_ptr<const VideoFrame> out;
    uint64_t outSeq = 0, decoded = 0, dropped = 0, gen = 0;
    HdzeroTelemetry pub;
    std::function<void(const std::string&)> logCb;
    bool saidLocked = false;      // the last line logged said locked
    size_t sinceLog = (size_t)-1 / 2;
    bool quit = false;
    std::atomic<bool> resetReq{false};

    // analysis thread
    std::unique_ptr<hdzero::Receiver> rx;
    double fs = 0, power = 0;
    size_t sincePublish = 0, sincePicture = 0;
    std::map<int, hdzero::TextRow> rows;
    bool haveStatus = false;
    hdzero::Status status;
    std::thread worker;

    void run() {
        hdzero::PictureDecoder dec;
        hdzero::PictureShape shape;
        uint64_t at = 0;
        for (;;) {
            Job j;
            {
                std::unique_lock<std::mutex> l(mu);
                cv.wait(l, [&] { return quit || !jobs.empty(); });
                if (quit) return;
                j = std::move(jobs.front());
                jobs.pop_front();
            }
            if (j.gen != at || j.shape.unitsAcross != shape.unitsAcross || j.shape.rows != shape.rows || j.shape.cellsPerUnit != shape.cellsPerUnit) {
                at = j.gen; shape = j.shape;
                dec.configure(shape);
                dec.reset();
            }
            dec.feed(0, j.cells.size(), j.cells.data(), j.rel.data());
            auto f = std::make_shared<VideoFrame>();
            hdzero::toVideoFrame(dec.finish(), j.dar, *f);
            std::lock_guard<std::mutex> l(mu);
            if (j.gen != gen) continue;
            f->pts = (double)++decoded;
            out = std::move(f);
            outSeq++;
        }
    }

    void picture(const hdzero::Picture& p) {
        if (!p.mode || p.sent <= 0) return;
        sincePicture = 0;
        std::lock_guard<std::mutex> l(mu);
        if (jobs.size() >= kQueue) { jobs.pop_front(); dropped++; }
        Job j;
        j.shape = {p.mode->unitsX, p.mode->unitsY, p.mode->cellsPerUnit};
        j.dar = haveStatus && status.aspect == 43 ? 4.0 / 3 : haveStatus && status.aspect == 169 ? 16.0 / 9 : 0;
        j.cells.assign(p.cells, p.cells + p.sent);
        j.rel.assign(p.reliability, p.reliability + p.sent);
        j.gen = gen;
        jobs.push_back(std::move(j));
        cv.notify_one();
    }

    void clear() {
        rows.clear();
        haveStatus = false;
        status = {};
        power = 0;
        sincePublish = 0;
        sincePicture = (size_t)-1 / 2;
        saidLocked = false;   // the once-in-5-s count (sinceLog) goes on, so retunes do not flood the log
        std::lock_guard<std::mutex> l(mu);
        gen++;
        jobs.clear();
        out.reset();
        decoded = dropped = 0;
        const uint64_t seq = pub.seq;
        pub = {};
        pub.seq = seq + 1;
        pub.inputRate = fs;
    }

    void publish() {
        const hdzero::Telemetry& r = rx->telemetry();
        std::unique_lock<std::mutex> l(mu);
        HdzeroTelemetry& t = pub;
        t.seq++;
        t.state = r.state == hdzero::Telemetry::State::Locked ? 2 : r.state == hdzero::Telemetry::State::TooWide ? 1 : 0;
        const bool on = t.state == 2;
        t.cfoHz = on ? r.offsetHz : 0;
        t.snrDb = on ? (float)r.merDb : 0;
        t.levelDb = power > 0 ? (float)(10 * std::log10(power)) : -200;
        t.inputRate = fs;
        t.clockPpm = r.clockPpm;
        t.narrow = r.narrow;
        t.swapped = r.swapped;
        const hdzero::Mode* m = hdzero::modeOf(r.mode);
        t.mode = m ? m->name : "";
        t.levelRatio = r.levelRatio;
        t.symbols = r.symbols; t.lostSymbols = r.lostSymbols; t.badPackets = r.badPackets;
        t.pictures = r.pictures; t.wholePictures = r.wholePictures;
        t.blocksOk = r.wholePictures; t.blocksBad = r.pictures - std::min(r.pictures, r.wholePictures);
        t.decoded = decoded; t.dropped = dropped;
        t.dataValid = on && (double)sincePicture < fs;
        t.constellation = on ? r.constellation : std::vector<cf32>();
        t.haveStatus = haveStatus;
        t.status = status;
        t.text.clear();
        for (const auto& kv : rows) t.text.push_back(kv.second);
        // a line when the lock changes, at most one in 5 s of signal; it is logged outside the lock
        if (on == saidLocked || (double)sinceLog < 5 * fs || !logCb) return;
        saidLocked = on;
        sinceLog = 0;
        const std::string line = on ? hdzeroSummary(t) : std::string("HDZero: signal lost");
        const auto cb = logCb;
        l.unlock();
        cb(line);
    }
};

HdzeroLive::HdzeroLive() : p_(std::make_unique<Impl>()) {}

HdzeroLive::~HdzeroLive() {
    if (!p_->worker.joinable()) return;
    { std::lock_guard<std::mutex> l(p_->mu); p_->quit = true; }
    p_->cv.notify_one();
    p_->worker.join();
}

bool HdzeroLive::threadStarted() const { return p_->worker.joinable(); }

void HdzeroLive::configure(double inputRateHz) {
    Impl& s = *p_;
    s.fs = inputRateHz;
    s.rx.reset();
    if (inputRateHz >= 1e6) {
        s.rx = std::make_unique<hdzero::Receiver>(inputRateHz);
        s.rx->onPicture = [this](const hdzero::Picture& p) { p_->picture(p); };
        s.rx->onStatus = [this](const hdzero::Status& v) { p_->status = v; p_->haveStatus = true; };
        s.rx->onText = [this](const hdzero::TextRow& r) { p_->rows[r.row] = r; };
        if (!s.worker.joinable()) s.worker = std::thread([this] { p_->run(); });   // only an engine that uses the mode has the thread
    }
    s.resetReq.store(false);
    s.clear();
}

void HdzeroLive::reset() { p_->resetReq.store(true); }

bool HdzeroLive::ready() const { return p_->rx != nullptr; }

void HdzeroLive::feed(const cf32* x, size_t n) {
    Impl& s = *p_;
    if (!s.rx) return;
    if (s.resetReq.exchange(false)) { s.rx->reset(); s.clear(); }
    constexpr size_t kPiece = 65536;
    for (size_t at = 0; at < n; at += kPiece) {
        const size_t m = std::min(kPiece, n - at);
        double sum = 0;
        size_t looked = 0;
        for (size_t i = 0; i < m; i += 64) { const float re = x[at + i].real(), im = x[at + i].imag(); sum += (double)re * re + (double)im * im; looked++; }
        s.power += (sum / (double)looked - s.power) * (s.power > 0 ? 0.1 : 1.0);
        s.sincePicture += m;
        s.sinceLog += m;
        s.rx->push(x + at, m);
        s.sincePublish += m;
        if ((double)s.sincePublish >= 0.1 * s.fs) { s.sincePublish = 0; s.publish(); }
    }
}

bool HdzeroLive::telemetry(HdzeroTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> l(p_->mu);
    if (p_->pub.seq == lastSeq) return false;
    out = p_->pub;
    out.decoded = p_->decoded; out.dropped = p_->dropped;
    return true;
}

std::shared_ptr<const VideoFrame> HdzeroLive::frame(uint64_t& lastSeq) {
    std::lock_guard<std::mutex> l(p_->mu);
    if (!p_->out || p_->outSeq == lastSeq) return nullptr;
    lastSeq = p_->outSeq;
    return p_->out;
}

void HdzeroLive::setLogCallback(std::function<void(const std::string&)> cb) {
    std::lock_guard<std::mutex> l(p_->mu);
    p_->logCb = std::move(cb);
}

ModeTuning hdzeroTuning() {
    ModeTuning t;
    t.stdMode = 916; t.id = "hdzero"; t.name = "HDZero (digital FPV video)";
    t.minMhz = 5300; t.maxMhz = 6000; t.defMhz = 5658.0;   // race channel R1
    t.sampleRate = 30000000;
    t.basebandHz = 0;
    t.bandwidthMhz = 27;
    t.minSampleRate = 1000000;
    t.tuneOffsetHz = 0;
    return t;
}

namespace {
// a moving test picture, a status packet and two rows of on-screen text
class HdzeroSynth : public ModeSynth {
public:
    HdzeroSynth(const SynthConfig& c, double rate) : rate_(rate) {
        hdzero::GenConfig g;
        g.mode = rate < 26e6 ? hdzero::ModeId::P540x60 : hdzero::ModeId::P720x60;   // too slow for a wide signal: the narrow one
        g.rateHz = rate; g.snrDb = c.snrDb; g.offsetHz = c.cfoHz;
        const hdzero::Mode& m = *hdzero::modeOf(g.mode);
        shape_ = {m.unitsX, m.unitsY, m.cellsPerUnit};
        base_ = hdzero::testPicture(shape_.width(), shape_.height(), 7);
        const std::vector<uint8_t> still = hdzero::encodePicture(shape_, base_);
        for (int i = 0; i < kSteps; i++) cells_.push_back(encode(i, still));
        gen_ = std::make_unique<hdzero::Generator>(g, [this](uint64_t n, std::vector<uint8_t>& out) {
            out = cells_[(size_t)(n / 4) % kSteps];
            if (n % 16 == 0) sendPackets();
        });
    }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        for (size_t done = 0; done < n;) {
            if (at_ == buf_.size()) { buf_.clear(); at_ = 0; gen_->next(buf_); }
            const size_t m = std::min(n - done, buf_.size() - at_);
            for (size_t i = 0; i < m; i++) out[done + i] = buf_[at_ + i] * 0.22f;
            done += m; at_ += m;
        }
    }
private:
    static constexpr int kSteps = 8;
    void sendPackets() {
        hdzero::Status st;
        st.format = gen_->mode().status; st.aspect = 169; st.controller = "TEST";
        gen_->queue(hdzero::statusPacket(st));
        row(0, "ONAIR TEST SIGNAL");
        row(1, "PACK 16.4 V");
    }
    void row(int n, const std::string& text) {
        hdzero::TextRow r;
        r.row = n; r.columns = 50;
        r.chars.assign(50, -1);
        for (size_t i = 0; i < text.size() && i < 50; i++) r.chars[i] = (unsigned char)text[i];
        gen_->queue(hdzero::textPacket(r));
    }
    std::vector<uint8_t> encode(int step, std::vector<uint8_t> cells) const {   // the picture with a white bar that moves across it: only the blocks under it change
        hdzero::PicturePlanes p = base_;
        const int w = p.width, x0 = step * w / kSteps;
        for (int y = p.height / 3; y < p.height * 2 / 3; y++) std::fill_n(p.y.begin() + (ptrdiff_t)y * w + x0, w / 16, (uint8_t)235);
        hdzero::encodeArea(shape_, p, x0, p.height / 3, x0 + w / 16, p.height * 2 / 3, cells);
        return cells;
    }
    double rate_;
    hdzero::PictureShape shape_;
    hdzero::PicturePlanes base_;
    std::vector<std::vector<uint8_t>> cells_;
    std::unique_ptr<hdzero::Generator> gen_;
    std::vector<cf32> buf_;
    size_t at_ = 0;
};
} // namespace

std::unique_ptr<ModeSynth> makeHdzeroSynth(const SynthConfig& cfg, double sampleRate) { return std::make_unique<HdzeroSynth>(cfg, sampleRate); }

} // namespace dect2
