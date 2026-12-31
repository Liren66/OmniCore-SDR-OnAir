// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Detection only: pulse radars (marine and weather) by their pulses and the beam passing the receiver; OFDM systems (LDACS, AeroMACS, C-V2X) by the cyclic prefix.
#include "avroad_int.h"
#include "avroad_prefix.h"
#include "dect2/avroad/radar_sweeps.h"
#include <algorithm>
#include <cstring>
#include <deque>
#include <map>

namespace dect2::avroad {

namespace {

float median(std::vector<float> v) { if (v.empty()) return 0; std::nth_element(v.begin(), v.begin() + (long)v.size() / 2, v.end()); return v[v.size() / 2]; }

// ---- Pulse radar. One antenna sees the beam go past once per rotation: the crossings give the rotation period and, with their width, the beamwidth.
// The true bearing of the radar cannot be measured with one antenna; docs/AVIA-ROAD-3.8.md says how to get it (direction finding with two coherent channels).
class RadarDec : public Decoder {
public:
    explicit RadarDec(bool weather) : weather_(weather) {}
    bool configure(double fs) override { fs_ = fs; bucket_ = (int64_t)(fs * 0.002); reset(); return true; }
    void reset() override {
        n_ = 0; noise_ = 0; inPulse_ = false; lastStart_ = -1; bucketAt_ = 0; bucketPeak_ = 0;
        buckets_.clear(); crossings_.clear(); inCross_ = false; series_.clear(); sweeps_ = 0; volumes_ = 0; volSweeps_ = 0; sweepN_ = 0; pris_.clear(); widths_.clear();
    }
    void feed(const cf32* x, size_t n) override {
        for (size_t i = 0; i < n; i++) {
            const float p = std::norm(x[i]);
            if (n_ < 2000) { noise_ += p; if (n_ == 1999) noise_ /= 2000; n_++; continue; }
            if (!inPulse_ && p > noise_ * kOn) {
                inPulse_ = true; pStart_ = n_; pPeak_ = p; pw_.assign(1, p);
            } else if (inPulse_) {
                pPeak_ = std::max(pPeak_, p); pw_.push_back(p);
                if (p < noise_ * kOff || n_ - pStart_ > (int64_t)(fs_ * 200e-6)) { inPulse_ = false; pulse(pStart_, n_ - pStart_, pPeak_, halfWidth()); }
            }
            if (!inPulse_ && p < noise_ * 4) noise_ += (p - noise_) * (float)(1 / (fs_ * 0.2));
            n_++;
            if (n_ - bucketAt_ >= bucket_) closeBucket();
        }
    }
    void fill(AvRoadTelemetry& t) const override {
        const bool have = lastRotation_ > 0;
        t.headline = have ? fmt("rotation %.2f s (%.1f rpm), PRF %.0f Hz", lastRotation_, 60 / lastRotation_, prfNow_)
                           : pulses_ ? fmt("%llu pulses, PRF %.0f Hz, waiting for the beam to pass again", (unsigned long long)pulses_, prfNow_)
                                     : std::string(weather_ ? "listening for weather radar pulses" : "listening for marine radar pulses");
        t.facts.push_back({"pulse width", fmt("%.2f us", widthNow_)});
        t.facts.push_back({"PRF", prfText_.empty() ? std::string("-") : prfText_});
        t.facts.push_back({"beamwidth", beamDeg_ > 0 ? fmt("%.1f deg (from the crossing width and the rotation)", beamDeg_) : std::string("-")});
        t.facts.push_back({"crossings", fmt("%zu", crossings_.size())});
        if (weather_) t.facts.push_back({"scan pattern", fmt("%d sweeps in this volume, %d volumes, last volume %.0f s", volSweeps_, volumes_, lastVolumeSec_)});
        if (weather_) t.sweeps.assign(series_.sweeps().begin(), series_.sweeps().end());
        t.facts.push_back({"bearing", "needs direction finding (two coherent channels); one antenna only gives the rotation"});
    }
private:
    static constexpr float kOn = 20, kOff = 5;        // above the noise, in power
    struct Cross { double t; float peakDb, widthSec; };
    // pulse width at the half-power point (first to last sample at or above half the peak), as the x40 analyser measures it
    int64_t halfWidth() const {
        const float half = pPeak_ * 0.5f; int64_t a = -1, b = -1;
        for (size_t i = 0; i < pw_.size(); i++) if (pw_[i] >= half) { if (a < 0) a = (int64_t)i; b = (int64_t)i; }
        return a < 0 ? 1 : b - a + 1;
    }
    void pulse(int64_t start, int64_t len, float peak, int64_t widthSamples) {
        (void)len;
        pulses_++;
        if (lastStart_ >= 0) {
            const double pri = (double)(start - lastStart_) / fs_;
            if (pri > 50e-6 && pri < 20e-3) { pris_.push_back((float)pri); if (pris_.size() > 400) pris_.pop_front(); }
        }
        lastStart_ = start;
        widths_.push_back((float)(widthSamples / fs_ * 1e6)); if (widths_.size() > 200) widths_.pop_front();
        bucketPeak_ = std::max(bucketPeak_, peak);
        out->energy();
    }
    void closeBucket() {
        const float lv = toDb(bucketPeak_ / std::max(noise_, 1e-12f));
        const double t = (double)bucketAt_ / fs_;
        bucketAt_ = n_; bucketPeak_ = 0;
        buckets_.push_back({t, lv});
        if (buckets_.size() > 8000) buckets_.pop_front();       // 16 s
        float mx = 0;
        for (size_t i = buckets_.size() > 3500 ? buckets_.size() - 3500 : 0; i < buckets_.size(); i++) mx = std::max(mx, buckets_[i].second);
        if (mx < 13) { if (inCross_) closeCross(); return; }
        const float thr = mx - 6;
        if (lv >= thr) {
            if (!inCross_) { inCross_ = true; ct_ = 0; cw_ = 0; cp_ = 0; cFrom_ = t; ct2_ = t; gap_ = 0; }
            const float w = std::pow(10.f, lv / 10);
            ct_ += w * t; cw_ += w; cp_ = std::max(cp_, lv); ct2_ = t; gap_ = 0;
        } else if (inCross_) {
            if (++gap_ > 6) closeCross();
        }
    }
    void closeCross() {
        inCross_ = false;
        Cross c{ct_ / cw_, cp_, (float)(ct2_ - cFrom_ + 0.002)};
        crossings_.push_back(c);
        if (crossings_.size() > 80) crossings_.pop_front();
        update();
    }
    void update() {
        std::map<int, int> bins;
        for (float p : pris_) bins[(int)std::lround(p * 2e5)]++;      // 5 us bins
        std::vector<std::pair<int, int>> v(bins.begin(), bins.end());
        std::sort(v.begin(), v.end(), [](auto& a, auto& b) { return a.second > b.second; });
        prfText_.clear();
        if (!v.empty()) {
            prfNow_ = (float)(1 / (v[0].first / 2e5));
            prfText_ = fmt("%.0f Hz", prfNow_);
            if (v.size() > 1 && v[1].second * 3 > v[0].second && std::abs(v[0].first - v[1].first) > 3) {
                const float f2 = (float)(1 / (v[1].first / 2e5));
                const float lo = std::min(prfNow_, f2), hi = std::max(prfNow_, f2);
                prfText_ = fmt("dual %.0f / %.0f Hz, ratio %.2f", hi, lo, hi / lo);
            }
        }
        widthNow_ = median(std::vector<float>(widths_.begin(), widths_.end()));
        if (crossings_.size() < 3) return;
        std::vector<float> d;
        for (size_t i = 1; i < crossings_.size(); i++) d.push_back((float)(crossings_[i].t - crossings_[i - 1].t));
        const float m = median(d);
        if (m < 0.5f || m > 60) return;
        int good = 0; for (float q : d) good += std::fabs(q - m) < 0.2f * m;
        if (good * 2 < (int)d.size()) return;
        const float prev = lastRotation_;
        lastRotation_ = m;
        beamDeg_ = crossings_.back().widthSec * 360 / m;
        out->good(crossings_.back().peakDb);
        const Cross& c = crossings_.back();
        if (weather_) {
            sweepN_++;
            const bool newVol = series_.push(c.t, c.peakDb);
            if (newVol) { volumes_++; lastVolumeSec_ = (float)(c.t - volumeStart_); volumeStart_ = c.t; volSweeps_ = 0; sweepN_ = 1; }
            volSweeps_++;
            out->row("Sweep", fmt("%d", sweepN_), fmt("period %.2f s, %s, pulse %.2f us, peak %.1f dB%s", m, prfText_.c_str(), widthNow_, c.peakDb, newVol ? ", new volume" : ""), c.peakDb);
        } else if (prev <= 0 || std::fabs(prev - m) > 0.05f * m || c.t - lastRow_ > 30) {
            lastRow_ = c.t;
            out->row("Radar", fmt("%.0f Hz", prfNow_), fmt("%.1f rpm, %s, pulse %.2f us, beamwidth %.1f deg", 60 / m, prfText_.c_str(), widthNow_, beamDeg_), c.peakDb);
        }
    }
    bool weather_;
    double fs_ = 0;
    int64_t bucket_ = 0, n_ = 0, bucketAt_ = 0, pStart_ = 0, lastStart_ = -1;
    float noise_ = 0, pPeak_ = 0, bucketPeak_ = 0, widthNow_ = 0, prfNow_ = 0, beamDeg_ = 0, lastRotation_ = 0, lastVolumeSec_ = 0;
    std::vector<float> pw_;
    bool inPulse_ = false, inCross_ = false;
    std::deque<std::pair<double, float>> buckets_;
    double ct_ = 0, cFrom_ = 0, ct2_ = 0, lastRow_ = -1e9, volumeStart_ = 0; float cw_ = 0, cp_ = 0; int gap_ = 0;
    std::deque<Cross> crossings_;
    std::deque<float> pris_, widths_;
    std::string prfText_;
    int sweeps_ = 0, volumes_ = 0, volSweeps_ = 0, sweepN_ = 0;
    SweepSeries series_;             // weather: the peak of each sweep, for the sweep-peak chart
    uint64_t pulses_ = 0;
};

// ---- OFDM by its cyclic prefix: the last Ncp samples of each symbol repeat Nfft samples earlier. The metric folded over one symbol period peaks once when the numerology fits.
struct Numerology { const char* name; double workRate; int nfft, ncp, ncp2 /* 0: one CP length */; int perSlot; double framePeriodSec; };
const Numerology kNum[3] = {
    {"LDACS", 625000, 64, 11, 0, 0, 240e-3},
    {"AeroMACS", 5600000, 512, 64, 0, 0, 5e-3},
    {"C-V2X", 15360000, 1024, 72, 80, 7, 1e-3},
};

class OfdmDetect : public Decoder {
public:
    explicit OfdmDetect(int k) : k_(k), nu_(kNum[k]) {}
    bool configure(double fs) override {
        fs_ = fs;
        const double wr = nu_.workRate, pass = wr * 0.42, stop = wr * 0.5;
        direct_ = std::fabs(fs - wr) < 0.01;
        if (direct_) taps_ = dmr::lowpassTaps(pass, std::min(stop, fs * 0.5 - 1000.0), fs, 50, 9);   // the filter Chain would use
        else if (!ch_.configure(fs, wr, pass, stop)) return false;
        sym_ = nu_.nfft + nu_.ncp;
        reset();
        return true;
    }
    void reset() override {
        const size_t N = (size_t)nu_.nfft, cp = (size_t)nu_.ncp;
        if (!direct_) ch_.reset();
        x_.assign(direct_ ? taps_.size() - 1 + kBlock + prefix::kPad : 0, cf32(0, 0));
        for (auto* v : {&yr_, &yi_}) v->assign(N + kBlock + prefix::kPad, 0.f);
        for (auto* v : {&pr_, &pi_, &pw_}) v->assign(cp + kBlock + prefix::kPad, 0.f);
        n_ = 0; fold_.assign((size_t)sym_, 0.f); foldPw_.assign((size_t)sym_, 0.f); foldRe_.assign((size_t)sym_, 0.f); foldIm_.assign((size_t)sym_, 0.f); foldN_ = 0; before_ = 0; env_.assign(kEnvBins, 0.f); envN_ = 0;
    }
    void feed(const cf32* x, size_t n) override {
        if (!direct_) {
            ch_.process(x, n, y_);
            for (size_t i = 0; i < y_.size(); i += kBlock) {
                const size_t m = std::min(kBlock, y_.size() - i), N = (size_t)nu_.nfft;
                for (size_t k = 0; k < m; k++) { yr_[N + k] = y_[i + k].real(); yi_[N + k] = y_[i + k].imag(); }
                block(m);
            }
            return;
        }
        const size_t hist = taps_.size() - 1;
        for (size_t i = 0; i < n; i += kBlock) {
            const size_t m = std::min(kBlock, n - i);
            std::copy(x + i, x + i + m, x_.begin() + (ptrdiff_t)hist);
            prefix::symFir(x_.data(), taps_.data(), (int)taps_.size(), &yr_[(size_t)nu_.nfft], &yi_[(size_t)nu_.nfft], m);
            std::copy(x_.begin() + (ptrdiff_t)m, x_.begin() + (ptrdiff_t)(m + hist), x_.begin());
            block(m);
        }
    }
    void fill(AvRoadTelemetry& t) const override {
        t.headline = detected_ ? fmt("%s: symbol %.1f us, CP %.1f us", nu_.name, sym_ / nu_.workRate * 1e6, nu_.ncp / nu_.workRate * 1e6) : fmt("searching for %s structure", nu_.name);
        t.facts.push_back({"symbol timing", fmt("sample %d of %d", peakBin_, sym_)});
        t.facts.push_back({"prefix correlation", fmt("%.2f", corr_)});
        t.facts.push_back({"carrier offset", detected_ ? fmt("%.0f Hz", cfo_) : std::string("-")});
        t.facts.push_back({"frame structure", frame_.empty() ? std::string("-") : frame_});
        t.facts.push_back({"content", k_ == 2 ? "structure only: the safety messages themselves (PSCCH / PSSCH turbo decode) are not read" : "structure only: not decoded (see docs/AVIA-ROAD-3.8.md)"});
    }
private:
    static constexpr int kEnvBins = 200, kEnvSub = 64;
    static constexpr size_t kBlock = 2048;      // samples worked on at a time: everything stays in the first-level cache
    // m filtered samples stand behind the last nfft older ones: x[t] x*[t-N] summed over the last cp samples and folded over the symbol period
    void block(size_t m) {
        const size_t N = (size_t)nu_.nfft, cp = (size_t)nu_.ncp;
        prefix::lagProduct(&yr_[N], &yi_[N], N, &pr_[cp], &pi_[cp], &pw_[cp], m);
        const int64_t window = (int64_t)(0.05 * nu_.workRate);
        for (size_t i = 0; i < m;) {
            const size_t bin = (size_t)(n_ % sym_);
            const size_t k = std::min({m - i, (size_t)sym_ - bin, (size_t)(window - foldN_)});
            const prefix::Fold to{&fold_[bin], &foldRe_[bin], &foldIm_[bin], &foldPw_[bin]};
            prefix::foldSums(&pr_[cp + i], &pi_[cp + i], &pw_[cp + i], cp, to, k);
            envelope(&pw_[cp + i], k);
            i += k; n_ += (int64_t)k; foldN_ += (int64_t)k;
            if (foldN_ == window) evaluate(&pw_[cp + i]);
        }
        for (auto* v : {&yr_, &yi_}) std::memmove(v->data(), v->data() + m, N * sizeof(float));
        for (auto* v : {&pr_, &pi_, &pw_}) std::memmove(v->data(), v->data() + m, cp * sizeof(float));
    }
    // Frame structure from the envelope
    void envelope(const float* pw, size_t n) {
        while (n) {
            const size_t k = std::min(n, (size_t)(kEnvSub - envSub_));
            envAcc_ += prefix::sum(pw, k);
            pw += k; n -= k; envSub_ += (int)k;
            if (envSub_ < kEnvSub) return;
            const size_t eb = (size_t)((double)envCount_ * kEnvSub / nu_.workRate / nu_.framePeriodSec * kEnvBins) % kEnvBins;
            env_[eb] += envAcc_; envAcc_ = 0; envSub_ = 0; envCount_++; envN_++;
        }
    }
    void evaluate(const float* pwEnd) {
        // The power summed over the last cp samples, summed over the window: each sample counts cp times, less at the end of the window, and
        // the last ones before its start still add their rest (before_)
        double total = 0, tail = 0;
        for (float q : foldPw_) total += q;
        for (int j = 0; j < nu_.ncp; j++) tail += (nu_.ncp - 1 - j) * (double)pwEnd[-1 - j];
        const float foldP = (float)std::max(0.0, nu_.ncp * total + before_ - tail);
        before_ = tail;
        float peak = 0; int at = 0;
        for (int i = 0; i < sym_; i++) if (fold_[(size_t)i] > peak) { peak = fold_[(size_t)i]; at = i; }
        float others = 0; int no = 0;
        for (int i = 0; i < sym_; i++) if (std::abs(i - at) > nu_.ncp && std::abs(i - at) < sym_ - nu_.ncp) { others += fold_[(size_t)i]; no++; }
        others /= (float)std::max(no, 1);
        const float ratio = peak / std::max(others, 1e-12f);
        const float wasDetected = detected_;
        corr_ = peak * (float)sym_ / std::max(foldP, 1e-9f);      // 0 .. 1
        const bool alive = foldP / (float)std::max<int64_t>(foldN_, 1) > 1e-7f;        // silence
        float pmin = 1e30f, psum = 0; for (float q : foldPw_) { pmin = std::min(pmin, q); psum += q; }
        const bool even = pmin > 0.3f * psum / (float)sym_;     // less than a few symbols of signal in this window (an edge of a burst) folds unevenly and proves nothing
        const bool hit = alive && even && ratio > kDetect && corr_ > kMinCorr;
        if (hit) lastHit_ = n_;
        detected_ = hit || (wasDetected && n_ - lastHit_ < (int64_t)(nu_.workRate * 2));
        if (hit) {
            peakBin_ = at; hits_++;
            cfo_ = std::arg(cf32(foldRe_[(size_t)at], foldIm_[(size_t)at])) / (2 * kPi * nu_.nfft / nu_.workRate);
            out->good(toDb(ratio));
            if (!wasDetected) out->row("Structure", nu_.name, fmt("OFDM symbol %.1f us, prefix %.1f us, %.0f samples/s", sym_ / nu_.workRate * 1e6, nu_.ncp / nu_.workRate * 1e6, nu_.workRate), toDb(ratio));
        } else if (alive && ratio > 1.3f) out->energy();
        // envelope folded over the frame period
        float emax = 0, esum = 0; for (float e : env_) { emax = std::max(emax, e); esum += e; }
        frame_.clear();
        if (envN_ > 2000 && esum > 0) {
            const float meanE = esum / kEnvBins;
            int on = 0; for (float e : env_) on += e > meanE * 0.5f;
            if (emax > 1.6f * meanE && on < kEnvBins * 8 / 10) frame_ = fmt("bursts: on for %.0f%% of each %.1f ms frame", 100.0 * on / kEnvBins, nu_.framePeriodSec * 1e3);
            else frame_ = fmt("continuous over each %.1f ms frame", nu_.framePeriodSec * 1e3);
        }
        std::fill(fold_.begin(), fold_.end(), 0.f); std::fill(foldPw_.begin(), foldPw_.end(), 0.f); std::fill(foldRe_.begin(), foldRe_.end(), 0.f); std::fill(foldIm_.begin(), foldIm_.end(), 0.f); foldN_ = 0;
    }
    static constexpr float kDetect = 2.2f, kMinCorr = 0.05f;
    int k_;
    Numerology nu_;
    double fs_ = 0;
    Chain ch_;
    bool direct_ = false;                                // the input is at the working rate already: taps_ filter it, not ch_
    std::vector<float> taps_;
    std::vector<cf32> x_, y_;                            // x_: the last taps - 1 input samples, then the block
    std::vector<float> yr_, yi_, pr_, pi_, pw_;          // the last nfft filtered samples, the last ncp products and powers, each then the block
    double before_ = 0;
    int sym_ = 1, peakBin_ = 0;
    int64_t n_ = 0, foldN_ = 0;
    std::vector<float> fold_, foldRe_, foldIm_, foldPw_, env_;
    int64_t lastHit_ = 0;
    int envSub_ = 0, envN_ = 0; int64_t envCount_ = 0; float envAcc_ = 0;
    bool detected_ = false;
    float corr_ = 0;
    double cfo_ = 0;
    uint64_t hits_ = 0;
    std::string frame_;
};

} // namespace

std::unique_ptr<Decoder> makeRadar(bool weather) { return std::make_unique<RadarDec>(weather); }
std::unique_ptr<Decoder> makeOfdmDetect(int kind) { return std::make_unique<OfdmDetect>(kind); }

} // namespace dect2::avroad
