// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog FPV video receiver, see fpv_live.h.
//
//   IQ -> spectrum (1024-point FFT, averaged): power of every channel of the plans inside the capture, noise floor
//      -> channel on the centre (within 4 MHz) mixed to baseband -> analog TV picture decoder in FM video mode (picture, sync, standard)
//                                                                -> discriminator -> sound subcarrier (6.0 / 6.5 MHz) -> FM demodulator -> 48 kHz
//      -> is there a carrier (its envelope stands still, that of noise does not)? Without one only the spectrum is measured: the picture decoder's
//         search for lines in noise costs more than a picture.
#include "dect2/fpv/fpv_live.h"
#include "dect2/fpv/fpv_chan.h"
#include "dect2/audio/audioout.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>

namespace dect2 {

namespace {

constexpr int kFft = 1024;
constexpr double kWindowHz = 5e6;       // half the width in which the power of a channel is added up
constexpr double kPresentDb = 8.0;      // a channel this far above the noise floor holds a transmitter
constexpr double kTuneWithinHz = 4e6;   // the radio's centre is taken for a channel when it is this close
constexpr double kPublishSec = 0.1;
constexpr double kRefHz = 7.1e6;        // beside the sound subcarriers: the discriminator's noise level there
constexpr size_t kPiece = 16384;        // the input is taken in pieces of this many samples, however it is handed over

// Is there an FM carrier? The figure is n * sum(p^2) / sum(p)^2 over n = kEnvBlock powers p: 1 for a constant envelope, 2 n / (n + 1) = 1.97 for white
// noise, about 1.9 for noise through a filter a third as wide as the capture. With the carrier s times the noise of the whole capture it is
// 2 - (s / (1 + s))^2, below the limit from s = -1 dB; a picture needs 2 dB and more. The discriminator sees the whole capture too, so nothing is
// missed for being measured in front of a channel filter: there is none. Each block is measured by its own power and counts at most kEnvMost, so that
// a level that moves and impulses that hit some of the blocks change little.
constexpr size_t kLook = 2048, kLookEvery = 8192;   // samples looked at, out of how many
constexpr size_t kEnvBlock = 64;
constexpr int kLooks = 16;              // looks to a verdict: 6.5 ms at 20 Msps
constexpr double kEnvLimit = 1.80, kEnvMost = 2.5;
constexpr double kStartSec = 0.05;      // open after a retune until the first verdicts are in
constexpr double kHoldSec = 0.5;        // open this long after the last sign of a carrier or a picture
constexpr double kKeepSec = 1.5;        // the picture decoder tries the other end of the swing after 2 s without lines: not yet by then

inline bool isNumber(cf32 v) { return std::isfinite(v.real()) && std::isfinite(v.imag()); }

// an atan2 good to about 1e-7 rad (the polynomial of Abramowitz & Stegun 4.4.49 on [0, 1])
inline float fastAtan2(float y, float x) {
    const float ax = std::fabs(x), ay = std::fabs(y);
    const float mx = std::max(ax, ay), mn = std::min(ax, ay);
    if (mx <= 0.f) return 0.f;
    const float a = mn / mx, s = a * a;
    float r = a * (1.f + s * (-0.3333314528f + s * (0.1999355085f + s * (-0.1420889944f + s * (0.1065626393f + s * (-0.0752896400f + s * (0.0429096138f + s * (-0.0161657367f + s * 0.0028662257f))))))));   // Abramowitz & Stegun 4.4.49, error 2e-8
    if (ay > ax) r = 1.57079632679f - r;
    if (x < 0) r = 3.14159265359f - r;
    return y < 0 ? -r : r;
}

struct Mixer { double re = 1, im = 0; };

typedef int32_t Vec8i __attribute__((vector_size(32)));

// The discriminator: d[i] = the angle of x[i] * conj(x[i-1]) for i < n, eight at a time with the polynomial of fastAtan2. (pr, pi) is the sample
// before x[0] and becomes the last one. `d` needs room for n rounded up to a multiple of 8. An angle that is not a finite number (0 / 0 at a zero
// sample, NaN or infinity in the input) becomes 0, so nothing of it reaches the filters.
DECT2_SIMD_BODY void discriminateBody(const cf32* x, size_t n, float& pr, float& pi, float* d) {
    constexpr size_t kBlk = 1024;
    float re[kBlk + 8], im[kBlk + 8];   // [0]: the sample before
    const Vec8i absMask = Vec8i{} + 0x7fffffff, expMask = Vec8i{} + 0x7f800000, signMask = Vec8i{} + INT32_MIN;
    const Vec8f zero = {}, halfPi = zero + 1.57079632679f, pi8 = zero + 3.14159265359f;
    for (size_t at = 0; at < n; at += kBlk) {
        const size_t m = std::min(kBlk, n - at);
        const float* xf = reinterpret_cast<const float*>(x + at);
        re[0] = pr; im[0] = pi;
        for (size_t i = 0; i < m; i++) { re[i + 1] = xf[2 * i]; im[i + 1] = xf[2 * i + 1]; }
        pr = re[m]; pi = im[m];
        for (size_t i = m + 1; i < ((m + 7) & ~(size_t)7) + 1; i++) re[i] = im[i] = 0.f;
        for (size_t i = 0; i < m; i += 8) {
            Vec8f ar, ai, br, bi;
            DECT2_VEC_LOAD(ar, re + i); DECT2_VEC_LOAD(ai, im + i);
            DECT2_VEC_LOAD(br, re + i + 1); DECT2_VEC_LOAD(bi, im + i + 1);
            const Vec8f yy = bi * ar - br * ai, xx = br * ar + bi * ai;
            const Vec8f ax = (Vec8f)((Vec8i)xx & absMask), ay = (Vec8f)((Vec8i)yy & absMask);
            const Vec8i steep = (Vec8i)(ay > ax);
            const Vec8f hi = (Vec8f)(((Vec8i)ay & steep) | ((Vec8i)ax & ~steep)), lo = (Vec8f)(((Vec8i)ax & steep) | ((Vec8i)ay & ~steep));
            const Vec8f a = lo / hi, s = a * a;
            Vec8f r = a * (1.f + s * (-0.3333314528f + s * (0.1999355085f + s * (-0.1420889944f + s * (0.1065626393f + s * (-0.0752896400f + s * (0.0429096138f + s * (-0.0161657367f + s * 0.0028662257f))))))));
            r = (Vec8f)(((Vec8i)(halfPi - r) & steep) | ((Vec8i)r & ~steep));
            const Vec8i left = (Vec8i)(xx < zero);
            r = (Vec8f)(((Vec8i)(pi8 - r) & left) | ((Vec8i)r & ~left));
            r = (Vec8f)((Vec8i)r ^ ((Vec8i)(yy < zero) & signMask));
            const Vec8i bad = (Vec8i)(((Vec8i)r & expMask) == expMask);
            r = (Vec8f)((Vec8i)r & ~bad);
            DECT2_VEC_STORE(d + at + i, r);
        }
    }
}
DECT2_AVX2_DISPATCH(void, discriminate, (const cf32* x, size_t n, float& pr, float& pi, float* d), (x, n, pr, pi, d))

constexpr int kSubTaps = 256;

// (sum of c[k] x[k], sum of s[k] x[k]) over the kSubTaps taps
DECT2_SIMD_BODY void subDotBody(const float* x, const float* c, const float* s, float& re, float& im) {
    Vec8f a[2] = {}, b[2] = {};
    for (int k = 0; k < kSubTaps; k += 16)
        for (int j = 0; j < 2; j++) {
            Vec8f v, p, q;
            DECT2_VEC_LOAD(v, x + k + 8 * j); DECT2_VEC_LOAD(p, c + k + 8 * j); DECT2_VEC_LOAD(q, s + k + 8 * j);
            a[j] += v * p; b[j] += v * q;
        }
    a[0] += a[1]; b[0] += b[1];
    re = im = 0;
    for (int j = 0; j < 8; j++) { re += a[0][j]; im += b[0][j]; }
}
DECT2_AVX2_DISPATCH(void, subDot, (const float* x, const float* c, const float* s, float& re, float& im), (x, c, s, re, im))

// One subcarrier of the discriminator's signal, mixed to 0 Hz and low-passed (Blackman windowed sinc, the cut-off at `cutHz`): the mixer's cosine and
// sine are in the taps, counted from the start of each window. Against a mixer that runs on, an output is turned by a constant angle more than the
// one before it: `turn` undoes that where two outputs are compared, the power does not see it.
struct SubFilter {
    std::vector<float> c, s;
    cf32 turn{1, 0};
    double sumP = 0;
    uint64_t nP = 0;
    void configure(double fs, double hz, int decim, double cutHz) {
        const int n = kSubTaps;
        std::vector<double> h((size_t)n);
        double sum = 0;
        for (int k = 0; k < n; k++) {
            const double t = k - (n - 1) / 2.0, w = 0.42 - 0.5 * std::cos(2 * M_PI * k / (n - 1)) + 0.08 * std::cos(4 * M_PI * k / (n - 1));
            h[(size_t)k] = std::sin(2 * M_PI * cutHz / fs * t) / (M_PI * t) * w;   // t is never 0: the number of taps is even
            sum += h[(size_t)k];
        }
        c.resize((size_t)n); s.resize((size_t)n);
        const double step = -2 * M_PI * hz / fs;
        for (int k = 0; k < n; k++) { c[(size_t)k] = (float)(h[(size_t)k] / sum * std::cos(step * k)); s[(size_t)k] = (float)(h[(size_t)k] / sum * std::sin(step * k)); }
        turn = cf32((float)std::cos(step * decim), (float)std::sin(step * decim));
        sumP = 0; nP = 0;
    }
    cf32 at(const float* window) {
        float re, im;
        subDot(window, c.data(), s.data(), re, im);
        sumP += (double)re * re + (double)im * im; nP++;
        return cf32(re, im);
    }
    void takePower(double& p) { p = nP ? sumP / (double)nP : 0; sumP = 0; nP = 0; }
};

// The subcarriers that are only measured are filtered at every fifth output. Not every fourth: that is 16 us, a quarter of a PAL line, and would see
// the same four places of every line; five has no factor in common with the 16 outputs of a line and comes past all of them.
constexpr int kMeasureEvery = 5;

class CarrierLook {
public:
    void reset() { sum_ = 0; looks_ = 0; dcValid_ = false; }
    // kLook samples. True when they complete a verdict: carrier() is it then.
    bool look(const cf32* x) {
        cf32 clean[kLook];
        double mr = 0, mi = 0;
        mean(x, mr, mi);
        if (!std::isfinite(mr + mi)) {   // samples that are not a number count as silence
            for (size_t i = 0; i < kLook; i++) clean[i] = isNumber(x[i]) ? x[i] : cf32(0, 0);
            x = clean;
            mean(x, mr, mi);
        }
        // the radio's own line at 0 Hz has a constant envelope as well: it is taken out, by a mean over many picture lines
        const double w = dcValid_ ? 1.0 / 8 : 1.0;
        dcRe_ += (mr - dcRe_) * w; dcIm_ += (mi - dcIm_) * w;
        dcValid_ = true;
        const float dr = (float)dcRe_, di = (float)dcIm_;
        const float* f = reinterpret_cast<const float*>(x);
        for (size_t at = 0; at < kLook; at += kEnvBlock, f += 2 * kEnvBlock) {
            float a[8] = {}, b[8] = {};
            for (size_t i = 0; i < kEnvBlock; i += 8)
                for (size_t j = 0; j < 8; j++) {
                    const float re = f[2 * (i + j)] - dr, im = f[2 * (i + j) + 1] - di, p = re * re + im * im;
                    a[j] += p; b[j] += p * p;
                }
            double s = 0, q = 0;
            for (size_t j = 0; j < 8; j++) { s += a[j]; q += b[j]; }
            const double e = (double)kEnvBlock * q / (s * s);
            sum_ += e < kEnvMost ? e : kEnvMost;   // silence (0 / 0) is no carrier
        }
        if (++looks_ < kLooks) return false;
        const double e = sum_ / (double)(kLooks * (kLook / kEnvBlock));
        carrier_ = e < kEnvLimit;
        sum_ = 0; looks_ = 0;
        return true;
    }
    bool carrier() const { return carrier_; }
private:
    static void mean(const cf32* x, double& re, double& im) {
        const float* f = reinterpret_cast<const float*>(x);
        float s[8] = {};
        for (size_t i = 0; i < 2 * kLook; i += 8) for (size_t j = 0; j < 8; j++) s[j] += f[i + j];
        re = ((double)s[0] + s[2] + s[4] + s[6]) / (double)kLook; im = ((double)s[1] + s[3] + s[5] + s[7]) / (double)kLook;
    }
    double sum_ = 0, dcRe_ = 0, dcIm_ = 0;
    int looks_ = 0;
    bool dcValid_ = false, carrier_ = false;
};

} // namespace

struct FpvReceiver::Impl {
    // ---- shared with the interface thread
    std::mutex mu;
    FpvTelemetry pub;
    std::function<void(const std::string&)> logCb;
    std::atomic<double> centre{0};
    std::atomic<bool> resetReq{false}, clearReq{false};
    std::atomic<bool> audioOn{false}, muted{false}, silent{false};
    std::atomic<double> subWanted{0};
    std::atomic<float> volume{1.f};
    std::mutex tapMu;
    std::function<void(const float*, size_t)> tap;

    // ---- the analysis thread
    AtvReceiver atv;
    double fs = 0;
    bool configured = false;
    std::vector<FpvChannel> chans;
    struct Meas { float level = -200, over = 0; double t = -1; bool present = false; };
    std::vector<Meas> meas;
    Fft fft{kFft};
    std::vector<float> win;
    double winSum = 0, winSq = 0;
    std::vector<double> acc;
    int accN = 0;
    std::vector<cf32> seg;
    int segFill = 0;
    double skipLeft = 0, segEvery = 0;
    double settleLeft = 0;
    double lastCentre = -1;
    double floorBin = 0;      // noise floor per bin (power), tracked: down at once, up slowly
    bool floorValid = false;
    uint64_t nIn = 0, nextPub = 0;
    std::vector<cf32> part;   // the start of a piece whose rest has not come in yet
    // the picture and the sound are decoded while this is open
    CarrierLook env;
    bool open = true;
    uint64_t openUntil = 0;
    bool pictured = false;    // there was a picture since the last reset, seen last at pictureAt
    uint64_t pictureAt = 0;
    double silentFrac = 0;    // part of a sound sample owed while it is shut
    std::vector<float> specOut;
    // the tuned channel
    double tunedHz = 0;
    int tunedIdx = -1;
    Mixer lo;
    double loOffset = 0;
    std::vector<cf32> shifted;
    // video
    AtvTelemetry video;
    uint64_t videoSeq = 0;
    // sound
    SubFilter sub[4];         // 6.0, 6.5, reference, and a subcarrier the user set beside those
    int subSel = 1;           // the one that is demodulated
    int subTurn = 0;          // outputs since the others were measured
    std::vector<float> disc;  // the discriminator's output: the last window, then the new samples
    size_t discN = 0;         // samples in it
    int toNext = 1;           // samples until the next output
    int audioD = 1;
    double audioRate = 0;
    ExactResampler rs;
    std::vector<float> mono;
    std::vector<cf32> yr, aud;
    cf32 prevY{0, 0};         // (0, 0): none yet, the first output gives no jump
    float prevIq[2] = {1, 0};
    float dcAcc = 0;
    double audioPow[3] = {0, 0, 0};
    float subDb[2] = {-120, -120};
    double subUsed = 0;
    float audioLevelDb = -120;
    bool audioPresent = false;
    std::unique_ptr<AudioOut> audio;
    std::vector<float> inter;
    float hist[kFpvRssiHist] = {};
    std::vector<float> rssiHist;
    uint64_t seqOut = 0;
    uint64_t nextHist = 0;

    Impl() {
        chans = fpvAllChannels();
        meas.assign(chans.size(), Meas());
        win.resize(kFft);
        for (int i = 0; i < kFft; i++) { win[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2 * M_PI * i / kFft)); winSum += win[(size_t)i]; winSq += (double)win[(size_t)i] * win[(size_t)i]; }
        acc.assign(kFft, 0.0);
        seg.assign(kFft, cf32(0, 0));
        atv.setSilent(true);
        atv.setModulation(1);
    }

    void log(const std::string& s) { std::function<void(const std::string&)> cb; { std::lock_guard<std::mutex> lk(mu); cb = logCb; } if (cb) cb(s); }

    void configure(double rate) {
        fs = rate;
        atv.configure(rate);
        configured = true;
        segEvery = std::max(1.0, rate / 400.0);
        nIn = 0; nextPub = (uint64_t)(kPublishSec * rate);
        nextHist = (uint64_t)rate;
        floorValid = false;
        resetSignal();
        audioD = std::max(1, (int)std::lround(rate / 250e3));
        audioRate = rate / audioD;
        sub[0].configure(rate, 6.0e6, audioD, 70e3);
        sub[1].configure(rate, 6.5e6, audioD, 70e3);
        sub[2].configure(rate, kRefHz, audioD, 70e3);
        subSel = 1; subTurn = 0;
        discN = kSubTaps; toNext = audioD;
        disc.assign((size_t)kSubTaps, 0.f);
        part.reserve(kPiece);
        subUsed = 6.5e6;
        rs.configure(audioRate, 48000.0);
        std::lock_guard<std::mutex> lk(mu);
        pub = FpvTelemetry();
    }

    void resetSignal() {
        atv.reset();
        std::fill(acc.begin(), acc.end(), 0.0); accN = 0; segFill = 0; skipLeft = 0;
        settleLeft = 0.15 * fs;
        prevY = cf32(0, 0);
        rs.reset();
        dcAcc = 0;
        video = AtvTelemetry();
        if (audio) audio->flush();
        part.clear();
        env.reset();
        open = true; openUntil = nIn + (uint64_t)(kStartSec * fs);
        pictured = false;
    }

    // No carrier and no picture any more: the decoders stand still until there is a carrier. After a picture the picture decoder keeps what it knows
    // of the transmitter: which end of the swing is the sync tip takes it 1.2 s to find when it is not the usual one. Otherwise it starts anew, so that
    // it does not stay on a try with the wrong end.
    void shut() {
        open = false;
        if (!pictured || nIn - pictureAt > (uint64_t)(kKeepSec * fs)) { atv.reset(); pictured = false; }
        video = AtvTelemetry();
        prevY = cf32(0, 0); prevIq[0] = 1; prevIq[1] = 0;
        std::fill(disc.begin(), disc.end(), 0.f); discN = kSubTaps; toNext = audioD; subTurn = 0;
        for (SubFilter& f : sub) { f.sumP = 0; f.nP = 0; }
        rs.reset();
        dcAcc = 0; silentFrac = 0;
        audioPresent = false; audioLevelDb = -120; subDb[0] = subDb[1] = -120;
    }

    bool ready() const { return configured && fs >= fpvTuning().minSampleRate - 1; }

    // ---------------------------------------------------------------- the spectrum
    void collect(const cf32* x, size_t n) {
        size_t i = 0;
        while (i < n) {
            if (settleLeft > 0) { const size_t k = std::min(n - i, (size_t)std::ceil(settleLeft)); settleLeft -= (double)k; i += k; continue; }
            if (skipLeft >= 1.0) { const size_t k = std::min(n - i, (size_t)skipLeft); skipLeft -= (double)k; i += k; continue; }
            const size_t k = std::min(n - i, (size_t)(kFft - segFill));
            for (size_t j = 0; j < k; j++) seg[(size_t)segFill + j] = isNumber(x[i + j]) ? x[i + j] : cf32(0, 0);
            segFill += (int)k; i += k;
            if (segFill >= kFft) {
                std::vector<cf32> t(seg);
                for (int j = 0; j < kFft; j++) t[(size_t)j] *= win[(size_t)j];
                fft.forward(t.data());
                for (int j = 0; j < kFft; j++) acc[(size_t)j] += std::norm(t[(size_t)j]);
                accN++;
                segFill = 0;
                skipLeft += segEvery - kFft;
                if (skipLeft < 0) skipLeft = 0;
            }
        }
    }

    // ---------------------------------------------------------------- the mixer and the sound
    void feedVideo(const cf32* x, size_t n, double off) {
        if (off == 0.0) { atv.feed(x, n); return; }
        shifted.resize(n);
        double re = lo.re, im = lo.im;
        const double dre = std::cos(-2 * M_PI * off / fs), dim = std::sin(-2 * M_PI * off / fs);
        for (size_t i = 0; i < n; i++) {
            shifted[i] = cf32(x[i].real() * (float)re - x[i].imag() * (float)im, x[i].real() * (float)im + x[i].imag() * (float)re);
            const double r = re * dre - im * dim;
            im = re * dim + im * dre; re = r;
        }
        const double a = 1.0 / std::sqrt(re * re + im * im);
        lo.re = re * a; lo.im = im * a;
        atv.feed(shifted.data(), n);
    }

    void feedAudio(const cf32* x, size_t n) {
        if (disc.size() < discN + n + 8) {   // keep the last window, make room
            std::memmove(disc.data(), disc.data() + discN - kSubTaps, kSubTaps * sizeof(float));
            discN = kSubTaps;
            disc.resize(std::max(disc.size(), 2 * (kSubTaps + n + 8)));
        }
        discriminate(x, n, prevIq[0], prevIq[1], disc.data() + discN);
        size_t end = discN + (size_t)toNext;   // one past the newest sample of the next output's window
        discN += n;
        // FM demodulation of the chosen subcarrier: Hz of deviation, scaled so that 50 kHz is full scale
        const float k = (float)(audioRate / (2 * M_PI) / 50e3);
        const cf32 turn = sub[subSel].turn;
        yr.clear();
        for (; end <= discN; end += (size_t)audioD) {
            const float* w = disc.data() + end - kSubTaps;
            const cf32 y = sub[subSel].at(w);
            if (++subTurn >= kMeasureEvery) { subTurn = 0; for (int m = 0; m < 3; m++) if (m != subSel) sub[m].at(w); }
            const float dr = y.real() * prevY.real() + y.imag() * prevY.imag(), di = y.imag() * prevY.real() - y.real() * prevY.imag();
            prevY = y;
            yr.emplace_back(fastAtan2(di * turn.real() + dr * turn.imag(), dr * turn.real() - di * turn.imag()) * k, 0.f);
        }
        toNext = (int)(end - discN);
        if (yr.empty()) return;
        aud.clear();
        rs.process(yr.data(), yr.size(), aud);
        mono.resize(aud.size());
        double e = 0;
        for (size_t i = 0; i < aud.size(); i++) {
            dcAcc += 0.002f * (aud[i].real() - dcAcc);
            float v = aud[i].real() - dcAcc;
            v = std::max(-1.f, std::min(1.f, v));
            mono[i] = audioPresent ? v : 0.f;
            e += (double)v * v;
        }
        if (!aud.empty()) {
            const double r = std::sqrt(e / (double)aud.size());
            audioLevelDb = (float)(20 * std::log10(std::max(r, 1e-6)));
        }
        emit();
    }

    // the sound of a shut receiver: the clock of the sound goes on
    void silence(size_t n) {
        silentFrac += (double)n * 48000.0 / fs;
        const size_t k = (size_t)silentFrac;
        silentFrac -= (double)k;
        mono.assign(k, 0.f);
        emit();
    }

    void emit() {
        if (mono.empty()) return;
        {
            std::lock_guard<std::mutex> lk(tapMu);
            if (tap) tap(mono.data(), mono.size());
        }
        if (silent.load()) return;
        if (!audio) {
            audio = std::make_unique<AudioOut>();
            audio->start(48000);
            audio->setStartThreshold(48000 / 5);
        }
        audio->setVolume(volume.load()); audio->setMuted(muted.load());
        const size_t nn = mono.size();
        inter.resize(nn * 2 + 2);
        for (size_t i = 0; i < nn; i++) { inter[2 * i] = mono[i]; inter[2 * i + 1] = mono[i]; }
        int frames = (int)nn;
        if (audio->playing()) {   // keep the queue near 0.2 s against the clock difference of radio and sound card
            const int queued = audio->bufferedFrames();
            if (queued > 14400 && frames > 1) frames--;
            else if (queued < 4800 && frames > 0) { inter[2 * (size_t)frames] = inter[2 * (size_t)frames - 2]; inter[2 * (size_t)frames + 1] = inter[2 * (size_t)frames - 1]; frames++; }
        }
        audio->write(inter.data(), frames);
    }

    // ---------------------------------------------------------------- the report
    void publish() {
        const double nowSec = (double)nIn / fs;
        const double c = lastCentre;
        // the spectrum of the last interval
        std::vector<float> bins(kFft);
        const bool fresh = accN >= 8;
        if (fresh) {
            const double norm = 1.0 / ((double)accN * winSum * winSum);
            for (int j = 0; j < kFft; j++) bins[(size_t)j] = (float)(acc[(size_t)j] * norm);
            std::fill(acc.begin(), acc.end(), 0.0); accN = 0;
            // the noise floor per bin: a low percentile of the central bins; it falls at once and rises by 0.2 dB a second
            std::vector<float> mid;
            const int half = (int)(0.4 * kFft);
            for (int j = -half; j < half; j++) mid.push_back(bins[(size_t)((j + kFft) % kFft)]);
            std::nth_element(mid.begin(), mid.begin() + (long)(mid.size() * 0.15), mid.end());
            const double est = std::max(1e-14, (double)mid[(size_t)(mid.size() * 0.15)] * 1.15);
            const bool heard = est > 1e-14;   // an interval of zeros (nothing came in) says nothing about the noise
            if (!floorValid || (heard && est < floorBin)) floorBin = est;
            else if (heard) floorBin = std::min(est, floorBin * std::pow(10.0, 0.2 * kPublishSec / 10.0));
            floorValid |= heard;
            // 256 points for the screen, dB
            specOut.assign(256, -140.f);
            for (int j = 0; j < 256; j++) {
                double s = 0;
                for (int q = 0; q < 4; q++) s += bins[(size_t)(((j * 4 + q) - 512 + kFft) % kFft)];
                specOut[(size_t)j] = (float)(10 * std::log10(std::max(1e-14, s / 4)));
            }
        }
        const double binHz = fs / kFft;
        const double floorWin = floorBin * (2 * kWindowHz / binHz) / 1.5;   // the noise in the window of a channel
        const float floorDb = (float)(10 * std::log10(std::max(1e-14, floorWin)));
        std::vector<FpvChannelInfo> info(chans.size());
        double tunedCfo = 0;
        for (size_t i = 0; i < chans.size(); i++) {
            Meas& m = meas[i];
            const double off = chans[i].freqHz - c;
            const bool inCap = c > 0 && std::fabs(off) <= fs / 2 - kWindowHz;
            if (fresh && inCap) {
                double p = 0, pf = 0;
                for (int j = 0; j < kFft; j++) {
                    const double f = (j < kFft / 2 ? j : j - kFft) * binHz;
                    if (std::fabs(f - off) <= kWindowHz) { p += bins[(size_t)j]; pf += bins[(size_t)j] * (f - off); }
                }
                p /= 1.5;
                m.level = (float)(10 * std::log10(std::max(1e-14, p)));
                m.over = m.level - floorDb;
                m.present = m.over >= kPresentDb;
                m.t = nowSec;
                if ((int)i == tunedIdx && p > 0) tunedCfo = pf / (p * 1.5);
            }
            FpvChannelInfo& f = info[i];
            f.name = chans[i].name; f.band = chans[i].band; f.ch = chans[i].ch; f.freqHz = chans[i].freqHz;
            f.levelDb = m.level; f.overDb = m.over; f.present = m.present && m.t >= 0; f.inCapture = inCap;
            f.ageSec = m.t < 0 ? -1 : nowSec - m.t;
        }
        // the audio subcarriers
        if (!audioOn.load() || !open) {
            audioPresent = false; subDb[0] = subDb[1] = -120;
        } else if (sub[2].nP >= 100) {   // fewer: just opened, too little to say which subcarrier there is
            for (int m = 0; m < 3; m++) sub[m].takePower(audioPow[m]);
            const double ref = std::max(1e-18, audioPow[2]);
            for (int m = 0; m < 2; m++) {
                const double f = m == 0 ? 6.0e6 : 6.5e6;
                subDb[m] = (float)(10 * std::log10(std::max(1e-18, audioPow[m]) / (ref * (f / kRefHz) * (f / kRefHz))));
            }
            const double want = subWanted.load();
            double use = want > 0 ? want : (subDb[0] > subDb[1] ? 6.0e6 : 6.5e6);
            if (use != subUsed) {
                subSel = use == 6.0e6 ? 0 : use == 6.5e6 ? 1 : 3;
                if (subSel == 3) sub[3].configure(fs, use, audioD, 70e3);
                subUsed = use; prevY = cf32(0, 0);
            }
            const int pick = want > 0 ? -1 : (subDb[0] > subDb[1] ? 0 : 1);
            audioPresent = want > 0 ? true : subDb[pick] >= 6.0f;
        }

        AtvTelemetry v;
        uint64_t s = videoSeq;
        if (atv.telemetry(v, s)) { videoSeq = v.seq; video = v; }
        if (video.state >= 1) { pictured = true; pictureAt = nIn; openUntil = nIn + (uint64_t)(kHoldSec * fs); }
        FpvTelemetry t;
        t.seq = ++seqOut;
        t.inputRate = fs; t.centreHz = c; t.tunedHz = tunedHz;
        t.tunedName = tunedIdx >= 0 ? chans[(size_t)tunedIdx].name : "";
        t.noiseFloorDb = floorDb;
        t.channels = std::move(info);
        t.video = video;
        t.overDb = 0; t.levelDb = -200;
        if (tunedIdx >= 0 && meas[(size_t)tunedIdx].t >= 0) { t.levelDb = meas[(size_t)tunedIdx].level; t.overDb = meas[(size_t)tunedIdx].over; }
        else if (fresh) {   // the centre is not on a channel: the whole band within +-5 MHz of the centre
            double p = 0;
            for (int j = 0; j < kFft; j++) { const double f = (j < kFft / 2 ? j : j - kFft) * binHz; if (std::fabs(f) <= kWindowHz) p += bins[(size_t)j]; }
            t.levelDb = (float)(10 * std::log10(std::max(1e-14, p / 1.5)));
            t.overDb = t.levelDb - floorDb;
        }
        t.cfoHz = tunedCfo;
        t.snrDb = video.snrDb;
        const bool carrier = t.overDb >= kPresentDb;
        t.state = video.state == 2 ? 2 : (video.state == 1 || carrier) ? 1 : 0;
        t.dataValid = video.state == 2 && video.dataValid;
        t.blocksOk = video.blocksOk; t.blocksBad = video.blocksBad;
        t.audioOn = audioOn.load();
        t.audioPresent = audioPresent;
        t.audioSubHz = subUsed;
        t.audioLevelDb = audioPresent ? audioLevelDb : -120;
        t.audioSubDb[0] = subDb[0]; t.audioSubDb[1] = subDb[1];
        t.spec = specOut; t.specSpanMhz = (float)(fs / 1e6);
        if (nIn >= nextHist) { nextHist += (uint64_t)fs; rssiHist.push_back(t.levelDb); if (rssiHist.size() > kFpvRssiHist) rssiHist.erase(rssiHist.begin()); }
        t.rssiHist = rssiHist;
        std::lock_guard<std::mutex> lk(mu);
        pub = std::move(t);
    }

    void feed(const cf32* x, size_t n) {
        if (!ready() || n == 0) return;
        if (clearReq.exchange(false)) { for (auto& m : meas) m = Meas(); floorValid = false; rssiHist.clear(); }
        if (resetReq.exchange(false)) resetSignal();
        const double c = centre.load();
        if (c != lastCentre) {
            lastCentre = c;
            resetSignal();
            tunedIdx = c > 0 ? fpvNearest(chans, c, kTuneWithinHz) : -1;
            tunedHz = tunedIdx >= 0 ? chans[(size_t)tunedIdx].freqHz : c;
            loOffset = tunedIdx >= 0 ? chans[(size_t)tunedIdx].freqHz - c : 0.0;
            lo.re = 1; lo.im = 0;
        }
        if (!part.empty()) {
            const size_t k = std::min(n, kPiece - part.size());
            part.insert(part.end(), x, x + k);
            x += k; n -= k;
            if (part.size() < kPiece) return;
            piece(part.data());
            part.clear();
        }
        for (; n >= kPiece; x += kPiece, n -= kPiece) piece(x);
        part.assign(x, x + n);
    }

    // kPiece samples. What is done depends on the count of the samples only, not on how they were handed over.
    void piece(const cf32* p) {
        collect(p, kPiece);
        for (size_t at = 0; at < kPiece; at += kLookEvery) {
            if (!env.look(p + at) || !env.carrier()) continue;
            open = true;
            openUntil = std::max(openUntil, nIn + (uint64_t)(kHoldSec * fs));
        }
        if (open && nIn >= openUntil) shut();
        if (open) feedVideo(p, kPiece, loOffset);
        if (audioOn.load()) {
            if (open) feedAudio(loOffset != 0.0 ? shifted.data() : p, kPiece);
            else silence(kPiece);
        }
        nIn += kPiece;
        if (nIn >= nextPub) { nextPub = nIn + (uint64_t)(kPublishSec * fs); publish(); }
    }
};

FpvReceiver::FpvReceiver() : p_(new Impl) {}
FpvReceiver::~FpvReceiver() = default;
void FpvReceiver::configure(double inputRateHz) { p_->configure(inputRateHz); }
void FpvReceiver::setSignalOffset(double) {}
void FpvReceiver::setCenterHz(double hz) { p_->centre = hz; }
bool FpvReceiver::ready() const { return p_->ready(); }
void FpvReceiver::reset() { p_->resetReq = true; }
void FpvReceiver::clearChannels() { p_->clearReq = true; }
void FpvReceiver::feed(const cf32* x, size_t n) { p_->feed(x, n); }
bool FpvReceiver::telemetry(FpvTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}
std::shared_ptr<const AtvFrame> FpvReceiver::frame(uint64_t& lastSeq) { return p_->atv.frame(lastSeq); }
void FpvReceiver::setLogCallback(std::function<void(const std::string&)> cb) {
    { std::lock_guard<std::mutex> lk(p_->mu); p_->logCb = cb; }
    p_->atv.setLogCallback(std::move(cb));
}
void FpvReceiver::setDeinterlace(int mode) { p_->atv.setDeinterlace(mode); }
void FpvReceiver::setStandard(int system, int colour) { p_->atv.setStandard(system, colour); }
void FpvReceiver::setColour(bool on) { p_->atv.setColour(on); }
void FpvReceiver::setSaturation(float s) { p_->atv.setSaturation(s); }
void FpvReceiver::setAudio(bool on) { p_->audioOn = on; }
void FpvReceiver::setAudioSubcarrier(double hz) { p_->subWanted = hz; }
void FpvReceiver::setVolume(float v) { p_->volume = std::max(0.f, std::min(1.f, v)); }
void FpvReceiver::setMuted(bool m) { p_->muted = m; }
void FpvReceiver::setSilent(bool s) { p_->silent = s; }
void FpvReceiver::setAudioTap(std::function<void(const float*, size_t)> cb) { std::lock_guard<std::mutex> lk(p_->tapMu); p_->tap = std::move(cb); }

ModeTuning fpvTuning() {
    ModeTuning t;
    t.stdMode = 103; t.id = "fpv"; t.name = "FPV video (analog)";
    t.minMhz = 900; t.maxMhz = 6000; t.defMhz = 5806;   // Raceband 5
    t.sampleRate = 20e6; t.basebandHz = 18e6; t.bandwidthMhz = 18;
    t.minSampleRate = 16e6;
    t.tuneOffsetHz = 0;
    t.carrierAtCentre = true;   // the video carrier sits on the channel centre
    return t;
}

} // namespace dect2
