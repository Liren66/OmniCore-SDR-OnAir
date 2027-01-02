// STANAG 4529 receiver and test generator; see hfu_4529.h. The frame, the scrambler, the rates and the interleaver come from the parts of
// STANAG 4285 (hfu_4285_parts.h); here are the search, the channel estimate and the equalizer at 1200 symbols a second.
#include "dect2/hfutil/hfu_4529.h"
#include "dect2/common/bits.h"
#include "hfu_4285_parts.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>

namespace dect2::hfu {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr int kSps = 20, kDec = 10;                    // 24 kHz: 20 samples a symbol; the receiver works on two a symbol
constexpr int kFrame = 256, kSpan = kFrame + 80;       // symbols of a frame, and with the sync of the next one
constexpr int kReach = 8, kTaps = 2 * kReach + 1;      // paths up to 8 symbols (6.7 ms) either side of the strongest
constexpr int kMaxTaps = 10, kOrd = 5;                 // paths in use; functions of time per path
constexpr int kBins = 25, kBlk = 16;                   // carrier search: +-90 Hz in steps of 7.5 Hz
constexpr int kLook = 4;                               // frames added in the search

struct C { float r = 0, i = 0; };
inline C operator+(C a, C b) { return {a.r + b.r, a.i + b.i}; }
inline C operator-(C a, C b) { return {a.r - b.r, a.i - b.i}; }
inline C operator*(C a, C b) { return {a.r * b.r - a.i * b.i, a.r * b.i + a.i * b.r}; }
inline C operator*(C a, float s) { return {a.r * s, a.i * s}; }
inline C conj(C a) { return {a.r, -a.i}; }
inline float norm(C a) { return a.r * a.r + a.i * a.i; }
inline C unit(double a) { return {(float)std::cos(a), (float)std::sin(a)}; }
inline C point(int t) { return unit((t & 7) * kPi / 4); }

// root raised cosine, roll-off 0.2, 12 symbols, 20 samples a symbol
const std::vector<float>& pulse() {
    static const std::vector<float> h = [] {
        const int half = 6 * kSps;
        const double b = 0.2;
        std::vector<float> v((size_t)(2 * half + 1));
        double e = 0;
        for (int i = -half; i <= half; i++) {
            const double t = (double)i / kSps;
            double x;
            if (i == 0) x = 1 - b + 4 * b / kPi;
            else if (std::fabs(std::fabs(4 * b * t) - 1) < 1e-9) x = b / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * b)) + (1 - 2 / kPi) * std::cos(kPi / (4 * b)));
            else x = (std::sin(kPi * t * (1 - b)) + 4 * b * t * std::cos(kPi * t * (1 + b))) / (kPi * t * (1 - 16 * b * b * t * t));
            v[(size_t)(i + half)] = (float)x;
            e += x * x;
        }
        for (auto& x : v) x = (float)(x / std::sqrt(e));
        return v;
    }();
    return h;
}

// Solves (or inverts) a Hermitian positive matrix kept in its lower half, row by row
struct Herm {
    int n = 0;
    std::vector<C> a;
    void init(int k) { n = k; a.assign((size_t)k * (size_t)k, C{}); }
    C& at(int i, int j) { return a[(size_t)i * (size_t)n + (size_t)j]; }
    static C dot(const C* x, const C* y, int k) {      // sum x conj(y)
        float r = 0, i = 0;
        for (int m = 0; m < k; m++) { r += x[m].r * y[m].r + x[m].i * y[m].i; i += x[m].i * y[m].r - x[m].r * y[m].i; }
        return {r, i};
    }
    void factor() {                                    // L below, 1 / L_ii on the diagonal
        for (int j = 0; j < n; j++) {
            const float d = at(j, j).r - dot(&at(j, 0), &at(j, 0), j).r;
            const float inv = 1.f / std::sqrt(std::max(d, 1e-9f));
            at(j, j) = {inv, 0};
            for (int i = j + 1; i < n; i++) at(i, j) = (at(i, j) - dot(&at(i, 0), &at(j, 0), j)) * inv;
        }
    }
    void solve(C* b) {
        for (int i = 0; i < n; i++) { C s = b[i]; for (int j = 0; j < i; j++) s = s - at(i, j) * b[j]; b[i] = s * at(i, i).r; }
        for (int i = n - 1; i >= 0; i--) { const C s = b[i] * at(i, i).r; b[i] = s; for (int j = 0; j < i; j++) b[j] = b[j] - conj(at(i, j)) * s; }
    }
};

struct Rate { int bps; const char* name; };            // in the order of kP4285
const Rate kRate[] = {{1200, "1200 bit/s coded (8-PSK), short interleaver"}, {600, "600 bit/s coded (4-PSK), short interleaver"}, {300, "300 bit/s coded, short interleaver"},
                      {150, "150 bit/s coded, short interleaver"}, {75, "75 bit/s coded, short interleaver"}, {0, ""},
                      {1800, "1800 bit/s uncoded (8-PSK)"}, {1200, "1200 bit/s uncoded (4-PSK)"}, {600, "600 bit/s uncoded (2-PSK)"},
                      {1200, "1200 bit/s coded (8-PSK), long interleaver"}, {600, "600 bit/s coded (4-PSK), long interleaver"}, {300, "300 bit/s coded, long interleaver"},
                      {150, "150 bit/s coded, long interleaver"}, {75, "75 bit/s coded, long interleaver"}, {0, ""}};
static_assert(sizeof kRate / sizeof *kRate == (size_t)kNP4285);

const char kLtrs[33] = "\0E\nA SIU\rDRJNFCKTZLWHYPQOBG\0MXV\0", kFigs[33] = "\0" "3\n- '87\r\0004\0,\0:(5+)2\0006019?\0\0./=\0";
bool printable(uint8_t c) { return (c >= 32 && c < 127) || c == 10 || c == 13; }
}  // namespace

// ---- What the bits carry ----
BitLayers::BitLayers() { reset(); }
void BitLayers::reset() {
    p_ = Parser5066();
    u_.clear(); s_.clear();
    for (const auto& [d, st] : {std::pair{5, 1}, {5, 2}, {8, 1}}) { Uart u; u.data = d; u.stop = st; u_.push_back(u); }
    for (int l = 0; l < 2; l++) for (int p = 0; p < 8; p++) { Sync s; s.lsb = l == 0; s.phase = p; s_.push_back(s); }
    reg_ = 0; n_ = lastFit_ = 0; kind_ = Kind::Unknown;
}
const char* BitLayers::kindName() const {
    switch (kind_) {
    case Kind::S5066: return "STANAG 5066 frames";
    case Kind::Ita2: return "ITA2 start-stop text";
    case Kind::AsciiAsync: return "ASCII start-stop text";
    case Kind::AsciiSync: return "plain ASCII text";
    case Kind::Opaque: return "encrypted or unknown, only counted";
    default: return "not known yet";
    }
}
void BitLayers::say(std::string& held, Kind k) {
    kind_ = k; lastFit_ = n_;
    if (onText && !held.empty()) onText(held);
    held.clear();
}
void BitLayers::uart(Uart& u, uint8_t b, Kind k) {
    if (u.st < 0) { if (!b) { u.st = 0; u.v = 0; } return; }
    if (u.st < u.data) { u.v |= (uint32_t)b << u.st; u.st++; return; }
    if (b && ++u.st < u.data + u.stop) return;
    u.st = -1;
    u.hist = (u.hist << 1) | b;
    u.chars++;
    if (b) {
        if (u.data == 5) {
            if (u.v == 31) u.figs = false;
            else if (u.v == 27) u.figs = true;
            else if (const char c = (u.figs ? kFigs : kLtrs)[u.v]) u.held += c;
        } else if (printable((uint8_t)u.v)) u.held += (char)u.v;
        else u.hist &= ~(uint64_t)1;
    }
    // 60 of the last 64 characters must be framed: chance does that once in 10^13
    if (u.chars >= 64 && bits::popcount64(u.hist) >= 60) say(u.held, k);
    else if (u.held.size() > 64) u.held.erase(0, u.held.size() - 64);
}
void BitLayers::push(uint8_t b) {
    n_++;
    p_.pushBit(b, [this](const D5066& d) { kind_ = Kind::S5066; lastFit_ = n_; if (on5066) on5066(d); });
    if (kind_ == Kind::S5066 && n_ - lastFit_ < 40000) return;
    uart(u_[0], b, Kind::Ita2);
    if (kind_ != Kind::Ita2 || n_ - lastFit_ > 64) { uart(u_[1], b, Kind::Ita2); uart(u_[2], b, Kind::AsciiAsync); }
    reg_ = (reg_ << 1) | b;
    if (kind_ == Kind::Ita2 || kind_ == Kind::AsciiAsync) { if (n_ - lastFit_ > 4096) kind_ = Kind::Unknown; return; }
    for (auto& s : s_) {
        if ((int)(n_ & 7) != s.phase) continue;
        uint8_t v = (uint8_t)reg_;
        if (s.lsb) v = bits::reverse8(v);
        s.hist = (s.hist << 1) | (uint64_t)printable(v);
        s.chars++;
        if (printable(v)) s.held += (char)v;
        if (s.chars >= 64 && bits::popcount64(s.hist) >= 62) {
            // the same letter over and over is a pattern, not a text
            if (s.held.find_first_not_of(s.held[0]) != std::string::npos) say(s.held, Kind::AsciiSync);
        } else if (s.held.size() > 64) s.held.erase(0, s.held.size() - 64);
    }
    if (n_ - lastFit_ > 4096) kind_ = Kind::Opaque;
}

// ---- Receiver ----
struct Stanag4529Rx::Impl {
    double carrier = 1800;
    int force = -1;
    std::function<void(uint8_t)> bitSink;
    std::function<void(const std::string&)> evSink;
    BitLayers layers;
    S4529Status st;

    std::vector<int> sy = sync4285(), scr = scr4285();
    C ref[kSpan];                      // the known symbols, and the scrambler under the data
    bool data[kSpan];
    float basis[kSpan][kOrd];
    C binRot[kBins][kBlk];

    // front end
    std::vector<C> mix;                // one turn of the mixer (it repeats after 24000 / gcd samples)
    size_t mixPos = 0;
    std::vector<C> raw;
    std::vector<C> x;                  // two samples a symbol
    size_t cursor = 0;

    // search
    std::vector<float> grid;           // [frame][position][bin]
    uint64_t searched = 0;
    float bestSum = 0;
    size_t bestPos = 0;
    int bestBin = 0, sinceBest = -1;

    // tracking
    bool tracking = false, confirmed = false;
    size_t pos = 0;
    double cfo = 0;                    // radians a sample (half a symbol)
    float prof[kTaps] = {}, lam[kOrd] = {}, sigma2 = 1, level = 0, hold = 0;
    double probeSum = 0, halfSum[2] = {0, 0}, centre = 0;
    int probeFrames = 0;
    std::vector<uint8_t> waiting;

    struct Hyp {
        int idx = 0;
        Delay4285 d;
        Viterbi v;
        std::vector<float> rep;
        std::vector<std::pair<float, float>> pend;
        size_t pendAt = 0;
        uint32_t reg = 0, enc = 0;
        int skip = 0;                  // pairs until the interleaver is full
        double agree = 0, all = 0, zero = 0;   // zero: what an unbroken run of zeros would score
        uint64_t pairs = 0;
        std::vector<uint8_t> early;    // bits decided before the rate was known
    };
    std::vector<Hyp> hyps;
    int locked = -1;

    Impl() {
        for (int k = 0; k < kSpan; k++) {
            const int f = k % kFrame;
            ref[k] = f < 80 ? point(sy[(size_t)f] * 4) : point(scr[(size_t)(f - 80)]);
            data[k] = f >= 80 && isData4285(f - 80);
            for (int q = 0; q < kOrd; q++) basis[k][q] = (float)((q ? std::sqrt(2.0) : 1.0) * std::cos(kPi * q * (k + 0.5) / kSpan));
        }
        for (int b = 0; b < kBins; b++) for (int m = 0; m < kBlk; m++) binRot[b][m] = unit(-2 * kPi * (b - kBins / 2) * 7.5 * m * 5 / 1200.0);
        clear();
    }
    void clear() {
        const int f = (int)std::lround(carrier);
        int g = 24000, h = std::max(1, f);
        while (h) { const int t = g % h; g = h; h = t; }
        mix.resize((size_t)(24000 / g));
        for (size_t i = 0; i < mix.size(); i++) mix[i] = unit(-2 * kPi * (double)((uint64_t)i * (uint64_t)f % 24000) / 24000.0);
        mixPos = 0;
        raw.assign(pulse().size() - 1, C{});
        x.assign(2 * kReach + 2, C{});
        cursor = x.size();
        st = S4529Status();
        layers.reset();
        restart();
    }
    void restart() {
        grid.assign((size_t)kLook * 2 * kFrame * kBins, 0.f);
        searched = 0; bestSum = 0; sinceBest = -1;
        tracking = confirmed = false; locked = -1;
        hyps.clear(); waiting.clear();
    }
    void event(const std::string& s) { if (evSink) evSink(s); }
    void emit(uint8_t b) {
        if (!confirmed) { waiting.push_back(b); return; }
        st.bitsOut++;
        if (bitSink) bitSink(b);
        layers.push(b);
    }

    // One start position: the sync against the samples for every carrier bin; true when a frame was found
    bool look() {
        C bl[kBlk];
        float e = 1e-20f;
        const C* p = &x[cursor];
        for (int b = 0; b < kBlk; b++) {
            C s;
            for (int k = 5 * b; k < 5 * b + 5; k++) { const C v = p[2 * k]; s = sy[(size_t)k] ? s - v : s + v; e += norm(v); }
            bl[b] = s;
        }
        const size_t slot = (size_t)(searched % (2 * kFrame)), row = (size_t)(searched / (2 * kFrame) % kLook);
        float top = 0;
        int topBin = 0;
        const float scale = 1.f / (80.f * e);
        for (int b = 0; b < kBins; b++) {
            float r = 0, i = 0;
            for (int m = 0; m < kBlk; m++) { r += bl[m].r * binRot[b][m].r - bl[m].i * binRot[b][m].i; i += bl[m].r * binRot[b][m].i + bl[m].i * binRot[b][m].r; }
            grid[(row * 2 * kFrame + slot) * kBins + (size_t)b] = (r * r + i * i) * scale;
            float s = 0;
            for (int f = 0; f < kLook; f++) s += grid[((size_t)f * 2 * kFrame + slot) * kBins + (size_t)b];
            if (s > top) { top = s; topBin = b; }
        }
        // noise gives chi-square sums of mean 4/80: 0.42 is passed by chance about once in 10^10 places
        if (top > 0.42f && top > bestSum) { bestSum = top; bestPos = cursor; bestBin = topBin; if (sinceBest < 0) sinceBest = 0; }
        searched++; cursor++;
        return sinceBest >= 0 && ++sinceBest > 200;    // the sync repeats inside itself after 31 symbols: wait for the true peak
    }

    void start() {
        // back to the first frame of the ones that were added
        size_t back = 0;
        const int64_t now = (int64_t)searched - 1 - (int64_t)(cursor - 1 - bestPos);
        for (int f = 1; f < kLook; f++) {
            const int64_t at = now - f * 2 * kFrame;
            if (at < 0 || bestPos < (size_t)(f * 2 * kFrame + 2 * kReach + 2)) break;
            if (grid[(size_t)(at % (kLook * 2 * kFrame)) * kBins + (size_t)bestBin] > 0.12f) back = (size_t)f;
        }
        const C* p = &x[bestPos];
        double m[3];
        const double f0 = (bestBin - kBins / 2) * 7.5;
        for (int o = 0; o < 3; o++) {
            C s;
            for (int k = 0; k < 80; k++) s = s + p[2 * k] * unit(-2 * kPi * (f0 + (o - 1) * 5.0) * k / 1200.0) * (sy[(size_t)k] ? -1.f : 1.f);
            m[o] = std::sqrt((double)norm(s));
        }
        const double den = m[0] - 2 * m[1] + m[2];
        cfo = 2 * kPi * (f0 + (den < 0 ? std::clamp(2.5 * (m[0] - m[2]) / den, -5.0, 5.0) : 0.0)) / 2400.0;
        pos = bestPos - back * 2 * kFrame;
        tracking = true; confirmed = false;
        std::fill(prof, prof + kTaps, 0.f);
        const float l0[kOrd] = {1, 0.6f, 0.3f, 0.15f, 0.08f};
        std::copy(l0, l0 + kOrd, lam);
        sigma2 = 0; level = 0; hold = 0.5f; probeSum = halfSum[0] = halfSum[1] = 0; probeFrames = 0; centre = 0;
        hyps.clear(); locked = -1; waiting.clear();
        for (int i = 0; i < kNP4285; i++) {
            if (!kRate[i].bps) continue;
            if (force >= 0 && i != (force >= 10 ? force - 10 + 9 : force)) continue;
            Hyp h;
            h.idx = i;
            if (kP4285[i].coded) { h.d.init(kP4285[i].j); h.skip = 31 * kP4285[i].j * 32 / (2 * kP4285[i].rep); }
            hyps.push_back(std::move(h));
        }
        if (force >= 0 && !hyps.empty()) locked = 0;
    }

    // ---- one frame ----
    C y[2][kSpan + 2 * kReach];        // both half-symbol phases, turned to the carrier; index 0 is symbol -kReach
    float wt[kSpan + 2 * kReach];      // 0 for lost samples, less for impulses
    int tap[kMaxTaps]; int nt = 0;
    C g[2][kMaxTaps][kOrd];
    C mean[kSpan]; float var[kSpan];

    C gain(int ph, int t, int k) const { C s; const int kk = std::clamp(k, 0, kSpan - 1); for (int q = 0; q < kOrd; q++) s = s + g[ph][t][q] * basis[kk][q]; return s; }

    void estimate(const float* p) {    // the channel over the frame from the symbols in mean / var, with the paths' usual strength as the prior
        const int n = nt * kOrd;
        Herm h;
        h.init(n);
        std::vector<C> b[2];
        b[0].assign((size_t)n, C{}); b[1] = b[0];
        std::vector<C> row((size_t)n);
        for (int k = 0; k < kSpan; k++) {
            if (wt[k + kReach] <= 0) continue;
            float unknown = 0;
            C s[kMaxTaps];
            for (int t = 0; t < nt; t++) {
                const int j = k - tap[t];
                if (j < 0 || j >= kSpan) { unknown += p[t]; continue; }
                s[t] = mean[j]; unknown += p[t] * var[j];
            }
            const float w = wt[k + kReach] / (sigma2 + unknown);
            if (w * sigma2 < 0.02f) continue;
            for (int t = 0; t < nt; t++) for (int q = 0; q < kOrd; q++) row[(size_t)(t * kOrd + q)] = conj(s[t]) * basis[k][q];
            for (int i = 0; i < n; i++) {
                const C ri = row[(size_t)i] * w;
                C* a = &h.at(i, 0);
                for (int j = 0; j <= i; j++) { a[j].r += ri.r * row[(size_t)j].r + ri.i * row[(size_t)j].i; a[j].i += ri.i * row[(size_t)j].r - ri.r * row[(size_t)j].i; }
                for (int ph = 0; ph < 2; ph++) b[ph][(size_t)i] = b[ph][(size_t)i] + ri * y[ph][k + kReach];
            }
        }
        float ls = 0;
        for (float l : lam) ls += l;
        for (int t = 0; t < nt; t++) for (int q = 0; q < kOrd; q++) h.at(t * kOrd + q, t * kOrd + q).r += ls / (p[t] * lam[q]);
        h.factor();
        for (int ph = 0; ph < 2; ph++) { h.solve(b[ph].data()); std::memcpy((void*)g[ph], (const void*)b[ph].data(), sizeof(C) * (size_t)n); }
        for (int ph = 0; ph < 2; ph++) for (int t = nt; t < kMaxTaps; t++) for (auto& v : g[ph][t]) v = C{};
    }

    // One block of 32 data symbols between known ones: linear estimate with soft decisions fed back (expectation propagation)
    void equalize(int d0, int order, C* me, float* ve) {
        constexpr int N = 32;
        const int lo = std::max(-kReach, d0 + tapMin()), hi = std::min(kSpan + kReach - 1, d0 + N - 1 + tapMax());
        Herm a0, a;
        a0.init(N);
        C b0[N];
        for (int k = lo; k <= hi; k++) {
            if (wt[k + kReach] <= 0) continue;
            const float w = wt[k + kReach] / sigma2;
            for (int ph = 0; ph < 2; ph++) {
                C r = y[ph][k + kReach], hc[kMaxTaps];
                int col[kMaxTaps], m = 0;
                for (int t = 0; t < nt; t++) {
                    const int j = k - tap[t];
                    if (j < 0 || j >= kSpan) continue;
                    const C gk = gain(ph, t, k);
                    if (j >= d0 && j < d0 + N) { hc[m] = gk * ref[j]; col[m++] = j - d0; } else r = r - gk * mean[j];
                }
                for (int u = 0; u < m; u++) {
                    b0[col[u]] = b0[col[u]] + conj(hc[u]) * r * w;
                    for (int v = 0; v < m; v++) if (col[v] <= col[u]) a0.at(col[u], col[v]) = a0.at(col[u], col[v]) + conj(hc[u]) * hc[v] * w;
                }
            }
        }
        float sv[N]; C sm[N];
        for (int i = 0; i < N; i++) sv[i] = 1;
        const int np = 1 << order, step = 8 >> order;
        C pt[8];
        for (int i = 0; i < np; i++) pt[i] = point(i * step);
        std::vector<C> inv((size_t)(N * N));
        for (int it = 0; it < 4; it++) {
            a = a0;
            for (int i = 0; i < N; i++) a.at(i, i).r += 1.f / sv[i];
            a.factor();
            // the inverse of L, then mean and variance of every symbol
            float cv[N] = {};
            C cm[N];
            for (int i = 0; i < N; i++) cm[i] = b0[i] + sm[i] * (1.f / sv[i]);
            a.solve(cm);
            for (int c = 0; c < N; c++) {
                C* z = &inv[(size_t)(c * N)];
                for (int i = c; i < N; i++) {
                    C s = i == c ? C{1, 0} : C{};
                    for (int j = c; j < i; j++) s = s - a.at(i, j) * z[j];
                    z[i] = s * a.at(i, i).r;
                    cv[c] += norm(z[i]);
                }
            }
            for (int i = 0; i < N; i++) {
                const float ie = std::max(1.f / cv[i] - 1.f / sv[i], 1e-4f), e = 1.f / ie;
                const C m = (cm[i] * (1.f / cv[i]) - sm[i] * (1.f / sv[i])) * e;
                me[i] = m; ve[i] = e;
                float l[8], mx = -1e30f, sum = 0;
                for (int q = 0; q < np; q++) { l[q] = 2 * (m.r * pt[q].r + m.i * pt[q].i) * ie; mx = std::max(mx, l[q]); }
                C pm;
                for (int q = 0; q < np; q++) { l[q] = std::exp(l[q] - mx); sum += l[q]; pm = pm + pt[q] * l[q]; }
                pm = pm * (1.f / sum);
                const float pv = std::max(1.f - norm(pm), 1e-3f);
                mean[d0 + i] = pm * ref[d0 + i]; var[d0 + i] = pv;
                const float iv = 1.f / pv - ie;
                if (iv > 1e-3f) {
                    const float ni = 0.3f / sv[i] + 0.7f * iv;
                    sm[i] = (sm[i] * (0.3f / sv[i]) + (pm * (1.f / pv) - m * ie) * 0.7f) * (1.f / ni);
                    sv[i] = 1.f / ni;
                }
            }
        }
    }
    int tapMin() const { return *std::min_element(tap, tap + nt); }
    int tapMax() const { return *std::max_element(tap, tap + nt); }

    static void soft(int order, C m, float ve, std::vector<float>& ll) {
        const float s = 2.f / ve;
        if (order == 1) { ll.push_back(2 * m.r * s); return; }
        float l[8];
        const int np = 1 << order;
        static const int g4[4] = {0, 2, 6, 4};
        for (int b = 0; b < np; b++) { const C t = point(order == 2 ? g4[b] : k3bit4285[b]); l[b] = (m.r * t.r + m.i * t.i) * s; }
        for (int i = order - 1; i >= 0; i--) {
            float m0 = -1e30f, m1 = -1e30f;
            for (int b = 0; b < np; b++) { float& q = (b >> i) & 1 ? m1 : m0; const float hi = std::max(q, l[b]); q = hi + std::log1p(std::exp(std::min(q, l[b]) - hi)); }
            ll.push_back(m0 - m1);
        }
    }

    void frame() {
        float e = 0; int n = 0;
        C r = unit(0); const C rs = unit(-cfo);
        for (int k = -kReach; k < kSpan + kReach; k++) for (int ph = 0; ph < 2; ph++) {
            const C v = x[(size_t)((int64_t)pos + 2 * k + ph)] * r;
            r = r * rs;
            y[ph][k + kReach] = v;
            const float p = norm(v);
            if (p > 0) { e += p; n++; }
        }
        r = C{};
        const float avg = n ? e / (float)n : 0;
        const bool empty = n < kSpan / 2 || (level > 0 && avg < 1e-4f * level);
        if (level == 0) level = avg;
        const float lim = 6 * std::min(avg, 2 * level);
        for (int k = 0; k < kSpan + 2 * kReach; k++) {
            const float p = std::max(norm(y[0][k]), norm(y[1][k]));
            wt[k] = p <= 0 || empty ? 0.f : p > lim ? lim / p * 0.2f : 1.f;
        }
        std::vector<float> ll[4];
        if (empty) { for (int o = 1; o <= 3; o++) ll[o].assign((size_t)(128 * o), 0.f); feed(ll); return; }
        level += 0.2f * (std::min(avg, 3 * level) - level);

        // strength of every path, from the two syncs in halves (so that fading does not hide one)
        float now[kTaps], tot = 0;
        double metric = 0;
        for (int t = 0; t < kTaps; t++) {
            float s = 0;
            for (int part = 0; part < 4; part++) for (int ph = 0; ph < 2; ph++) {
                C c; const int k0 = (part & 1) * 40 + (part >> 1) * kFrame;
                for (int k = k0; k < k0 + 40; k++) { const int at = k + t; const C v = y[ph][at] * std::min(1.f, wt[at]); c = c + v * ref[k].r; }
                s += norm(c) * (1.f / (8 * 1600.f));
            }
            now[t] = std::max(0.f, s - avg / 40);
        }
        const float al = probeFrames ? 0.15f : 1.f;
        for (int t = 0; t < kTaps; t++) { prof[t] += al * (now[t] - prof[t]); tot += prof[t]; }
        const int peak = (int)(std::max_element(prof, prof + kTaps) - prof);
        int ord[kTaps];
        for (int t = 0; t < kTaps; t++) ord[t] = t;
        std::sort(ord, ord + kTaps, [&](int a, int b) { return prof[a] > prof[b]; });
        nt = 0;
        float pr[kMaxTaps];
        for (int i = 0; i < kTaps && nt < kMaxTaps; i++) if (i == 0 || prof[ord[i]] > 0.02f * prof[peak]) { tap[nt] = ord[i] - kReach; pr[nt++] = std::max(prof[ord[i]], 1e-3f * avg); }
        if (sigma2 <= 0) sigma2 = std::max(avg - tot, 0.02f * avg);
        sigma2 = std::max(sigma2, 1e-3f * avg);

        // does the frame still fit: sync halves and the known symbols between the data, each on the strongest path
        const auto fit = [&](int k0, int len) {
            C c; float en = 1e-20f;
            for (int k = k0; k < k0 + len; k++) { const C v = y[0][k + peak]; c = c + v * conj(ref[k]); en += norm(v); }
            return (double)norm(c) / (len * en);
        };
        if (probeFrames && hold > 0.12f && fit(kFrame, 80) < 0.05) for (int k = kFrame + kReach; k < kSpan + 2 * kReach; k++) wt[k] = 0;   // the last frame
        const double h0 = fit(0, 40), h1 = fit(40, 40);
        const double pb = (fit(112, 16) + fit(160, 16) + fit(208, 16)) / 3;
        metric = (h0 + h1) / 2;
        hold += 0.12f * ((float)metric - hold);
        probeSum += pb; halfSum[0] += h0; halfSum[1] += h1; probeFrames++;
        st.frames++;

        // the soft symbols of the rate in use, or of each kind of modulation while it is not known
        bool want[4] = {};
        for (size_t i = 0; i < hyps.size(); i++) if (locked < 0 || (int)i == locked) want[kP4285[hyps[i].idx].phyBits] = true;
        for (int k = 0; k < kSpan; k++) { mean[k] = data[k] ? C{} : ref[k]; var[k] = data[k] ? 1.f : 0.f; }
        estimate(pr);
        C g1[2][kMaxTaps][kOrd];
        std::memcpy((void*)g1, (const void*)g, sizeof g);
        for (int o = 1; o <= 3; o++) {
            if (!want[o]) continue;
            for (int k = 0; k < kSpan; k++) if (data[k]) { mean[k] = C{}; var[k] = 1; }
            std::memcpy((void*)g, (const void*)g1, sizeof g);
            C me[128]; float ve[128];
            for (int pass = 0; pass < 2; pass++) {
                if (pass) estimate(pr);
                for (int b = 0; b < 4; b++) equalize(80 + 48 * b, o, me + 32 * b, ve + 32 * b);
            }
            for (int k = 0; k < 128; k++) soft(o, me[k], ve[k], ll[o]);
        }
        learn(avg);
        feed(ll);
        confirm();
        if (confirmed && hold < 0.032f) { event("STANAG 4529: signal lost"); st.state = 0; st.why.clear(); cursor = pos + 2 * kFrame; restart(); }
    }

    // noise, carrier, speed of the fading and place of the paths, for the next frame
    void learn(float avg) {
        float res = 0; int n = 0;
        for (int k = 0; k < kFrame; k++) {
            if (data[k] || wt[k + kReach] < 1) continue;
            bool clean = true;
            for (int t = 0; t < nt; t++) { const int j = k - tap[t]; if (j < 0 || var[j] > 0.3f) clean = false; }
            if (!clean) continue;
            for (int ph = 0; ph < 2; ph++) { C v = y[ph][k + kReach]; for (int t = 0; t < nt; t++) v = v - gain(ph, t, k) * mean[k - tap[t]]; res += norm(v); n++; }
        }
        if (n > 40) {
            const float s = res / (float)n * 1.15f;
            const float was = sigma2;
            sigma2 += (probeFrames < 4 ? 0.5f : 0.2f) * (s - sigma2);
            sigma2 = std::clamp(sigma2, std::max(was * 0.5f, 1e-3f * avg), std::max(was * 2.f, 1e-3f * avg));
        }
        C turn;
        float eq[kOrd] = {}, es = 1e-20f;
        for (int ph = 0; ph < 2; ph++) for (int t = 0; t < nt; t++) {
            for (int q = 0; q < kOrd; q++) { eq[q] += norm(g[ph][t][q]); es += norm(g[ph][t][q]); }
            for (int k = 28; k + 40 < kSpan - 20; k += 40) turn = turn + gain(ph, t, k + 40) * conj(gain(ph, t, k));
        }
        for (int q = 0; q < kOrd; q++) lam[q] = std::max(lam[q] + 0.2f * (eq[q] / es - lam[q]), q ? 0.004f : 0.05f);
        const double d = std::atan2(turn.i, turn.r) / 80.0;
        cfo = std::clamp(cfo + (probeFrames < 5 ? 0.5 : 0.1) * d, -2 * kPi * 100 / 2400, 2 * kPi * 100 / 2400);
        // keep the paths in the middle of the window: move by half a symbol when they have drifted that far
        double c = 0, w = 1e-20;
        for (int t = 0; t < nt; t++) for (int ph = 0; ph < 2; ph++) for (int q = 0; q < kOrd; q++) { const double p = norm(g[ph][t][q]); c += p * (2 * tap[t] + ph); w += p; }
        centre += 0.1 * (c / w - centre);
        int lo = kTaps, hi = -1;
        for (int t = 0; t < kTaps; t++) if (prof[t] > 0.1f * *std::max_element(prof, prof + kTaps)) { lo = std::min(lo, t); hi = std::max(hi, t); }
        shift = centre > 2 ? 2 : centre < -2 ? -2 : 0;   // a whole symbol, so that the paths keep their numbers
        st.spreadMs = std::max(0, hi - lo) / 1.2;
        st.cfoHz = cfo * 2400 / (2 * kPi);
        st.snrDb = 10 * std::log10(std::max((avg - sigma2) / std::max(sigma2, 1e-12f), 1e-3f) * 1200.0 / 3000.0);
    }
    int shift = 0;

    void confirm() {
        if (confirmed || probeFrames < 5) return;
        const double p = probeSum / probeFrames, a = halfSum[0] / probeFrames, b = halfSum[1] / probeFrames;
        // noise gives 0.063 and 0.025
        if (p > 0.17 && a > 0.08 && b > 0.08) {
            confirmed = true;
            st.state = locked >= 0 ? 2 : 1;
            char m[200];
            std::snprintf(m, sizeof m, "frames of 213.3 ms at 1200 symbols a second; the 80 sync symbols and the 48 known symbols between the data fit in %d frames", probeFrames);
            st.why = m;
            st.mode = locked >= 0 ? kRate[hyps[(size_t)locked].idx].name : "the rate is not known yet";
            event("STANAG 4529: frame found");
            if (locked >= 0) event(std::string("STANAG 4529: ") + st.mode);
            for (auto v : waiting) emit(v);
            waiting.clear();
        } else if (probeFrames >= 14) { cursor = pos + 2 * kFrame; restart(); }
    }

    void lock(size_t i) {
        if (locked >= 0) return;
        locked = (int)i;
        if (confirmed) { st.mode = kRate[hyps[i].idx].name; st.state = 2; event("STANAG 4529: " + st.mode); }
        for (auto b : hyps[i].early) emit(b);
        hyps[i].early.clear();
    }
    void feed(const std::vector<float>* ll) {
        for (size_t i = 0; i < hyps.size(); i++) {
            if (locked >= 0 && (int)i != locked) continue;
            const Prof4285& p = kP4285[hyps[i].idx];
            if (p.coded) decode(i, ll[p.phyBits]);
            else for (float v : ll[p.phyBits]) { if ((int)i == locked) emit(v < 0); }
        }
        choose();
    }
    void decode(size_t i, const std::vector<float>& ll) {
        Hyp& h = hyps[i];
        const Prof4285& p = kP4285[h.idx];
        for (size_t at = 0; at < ll.size();) {
            float in[32], out[32];
            for (int r = 0; r < 32; r++) in[r] = p.phyBits == 3 && r % 4 == 3 ? 0.f : std::clamp(ll[at++], -30.f, 30.f);
            h.d.cycle(in, out);
            for (int n = 0; n < 32; n++) h.rep.push_back(out[(n * 9) % 32]);
            size_t u = 0;
            for (; u + (size_t)(2 * p.rep) <= h.rep.size(); u += (size_t)(2 * p.rep)) {
                float a = 0, b = 0;
                for (int r = 0; r < p.rep; r++) { a += h.rep[u + (size_t)(2 * r)]; b += h.rep[u + (size_t)(2 * r) + 1]; }
                h.v.push(a, b);
                h.pend.push_back({a, b});
            }
            h.rep.erase(h.rep.begin(), h.rep.begin() + (std::ptrdiff_t)u);
        }
        std::vector<uint8_t> o;
        h.v.take(o);
        for (uint8_t b : o) {
            const auto [a, c] = h.pend[h.pendAt++];
            h.enc = (h.enc >> 1) | ((uint32_t)b << 6);
            if (h.skip > 0) h.skip--;
            else {
                h.pairs++;
                h.all += std::fabs(a) + std::fabs(c);
                h.zero += std::max(a, 0.f) + std::max(c, 0.f);
                h.agree += (bits::parity32(h.enc & 0b1011011u) ? std::max(-a, 0.f) : std::max(a, 0.f)) + (bits::parity32(h.enc & 0b1111001u) ? std::max(-c, 0.f) : std::max(c, 0.f));
                if (h.pairs % 1500 == 0) { h.all *= 0.5; h.agree *= 0.5; h.zero *= 0.5; }
            }
            h.reg = (h.reg << 1) | b;
            if (h.reg == kSOM) { h.early.clear(); lock(i); event("STANAG 4529: start of message"); continue; }
            if ((int)i == locked) {
                if (h.reg == kEOM) { event("STANAG 4529: end of message"); continue; }
                emit(b);
            } else if (h.skip == 0 && h.early.size() < 4000) h.early.push_back(b);
        }
        if (h.pendAt > 512) { h.pend.erase(h.pend.begin(), h.pend.begin() + (std::ptrdiff_t)h.pendAt); h.pendAt = 0; }
        if ((int)i == locked && h.all > 0) st.codeFit = h.agree / h.all;
    }
    // Without a start of message (tuned in late): the rate whose code fits, with a clear lead over all others that have been running as long
    void choose() {
        if (locked >= 0 || hyps.size() < 2) return;
        double best = 0, second = 0;
        size_t bi = 0;
        for (size_t i = 0; i < hyps.size(); i++) {
            if (!kP4285[hyps[i].idx].coded || hyps[i].pairs < 250) continue;
            const double g = hyps[i].agree / hyps[i].all, z = hyps[i].zero / hyps[i].all;
            // while an interleaver fills up most symbols are zeros, and zeros fit every rate
            if (1 - std::max(z, 1 - z) < 0.3) continue;
            if (g > best) { second = best; best = g; bi = i; } else second = std::max(second, g);
        }
        if (best > fitMin && second > 0 && 1 - second > 2.5 * (1 - best)) lock(bi);
    }
    static constexpr double fitMin = 0.965;

    void push(const cf32* in, size_t n) {
        const auto& h = pulse();
        const size_t len = h.size(), half = len / 2;
        const size_t at = raw.size();
        raw.resize(at + n);
        for (size_t i = 0; i < n; i++) { raw[at + i] = C{in[i].real(), in[i].imag()} * mix[mixPos]; if (++mixPos == mix.size()) mixPos = 0; }
        size_t p = 0;
        for (; p + len <= raw.size(); p += kDec) {
            const C* a = &raw[p]; const C* b = &raw[p + len - 1];
            alignas(16) float r[4] = {}, q[4] = {};
            for (size_t i = 0; i < half; i += 4, b -= 4) for (size_t k = 0; k < 4; k++) { r[k] += h[i + k] * (a[i + k].r + b[-(std::ptrdiff_t)k].r); q[k] += h[i + k] * (a[i + k].i + b[-(std::ptrdiff_t)k].i); }
            x.push_back({r[0] + r[1] + r[2] + r[3] + h[half] * a[half].r, q[0] + q[1] + q[2] + q[3] + h[half] * a[half].i});
        }
        raw.erase(raw.begin(), raw.begin() + (std::ptrdiff_t)p);
        for (;;) {
            if (!tracking) {
                bool hit = false;
                while (cursor + 162 < x.size() && !(hit = look())) {}
                if (!hit) break;
                start();
            }
            if (pos + 2 * (kSpan + kReach) + 2 > x.size()) break;
            shift = 0;
            frame();
            if (tracking) {
                pos = (size_t)((int64_t)pos + 2 * kFrame + shift);
                if (shift) { centre -= shift; const int s = shift / 2; float q[kTaps] = {}; for (int t = 0; t < kTaps; t++) if (t + s >= 0 && t + s < kTaps) q[t] = prof[t + s]; std::copy(q, q + kTaps, prof); }
            }
        }
        const size_t from = tracking ? pos : cursor, keep = (size_t)(kLook + 1) * 2 * kFrame;
        if (from > 8 * keep) {
            const size_t drop = from - keep;
            x.erase(x.begin(), x.begin() + (std::ptrdiff_t)drop);
            pos -= std::min(pos, drop); cursor -= std::min(cursor, drop); bestPos -= std::min(bestPos, drop);
        }
        st.content = layers.kindName();
    }
};

Stanag4529Rx::Stanag4529Rx(double carrierHz) : p_(new Impl) { setCarrier(carrierHz); }
Stanag4529Rx::~Stanag4529Rx() = default;
void Stanag4529Rx::setCarrier(double hz) { p_->carrier = std::clamp(hz, 800.0, 2400.0); p_->clear(); }
void Stanag4529Rx::forceProfile(int p) { p_->force = p; p_->clear(); }
void Stanag4529Rx::reset() { p_->clear(); }
void Stanag4529Rx::push(const cf32* x, size_t n) { p_->push(x, n); }
void Stanag4529Rx::setBitSink(std::function<void(uint8_t)> cb) { p_->bitSink = std::move(cb); }
void Stanag4529Rx::setEventSink(std::function<void(const std::string&)> cb) { p_->evSink = std::move(cb); }
void Stanag4529Rx::setTextSink(std::function<void(const std::string&)> cb) { p_->layers.onText = std::move(cb); }
void Stanag4529Rx::setD5066Sink(std::function<void(const D5066&)> cb) { p_->layers.on5066 = std::move(cb); }
S4529Status Stanag4529Rx::status() const { return p_->st; }

// ---- Generator ----
std::vector<cf32> genStanag4529(const S4529GenCfg& c, const std::vector<uint8_t>& dataBits) {
    SerialGenCfg g;
    g.std = SerialStd::Stanag4285;
    g.bps = 2 * c.bps; g.longIntl = c.longIntl; g.coded = c.coded;       // the same symbols, sent at half the speed
    const std::vector<int> syms = serialSymbols(g, dataBits);
    if (syms.empty()) return {};
    const auto& h = pulse();
    const size_t lead = (size_t)(c.leadSec * kBaseRate);
    std::vector<C> bb(lead + syms.size() * kSps + h.size() + (size_t)(c.tailSec * kBaseRate));
    for (size_t k = 0; k < syms.size(); k++) { const C s = point(syms[k]); C* o = &bb[lead + k * kSps]; for (size_t i = 0; i < h.size(); i++) o[i] = o[i] + s * h[i]; }
    std::vector<cf32> out(bb.size());
    for (size_t i = 0; i < bb.size(); i++) { const C v = bb[i] * unit(std::fmod(2 * kPi * c.carrierHz * (double)i / kBaseRate, 2 * kPi)); out[i] = cf32(v.r, v.i); }
    return out;
}

std::vector<uint8_t> ita2Bits(const std::string& text, int stopBits) {
    std::vector<uint8_t> o;
    const auto put = [&](int v) { o.push_back(0); for (int i = 0; i < 5; i++) o.push_back((uint8_t)((v >> i) & 1)); for (int i = 0; i < stopBits; i++) o.push_back(1); };
    bool figs = false;
    put(31);
    for (char ch : text) for (int pass = 0; pass < 2; pass++) {
        const char* t = (pass == 0) == figs ? kFigs : kLtrs;
        const char* f = ch ? (const char*)std::memchr(t, ch, 32) : nullptr;
        if (!f) continue;
        if (pass) { figs = !figs; put(figs ? 27 : 31); }
        put((int)(f - t));
        break;
    }
    return o;
}

}  // namespace dect2::hfu
