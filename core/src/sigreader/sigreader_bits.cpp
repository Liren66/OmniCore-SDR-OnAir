// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader, the bits (see sigreader_bits.h).
#include "dect2/sigreader/sigreader_bits.h"
#include "dect2/common/crc.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/hfdig/hfdig_sitor.h"
#include "dect2/marine/marine_navtex.h"
#include <algorithm>
#include <array>
#include <cmath>

namespace dect2::sigreader {
namespace {

enum : int { kNone = 0, kLtr = -1, kFig = -2, kRus = -3 };   // besides characters (Unicode)

// MTK-2 (GOST 15607): the Russian letter on the key of each Latin one, A to Z, and the signs that differ from ITA2 in the figures case
constexpr char32_t kRussian[27] = U"АБЦДЕФГХИЙКЛМНОПЯРСТУЖВЬЫЗ";
int mtkFigure(char latin, int ita2) {
    switch (latin) {
    case 'F': return U'Э'; case 'G': return U'Ш'; case 'H': return U'Щ'; case 'J': return U'Ю';
    case 'V': return '='; case 'Z': return '+'; case 'D': return kNone;
    default: return ita2;
    }
}
// ITA3 (CCITT No. 3, three marks in seven), A to Z; the three words left over (repetition request, alpha, beta) carry no character
constexpr uint8_t kIta3[26] = {0x2C, 0x4C, 0x19, 0x1C, 0x0E, 0x64, 0x43, 0x25, 0x07, 0x62, 0x68, 0x23, 0x45,
                               0x15, 0x31, 0x29, 0x58, 0x13, 0x2A, 0x51, 0x26, 0x49, 0x52, 0x34, 0x54, 0x46};
constexpr uint8_t kIta3Cr = 0x61, kIta3Lf = 0x0D, kIta3Ltr = 0x38, kIta3Fig = 0x32, kIta3Space = 0x0B;

int ita2Meaning(int code, bool figs) {   // ITU-T F.1
    if (code == 31) return kLtr;
    if (code == 27) return kFig;
    return (unsigned char)sitorIta2Char((uint8_t)code, figs);
}
int ita2Code(int c, bool figs) {
    for (int i = 0; i < 32; i++) if (i != 27 && i != 31 && ita2Meaning(i, figs) == c && c) return i;
    return -1;
}

// what a word means in case st: 0 letters, 1 figures, 2 Russian
int meaning(Alphabet a, int w, int st) {
    switch (a) {
    case Alphabet::Ita2: return ita2Meaning(w, st == 1);
    case Alphabet::Mtk2: {
        if (w == 0) return kRus;
        const int l = ita2Meaning(w, false), f = ita2Meaning(w, true);
        const bool letter = l >= 'A' && l <= 'Z';
        if (st == 1) return letter ? mtkFigure((char)l, f) : l;
        return st == 2 && letter ? (int)kRussian[l - 'A'] : l;
    }
    case Alphabet::Ita3: {
        if (w == kIta3Ltr) return kLtr;
        if (w == kIta3Fig) return kFig;
        if (w == kIta3Cr) return '\r';
        if (w == kIta3Lf) return '\n';
        if (w == kIta3Space) return ' ';
        for (int i = 0; i < 26; i++) if (kIta3[i] == w) return st == 1 ? ita2Meaning(ita2Code('A' + i, false), true) : 'A' + i;
        return kNone;
    }
    case Alphabet::Ccir476: {
        const int c = sitorFecBDecode((uint8_t)w);
        return c < 0 ? kNone : ita2Meaning(c, st == 1);
    }
    default: return w == '\r' || w == '\n' || (w >= 32 && w < 127) ? w : kNone;
    }
}

constexpr double kEnglish[26] = {8.2, 1.5, 2.8, 4.3, 12.7, 2.2, 2.0, 6.1, 7.0, .15, .77, 4.0, 2.4, 6.7, 7.5, 1.9, .1, 6.0, 6.3, 9.1, 2.8, 1.0, 2.4, .15, 2.0, .07};
// the same places as kRussian
constexpr double kRussianShare[26] = {8.0, 1.6, .5, 3.0, 8.5, .3, 1.7, 1.0, 7.4, 1.2, 3.5, 4.4, 3.2, 6.7, 11.0, 2.8, 2.0, 4.7, 5.5, 6.3, 2.6, .9, 4.5, 1.7, 1.9, 1.7};
constexpr int kKinds = 3;   // ordinary writing, capitals, figures
double share(int c, int kind) {
    static constexpr double low[kKinds] = {.62, .10, .05}, cap[kKinds] = {.10, .62, .20}, dig[kKinds] = {.06, .06, .50}, sign[kKinds] = {.05, .05, .17};
    if (c < 0) return .02;
    if (c == ' ') return kind == 2 ? .08 : .15;
    if (c == '\r' || c == '\n') return .012;
    if (c >= 'a' && c <= 'z') return low[kind] * kEnglish[c - 'a'] / 100;
    if (c >= 'A' && c <= 'Z') return cap[kind] * kEnglish[c - 'A'] / 100;
    if (c >= '0' && c <= '9') return dig[kind] / 10;
    for (int i = 0; i < 26; i++) if (kRussian[i] == (char32_t)c) return cap[1] * kRussianShare[i] / 100;
    if (c > 127) return .003;
    return std::string(".,-:/()'?=+").find((char)c) != std::string::npos ? sign[kind] / 11 : c ? .0004 : 0;
}

struct Table { int bits = 0; int mean[3][256]; float gain[3][kKinds][256]; };
const Table& table(Alphabet a) {
    static const std::array<Table, 6> t = [] {
        std::array<Table, 6> r;
        for (int i = 0; i < 6; i++) {
            Table& q = r[(size_t)i];
            q.bits = wordBits((Alphabet)i);
            const int n = 1 << q.bits;
            for (int st = 0; st < 3; st++) for (int k = 0; k < kKinds; k++) {
                double sum = 0;
                for (int w = 0; w < n; w++) sum += share(q.mean[st][w] = meaning((Alphabet)i, w, st), k);
                for (int w = 0; w < n; w++) q.gain[st][k][w] = (float)std::log2(.96 * share(q.mean[st][w], k) / sum * n + .04);
            }
        }
        return r;
    }();
    return t[(size_t)a];
}
const float kHit = (float)std::log2(.97 * 2), kMiss = (float)std::log2(.03 * 2);   // a start, stop or parity bit that is as it should be, or not

void utf8(std::string& s, int c) {
    if (c < 128) { s += (char)c; return; }
    s += (char)(0xC0 | (c >> 6)); s += (char)(0x80 | (c & 63));
}

// A text that goes round (an idle pattern, one message again and again) is only news once: the share of its score that one turn holds.
float newShare(const std::string& s) {
    std::vector<uint32_t> c;
    for (unsigned char ch : s) if ((ch & 0xC0) == 0x80) c.back() = c.back() << 6 | (ch & 63u); else c.push_back(ch);
    const size_t n = c.size();
    for (size_t p = 1; p <= n / 2 && p <= 256; p++) {
        size_t same = 0;
        for (size_t i = p; i < n; i++) same += c[i] == c[i - p];
        if (same * 8 >= (n - p) * 5) return (float)p / (float)n;
    }
    return 1;
}

struct Track {
    TextFound head;
    bool rigid = false;                // start and stop bits one after another with no pause: the frame never moves
    const Table* t = nullptr;
    int bits = 0, st = 0, home = 0;   // the case, and the one a text starts in
    uint64_t pos = 0;
    float s[kKinds] = {}, peak = 0;
    uint64_t first = 0, peakEnd = 0;
    size_t peakLen = 0;
    std::string text;
    uint32_t last4 = 0;
    static constexpr uint32_t kPast = 2048;
    std::vector<std::pair<uint32_t, uint32_t>> seen;   // four words, and the count when they were there
    std::vector<uint8_t> past;
    uint32_t count = 0, lag = 0;                       // lag: the words repeat those so many words ago
    float misses = 0;

    int span() const { return head.twice ? 42 : bits + (head.parity != Parity::None) + 2 * head.startStop; }
    int word(const uint8_t* b) const {
        int w = 0;
        for (int i = 0; i < bits; i++) w |= (b[i] ^ (int)head.inverted) << (head.lsbFirst ? i : bits - 1 - i);
        return w;
    }
    // Do the words follow ones seen before? Decided before the next word is looked at; a wrong bit now and then does not end it.
    bool repeats() {
        const uint32_t h = last4 * 2654435761u;
        auto& e = seen[h >> 21];
        if (!lag && e.first == last4 && count > 4 && count - e.second < kPast) { lag = count - e.second; misses = 2; }
        e = {last4, count};
        return lag > 0;
    }
    void endText() { for (float& v : s) v = 0; peak = 0; text.clear(); peakLen = 0; }
    // reads what is there; true: a text ended and is in done
    template <class F> void run(const Bits& b, uint64_t base, F&& done) {
        const uint64_t end = base + b.size();
        const int need = span();
        while (pos + (uint64_t)need <= end) {
            const uint8_t* q = b.data() + (pos - base);
            float extra = 0;
            uint64_t next = pos + (uint64_t)need;
            if (head.startStop && rigid) {
                extra += (q[0] ^ (int)head.inverted ? kMiss : kHit) + (q[need - 1] ^ (int)head.inverted ? kHit : kMiss);
                q++;
            } else if (head.startStop) {
                auto one = [&](int i) { return bool(q[i] ^ (int)head.inverted); };
                const bool inText = *std::max_element(s, s + kKinds) > 15;   // then one wrong start or stop bit does not move the frame
                if (one(0)) {   // resting, or no start bit yet
                    if (!inText) { pos++; continue; }
                    if (pos + (uint64_t)(5 * (need + 1)) > end) break;
                    // one wrong bit in a run of characters, or a pause of o bits: which of the two fits the next four characters better
                    auto fits = [&](int o, int step) { int n = 0; for (int i = 0; i < 4; i++) n += !one(o + i * step) + one(o + i * step + need - 1); return n; };
                    const int here = fits(0, need);
                    int other = 0;
                    for (int o = 1; o < need; o++) other = std::max({other, fits(o, need), fits(o, need + 1)});
                    if (here < 6 || here < other) { pos++; continue; }
                } else {
                    extra += one(need - 1) ? kHit : kMiss;
                    if (!one(need - 1) && !inText) next--;
                }
                q++;
            }
            int w = word(q);
            if (head.parity != Parity::None) {
                int x = q[bits] ^ (int)head.inverted;
                for (int v = w; v; v >>= 1) x ^= v & 1;
                extra += x == (head.parity == Parity::Odd) ? kHit : kMiss;
            }
            if (head.twice) {
                const int w2 = word(q + 35);
                // bits that go round every 5 or 7 are the same 35 later anyway: a copy then says nothing
                bool round = false;
                for (int per : {5, 7}) { int off = 0; for (int i = per; i < 35; i++) off += q[i] != q[i - per]; round |= off <= 2; }
                if (round) extra -= 8;
                else if (t->mean[0][w] == kNone) w = w2;
                else extra += w == w2 ? (float)std::log2(.9 * 128) : (float)std::log2(.1);
                next = pos + 14;
            }
            step(w, extra, next);
            pos = next;
            if (peak > 0 && (*std::max_element(s, s + kKinds) <= peak - 30 || *std::max_element(s, s + kKinds) <= 0)) { report(done); endText(); }
        }
    }
    void step(int w, float extra, uint64_t next) {
        const int c = t->mean[st][w];
        const bool known = repeats();
        if (lag) { misses = w == past[(count - lag) % kPast] ? std::max(0.f, misses - .5f) : misses + 1; if (misses >= 3) lag = 0; }
        past[count++ % kPast] = (uint8_t)w;
        last4 = last4 << 8 | (uint32_t)w;
        bool any = false;
        for (int k = 0; k < kKinds; k++) {
            if (!known) s[k] = std::max(0.f, s[k] + t->gain[st][k][w] + extra);
            any |= s[k] > 0;
        }
        if (!any) { text.clear(); peak = 0; peakLen = 0; }
        else if (text.empty()) first = pos;
        if (c < 0) st = c == kLtr ? 0 : c == kFig ? 1 : 2;
        else if (any) utf8(text, c == kNone ? '_' : c);
        const float m = *std::max_element(s, s + kKinds);
        if (any && m >= peak) { peak = m; peakLen = text.size(); peakEnd = next; }
        // what came before a text, or one wrong word in it, must not leave it in the wrong case
        if (!any || m < peak - 6) st = home;
    }
    template <class F> void report(F&& done) const {
        if (peak < kMinTextScore) return;
        TextFound f = found();
        f.score *= newShare(f.text);
        if (f.score >= kMinTextScore) done(std::move(f));
    }
    TextFound found() const {
        TextFound f = head;
        f.firstBit = first; f.endBit = peakEnd; f.score = peak; f.text = text.substr(0, peakLen);
        return f;
    }
};

struct Hdlc {
    bool nrzi = false, inverted = false;
    int prev = 0, ones = 0, flagsInRow = 0;
    uint32_t sr = 0;
    bool open = false;
    uint64_t start = 0;
    Bits fr;
    std::vector<HdlcFrame> lone;   // one good checksum alone can be chance: held until there is a second one
    void bit(int raw, uint64_t at, std::vector<HdlcFrame>& out) {
        int b = raw ^ (int)inverted;
        if (nrzi) { b = raw == prev; prev = raw; }
        sr = (sr << 1 | (uint32_t)b) & 0xFF;
        if (sr == 0x7E) {
            const bool again = open && fr.size() == 7;
            flagsInRow = again ? flagsInRow + 1 : 0;
            if (open && fr.size() >= 7 + 48 && fr.size() % 8 == 7) finish(out);
            fr.clear(); open = true; ones = 0; start = at + 1;
            return;
        }
        if (!open) return;
        if (ones >= 5 && !b) { ones = 0; return; }
        ones = b ? ones + 1 : 0;
        if (ones > 6 || fr.size() > 40000) { open = false; return; }
        fr.push_back((uint8_t)b);
    }
    void finish(std::vector<HdlcFrame>& out) {   // fr ends with the first seven bits of the flag
        HdlcFrame f;
        f.nrzi = nrzi; f.inverted = inverted; f.firstBit = start;
        for (size_t i = 0; i + 8 <= fr.size(); i += 8) {
            int v = 0;
            for (int k = 0; k < 8; k++) v |= fr[i + (size_t)k] << k;
            f.data.push_back((uint8_t)v);
        }
        const size_t n = f.data.size();
        const uint8_t* d = f.data.data();
        const bool c16 = crc::crc16X25(d, n - 2) == (d[n - 2] | d[n - 1] << 8);
        const bool c32 = n >= 8 && crc::crc32(d, n - 4) == ((uint32_t)d[n - 4] | (uint32_t)d[n - 3] << 8 | (uint32_t)d[n - 2] << 16 | (uint32_t)d[n - 1] << 24);
        if (!c16 && !c32) return;
        f.checkBits = c32 ? 32 : 16;
        f.data.resize(n - (c32 ? 4 : 2));
        lone.push_back(std::move(f));
        if (c32 || lone.size() > 1 || sure) { sure = true; for (auto& l : lone) out.push_back(std::move(l)); lone.clear(); }
    }
    bool sure = false;
};

} // namespace

int wordBits(Alphabet a) { return a == Alphabet::Ita2 || a == Alphabet::Mtk2 ? 5 : a == Alphabet::Ascii8 ? 8 : 7; }
const char* alphabetName(Alphabet a) {
    static const char* const n[] = {"ITA2", "MTK-2", "ITA3", "CCIR 476", "ASCII, 7 bits", "ASCII, 8 bits"};
    return n[(int)a];
}
std::string TextFound::how() const {
    std::string s = alphabetName(alphabet);
    if (parity != Parity::None) s += parity == Parity::Even ? ", even parity" : ", odd parity";
    if (startStop) s += ", start and stop bits";
    if (twice) s += ", each character sent twice";
    if (inverted) s += ", inverted";
    return s + (lsbFirst ? ", lowest bit first" : ", highest bit first");
}

struct BitReader::Impl {
    std::vector<Track> tracks;
    std::vector<Hdlc> hdlc;
    std::vector<TextFound> done;
    std::vector<HdlcFrame> frames;
    Bits buf;
    uint64_t base = 0;
    void add(Alphabet a, bool startStop, Parity par, bool twice) {
        for (int v = 0; v < 4; v++) {
            Track t;
            t.head.alphabet = a; t.head.startStop = startStop; t.head.parity = par; t.head.twice = twice;
            t.head.inverted = v & 1; t.head.lsbFirst = !(v & 2);
            t.t = &table(a); t.bits = t.t->bits;
            t.st = t.home = a == Alphabet::Mtk2 ? 2 : 0;
            t.seen.assign(2048, {}); t.past.assign(Track::kPast, 0);
            const int places = twice ? 14 : t.span();
            for (int k = 0; k < places; k++) {
                t.pos = (uint64_t)k;
                tracks.push_back(t);
                if (t.head.startStop) { tracks.push_back(t); tracks.back().rigid = true; }
            }
        }
    }
    void reset() {
        tracks.clear(); hdlc.assign(3, {}); done.clear(); frames.clear(); buf.clear(); base = 0;
        hdlc[1].inverted = true; hdlc[2].nrzi = true;
        for (bool ss : {true, false}) {
            for (Alphabet a : {Alphabet::Ita2, Alphabet::Mtk2, Alphabet::Ascii7, Alphabet::Ascii8}) add(a, ss, Parity::None, false);
            add(Alphabet::Ascii7, ss, Parity::Even, false); add(Alphabet::Ascii7, ss, Parity::Odd, false);
        }
        add(Alphabet::Ita3, false, Parity::None, false);
        add(Alphabet::Ccir476, false, Parity::None, false); add(Alphabet::Ccir476, false, Parity::None, true);
    }
};
BitReader::BitReader() : p_(std::make_unique<Impl>()) { p_->reset(); }
BitReader::~BitReader() = default;
void BitReader::reset() { p_->reset(); }
uint64_t BitReader::bitsSeen() const { return p_->base + p_->buf.size(); }
const std::vector<HdlcFrame>& BitReader::frames() const { return p_->frames; }

// best first; a reading of bits that a better one already covers goes. MTK-2 and ITA2 share the Latin letters: ITA2 unless MTK-2 is clearly better
static std::vector<TextFound> sorted(std::vector<TextFound> v) {
    auto rank = [](const TextFound& f) { return f.score - (f.alphabet == Alphabet::Mtk2 ? 12 : 0); };
    std::stable_sort(v.begin(), v.end(), [&](const TextFound& a, const TextFound& b) { return rank(a) > rank(b); });
    std::vector<TextFound> r;
    for (auto& f : v) {
        bool taken = false;
        for (const auto& g : r) {
            const uint64_t lo = std::max(f.firstBit, g.firstBit), hi = std::min(f.endBit, g.endBit);
            taken |= hi > lo && 2 * (hi - lo) > std::min(f.endBit - f.firstBit, g.endBit - g.firstBit);
        }
        if (!taken) r.push_back(std::move(f));
        if (r.size() >= 200) break;
    }
    return r;
}

void BitReader::push(const uint8_t* bits, size_t n) {
    Impl& m = *p_;
    for (size_t o = 0; o < n; o += 4096) {
        const size_t k = std::min<size_t>(4096, n - o);
        for (size_t i = 0; i < k; i++) for (auto& h : m.hdlc) h.bit(bits[o + i] & 1, m.base + m.buf.size() + i, m.frames);
        for (size_t i = 0; i < k; i++) m.buf.push_back(bits[o + i] & 1);
        uint64_t keep = m.base + m.buf.size();
        for (auto& t : m.tracks) { t.run(m.buf, m.base, [&](TextFound f) { m.done.push_back(std::move(f)); }); keep = std::min(keep, t.pos); }
        m.buf.erase(m.buf.begin(), m.buf.begin() + (std::ptrdiff_t)(keep - m.base));
        m.base = keep;
        if (m.done.size() > 400) m.done = sorted(std::move(m.done));
        if (m.frames.size() > 200) m.frames.erase(m.frames.begin(), m.frames.end() - 200);
    }
}
std::vector<TextFound> BitReader::texts() const {
    std::vector<TextFound> v = p_->done;
    for (const auto& t : p_->tracks) t.report([&](TextFound f) { v.push_back(std::move(f)); });
    return sorted(std::move(v));
}

std::vector<uint32_t> encodeWords(const std::string& s, Alphabet a) {
    std::vector<uint32_t> r;
    const Table& t = table(a);
    const bool cases = a != Alphabet::Ascii7 && a != Alphabet::Ascii8;
    int st = a == Alphabet::Mtk2 ? 2 : 0;
    auto shift = [&](int q) { for (int w = 0; cases && w < 1 << t.bits; w++) if (t.mean[st][w] == -1 - q) { r.push_back((uint32_t)w); break; } };
    shift(st);   // as a teleprinter begins
    for (size_t i = 0; i < s.size(); i++) {
        int c = (unsigned char)s[i];
        if (c >= 0xC0 && i + 1 < s.size()) c = (c & 31) << 6 | ((unsigned char)s[++i] & 63);
        for (int k = 0; k < 3; k++) {
            const int q = (st + k) % 3;
            if (q == 2 && a != Alphabet::Mtk2) continue;
            const int* e = std::find(t.mean[q], t.mean[q] + (1 << t.bits), c);
            if (e == t.mean[q] + (1 << t.bits)) continue;
            if (k) shift(q);
            st = q;
            r.push_back((uint32_t)(e - t.mean[q]));
            break;
        }
    }
    return r;
}

Repeat findRepeat(const Bits& b, int minLen, int maxLen) {
    Repeat r;
    const int n = (int)std::min<size_t>(b.size(), 1 << 17);
    maxLen = std::min(maxLen, n / 2);
    if (n < 64 || maxLen < minLen) return r;
    const uint8_t* d = b.data() + (b.size() - (size_t)n);
    int size = 64;
    while (size < n + maxLen + 1) size *= 2;
    double mean = 0;
    for (int i = 0; i < n; i++) mean += d[i];
    mean = 2 * mean / n - 1;
    const double var = 1 - mean * mean;
    if (var < .05) return r;
    std::vector<cf32> x((size_t)size);
    for (int i = 0; i < n; i++) x[(size_t)i] = cf32((float)(2 * d[i] - 1 - mean), 0);
    Fft f(size);
    f.forward(x.data());
    for (auto& v : x) v = cf32(std::norm(v), 0);
    f.forward(x.data());   // of an even function: the inverse but for the scale
    std::vector<double> z((size_t)maxLen + 1);
    const double scale = (double)n * var / x[0].real();
    int best = 0;
    for (int l = minLen; l <= maxLen; l++) {
        z[(size_t)l] = x[(size_t)l].real() * scale / (var * std::sqrt((double)(n - l)));
        if (!best || z[(size_t)l] / std::sqrt(n - l) > z[(size_t)best] / std::sqrt(n - best)) best = l;
    }
    auto corr = [&](int l) { return z[(size_t)l] / std::sqrt((double)(n - l)); };
    if (z[(size_t)best] < 6) return r;
    // the shortest length that repeats as well as the best one, not merely one near it (a run of equal bits also agrees with its neighbours)
    int len = best;
    for (int l = minLen; l < best; l++) {
        const int m = (best + l / 2) / l;
        if (std::abs(best - m * l) > 0) continue;
        if (z[(size_t)l] >= 6 && corr(l) > corr(best) - std::max(4 / std::sqrt((double)(n - best)), .1 * corr(best))) { len = l; break; }
    }
    r.length = len; r.sigma = z[(size_t)len];
    int same = 0;
    for (int i = len; i < n; i++) same += d[i] == d[i - len];
    r.agree = (double)same / (n - len);
    const int rows = n / len;
    for (int c = 0; c < len && rows >= 8; c++) {
        int one = 0;
        for (int k = 0; k < rows; k++) one += d[c + k * len];
        r.fixedBits += std::min(one, rows - one) * 10 <= rows;
    }
    return r;
}

} // namespace dect2::sigreader
