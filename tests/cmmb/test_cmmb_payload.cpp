// CMMB: the payload cut into multiplex frames or transport stream packets, and the byte interleaver block with its Reed-Solomon codewords.
// Both are compared with the plain code they replaced, which is written out here.
#include "dect2/cmmb/cmmb_defs.h"
#include "dect2/cmmb/cmmb_fec.h"
#include "dect2/cmmb/cmmb_mfs.h"
#include "dect2/cmmb/cmmb_payload.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace dect2::cmmb;

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; printf("FAIL line %d: %s  ", __LINE__, #c); printf(__VA_ARGS__); printf("\n"); } } while (0)

namespace {

using Bytes = std::vector<uint8_t>;
using Out = std::vector<std::pair<char, Bytes>>;   // 'f' a multiplex frame, 't' a transport stream packet

// The old assembly: after every frame or packet everything that is held is searched again and moved down.
struct Reference {
    Bytes buf;
    bool tsOnly = false;
    void feed(const uint8_t* d, size_t bytes, Out& out) {
        buf.insert(buf.end(), d, d + bytes);
        while (!buf.empty()) {
            const size_t none = (size_t)-1;
            size_t mfsAt = none, tsAt = none;
            int head = 0, payload = 0;
            if (!tsOnly)
                for (size_t p = 0; p + 9 < buf.size(); p++) {
                    if (buf[p] || buf[p + 1] || buf[p + 2] || buf[p + 3] != 1) continue;
                    if (!mfsHeaderOk(buf.data() + p, buf.size() - p, nullptr, &head, &payload)) continue;
                    mfsAt = p;
                    break;
                }
            if (mfsAt == none) {
                if (buf.size() < 376) {
                    if (buf.size() >= 188 && buf[0] == 0x47) tsAt = 0;
                } else {
                    for (size_t p = 0; p + 188 < buf.size(); p++)
                        if (buf[p] == 0x47 && buf[p + 188] == 0x47) { tsAt = p; break; }
                }
            }
            if (mfsAt != none) {
                const size_t len = (size_t)head + (size_t)payload;
                if (mfsAt + len > buf.size()) { buf.erase(buf.begin(), buf.begin() + (std::ptrdiff_t)mfsAt); break; }
                out.emplace_back('f', Bytes(buf.begin() + (std::ptrdiff_t)mfsAt, buf.begin() + (std::ptrdiff_t)(mfsAt + len)));
                buf.erase(buf.begin(), buf.begin() + (std::ptrdiff_t)(mfsAt + len));
                continue;
            }
            if (tsAt != none) {
                out.emplace_back('t', Bytes(buf.begin() + (std::ptrdiff_t)tsAt, buf.begin() + (std::ptrdiff_t)(tsAt + 188)));
                buf.erase(buf.begin(), buf.begin() + (std::ptrdiff_t)(tsAt + 188));
                continue;
            }
            if (buf.size() > 512) buf.erase(buf.begin(), buf.end() - 256);
            break;
        }
    }
};

// A multiplex frame header (GY/T 220.2) with `subs` subframes of `each` bytes.
Bytes header(int subs, int each) {
    Bytes h(12 + 3 * (size_t)subs + 4, 0);
    h[3] = 1;
    h[4] = (uint8_t)(12 + 3 * subs);
    h[6] = 5;                                   // the number of the multiplex frame
    h[11] = (uint8_t)subs;
    for (int s = 0; s < subs; s++) for (int k = 0; k < 3; k++) h[12 + 3 * (size_t)s + (size_t)k] = (uint8_t)(each >> (16 - 8 * k));
    const uint32_t crc = mfsCrc32(h.data(), h[4]);
    for (int k = 0; k < 4; k++) h[(size_t)h[4] + (size_t)k] = (uint8_t)(crc >> (24 - 8 * k));
    return h;
}

Bytes randomStream(std::mt19937& g, int* kinds) {
    Bytes s;
    const auto pick = [&](int n) { return (int)(g() % (unsigned)n); };
    const auto noise = [&](int n) {
        const int style = pick(3);              // any byte; many start codes and sync bytes; zeros
        static const uint8_t few[] = {0, 0, 0, 0, 1, 0x47};
        for (int i = 0; i < n; i++) s.push_back(style == 0 ? (uint8_t)g() : style == 1 ? few[pick(6)] : 0);
    };
    const bool frames = pick(4) != 0;            // a quarter of the streams are bare transport streams
    const int parts = 3 + pick(12);
    for (int i = 0; i < parts; i++) {
        const int kind = frames ? pick(7) : 5 + pick(2);
        kinds[kind]++;
        if (kind <= 2) {                         // a good frame
            const int subs = 1 + pick(15), each = pick(200);
            const Bytes h = header(subs, each);
            s.insert(s.end(), h.begin(), h.end());
            noise(subs * each);
        } else if (kind == 3) {                  // a damaged header
            Bytes h = header(1 + pick(15), pick(200));
            h[(size_t)pick((int)h.size())] ^= (uint8_t)(1 + pick(255));
            s.insert(s.end(), h.begin(), h.end());
            noise(pick(300));
        } else if (kind == 4) {                  // a length far past the end, now and then: nothing comes out after it
            const Bytes h = header(1, pick(6) ? 100 : 0xFFFFFF);
            s.insert(s.end(), h.begin(), h.end());
        } else if (kind == 5) {                  // garbage, sometimes a long stretch
            noise(pick(3) ? pick(600) : 3000);
        } else {                                 // transport stream packets
            for (int k = 1 + pick(12); k > 0; k--) { s.push_back(0x47); for (int b = 1; b < 188; b++) s.push_back((uint8_t)g()); }
        }
    }
    return s;
}

void testStreams() {
    std::mt19937 g(2027);
    int kinds[7] = {};
    size_t frames = 0, packets = 0;
    for (int n = 0; n < 1000; n++) {
        const Bytes s = randomStream(g, kinds);
        Reference ref;
        PayloadSplitter split;
        ref.tsOnly = n % 10 == 9;
        split.setTsOnly(ref.tsOnly);
        Out a, b;
        const int size = 1 << (g() % 13);        // the pieces: from single bytes to 4096
        for (size_t at = 0; at < s.size();) {
            const size_t c = std::min<size_t>(1 + g() % (unsigned)size, s.size() - at);
            const size_t before = b.size();
            ref.feed(&s[at], c, a);
            split.feed(&s[at], c, [&](const uint8_t* p, size_t k) { b.emplace_back('f', Bytes(p, p + k)); },
                       [&](const uint8_t* p, size_t k) { b.emplace_back('t', Bytes(p, p + k)); });
            at += c;
            if (a.size() != b.size() || split.held() != ref.buf.size() || !std::equal(b.begin() + (std::ptrdiff_t)before, b.end(), a.begin() + (std::ptrdiff_t)before)) {
                CHECK(false, "stream %d, byte %zu: %zu against %zu, %zu bytes held against %zu", n, at, b.size(), a.size(), split.held(), ref.buf.size());
                break;
            }
        }
        for (const auto& o : a) (o.first == 'f' ? frames : packets)++;
    }
    printf("1000 streams: %zu frames, %zu packets\n", frames, packets);
    for (int k : kinds) CHECK(k > 100, "a part of the streams is missing");
    CHECK(frames > 1000 && packets > 1000, "%zu %zu", frames, packets);
}

// Codewords with 0 to T + 2 errors: the same verdict for every row and the same payload as the de-interleaver with the decoder row by row.
void testBlocks() {
    std::mt19937 g(9);
    for (RsCode code : {RsCode::R240, RsCode::R224, RsCode::R192, RsCode::R176}) {
        const int K = rsInfoBytes(code), t = (240 - K) / 2, mi = 72;
        for (int round = 0; round < 6; round++) {
            Bytes rows((size_t)mi * 240), in(rows.size()), sent((size_t)(mi * K)), got(sent.size());
            int good = 0;
            for (int r = 0; r < mi; r++) {
                uint8_t info[240];
                for (int k = 0; k < K; k++) { info[k] = (uint8_t)g(); sent[(size_t)(k * mi + r)] = info[k]; }
                uint8_t* row = &rows[(size_t)r * 240];
                rsEncode(code, info, row);
                const int errors = round == 0 || t == 0 ? 0 : round < 4 ? (int)(g() % (unsigned)(t + 1)) : (int)(g() % (unsigned)(t + 3));
                const int start = (int)(g() % 240);
                for (int e = 0; e < errors; e++) row[(start + 7 * e) % 240] ^= (uint8_t)(1 + g() % 255);
                uint8_t out[240];
                const bool ok = rsDecode(code, row, out);
                CHECK(ok == (errors <= t), "K %d, %d errors", K, errors);
                if (ok) { CHECK(!std::memcmp(out, info, (size_t)K), "K %d, %d errors", K, errors); good++; }
                else for (int k = 0; k < K; k++) sent[(size_t)(k * mi + r)] = row[k];
            }
            byteInterleave(mi, rows.data(), rows.size(), in.data());
            CHECK(rsDecodeBlock(code, mi, in.data(), got.data()) == good, "K %d round %d", K, round);
            CHECK(got == sent, "K %d round %d", K, round);
        }
    }
}

} // namespace

int main() {
    testStreams();
    testBlocks();
    if (failures) printf("%d failures\n", failures);
    else printf("ok\n");
    return failures ? 1 : 0;
}
