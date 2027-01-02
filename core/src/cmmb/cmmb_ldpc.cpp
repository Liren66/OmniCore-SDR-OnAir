// CMMB (GY/T 220.1-2006) LDPC encoder and decoder: 5.2 with the tables of Annex C (COL_ORDER) and
// Annex D (H).
//
// The codeword is C = (c_0 ... c_9215) and equation (10) of the standard puts the parity bits at
// the codeword positions COL_ORDER(0 .. 9215-K) and the information bits at COL_ORDER(9216-K .. 9215):
//
//     c[COL_ORDER(i)] = p_i              for i <= 9215-K
//     c[COL_ORDER(i)] = s_{i+K-9216}     for 9216-K <= i <= 9215
//
// The columns of H are the codeword positions, so the parity bits are the solution of
//
//     B * p = A * s      over GF(2)
//
// where A is the systematic part of H and B the parity part. B is invertible - the rank is 4608 of
// 4608 for the rate 1/2 code and 2304 of 2304 for the rate 3/4 code - so the encoder solves the
// system once, keeps B^-1 A and turns every codeword into a matrix-vector product.
//
// The bit order: a bit array is packed least significant bit first, so the bit i of an array is the
// bit i%8 of the byte i/8 (the convention of the chain: the lowest bit of the first byte of the
// byte interleaver is the first bit of the LDPC input block, 5.2).
//
// The decoder works on the codeword positions; the soft bits arrive in the transmitted order, so
// the permutation of Annex C is undone on the edges (the channel value of the variable at the
// codeword position j is llr[the transmitted index of j]) and not on the whole vector.
//
// The decoder writes the hard decisions of the 9216 codeword bits in the transmitted order (the
// information bits are the transmitted positions 9216-K .. 9215 of them).
#include "dect2/cmmb/cmmb_ldpc.h"
#include <cstdlib>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <limits>
#include <memory>
#include "dect2/dsp/simd.h"

namespace dect2::cmmb {

namespace {

// ---------------------------------------------------------------------------------------------------
// The bit helpers. A row of a bit matrix is a vector of uint64_t; the bit i of the row is the bit
// i%64 of the word i/64.
inline bool rowBit(const uint64_t* row, int i) { return (row[i >> 6] >> (i & 63)) & 1u; }
inline void rowSet(uint64_t* row, int i) { row[i >> 6] |= 1ull << (i & 63); }
inline bool bitAt(const uint8_t* buf, int i) { return (buf[i >> 3] >> (i & 7)) & 1u; }
inline void bitSet(uint8_t* buf, int i) { buf[i >> 3] |= (uint8_t)(1u << (i & 7)); }

// ---------------------------------------------------------------------------------------------------
// H is quasi-cyclic: 256 blocks of rows, each block the one before it moved by 36 columns.
constexpr int kRowBlocks = 256;
constexpr int kColumnsPerBlock = kLdpcLength / kRowBlocks;

template <int BlockRows, int RowWeight>
std::vector<uint16_t> allCheckRows(const uint16_t (&firstRows)[BlockRows][RowWeight]) {
    std::vector<uint16_t> all;
    all.reserve((size_t)kRowBlocks * BlockRows * RowWeight);
    for (int block = 0; block < kRowBlocks; block++) {
        for (const auto& firstRow : firstRows) {
            for (uint16_t column : firstRow) all.push_back((uint16_t)((column + block * kColumnsPerBlock) % kLdpcLength));
            std::sort(all.end() - RowWeight, all.end());
        }
    }
    return all;
}

} // namespace

const uint16_t* ldpcCheckRow(LdpcRate rate, int row) {
    if (rate == LdpcRate::Half) {
        static const std::vector<uint16_t> half = allCheckRows(kFirstCheckRowsHalf);
        return &half[(size_t)row * 6];
    }
    static const std::vector<uint16_t> threeQuarters = allCheckRows(kFirstCheckRowsThreeQuarters);
    return &threeQuarters[(size_t)row * 12];
}

// ---------------------------------------------------------------------------------------------------
// The shared per-rate data of the encoder (opaque in the header).
struct LdpcCodeData {
    LdpcRate rate = LdpcRate::Half;
    int info = 0;                     // K: the number of information bits
    int nsym = 0;                     // 9216 - K: the number of parity bits
    int rank = 0;                     // the rank of the parity part of H
    int w = 0;                        // the words of a row of the solved matrix
    std::vector<uint64_t> inv;        // B^-1: rows of w words
    std::vector<int> rowInfo;         // the information bits of every row of H
    std::vector<int> rowInfoStart;    // where the list of a row starts (rows + 1 entries)
};

namespace {

// Builds the solved matrix of one rate: the Gauss-Jordan elimination of the parity part of H.
std::shared_ptr<const LdpcCodeData> buildCodeData(LdpcRate rate) {
    auto d = std::make_shared<LdpcCodeData>();
    d->rate = rate;
    d->info = ldpcInfoBits(rate);
    d->nsym = kLdpcLength - d->info;
    const int rows = (rate == LdpcRate::Half) ? 4608 : 2304;
    const int rowLen = (rate == LdpcRate::Half) ? 6 : 12;
    const uint16_t* col = (rate == LdpcRate::Half) ? kColOrderHalf : kColOrderThreeQuarters;

    // the role of every codeword position: the parity index of the positions COL_ORDER(0..9215-K)
    // and the information index of the positions COL_ORDER(9216-K..9215) (equation 10)
    std::vector<int> role(kLdpcLength, -1);
    for (int i = 0; i < d->nsym; i++) role[col[i]] = i;
    for (int i = 0; i < d->info; i++) role[col[d->nsym + i]] = d->nsym + i;

    const int w = (d->nsym + 63) / 64;        // the words of a row of B
    d->w = w;
    std::vector<uint64_t> b((size_t)rows * w, 0);      // the parity part of H
    std::vector<uint64_t> inv((size_t)rows * w, 0);    // the identity, to become B^-1
    d->rowInfoStart.assign((size_t)rows + 1, 0);
    for (int r = 0; r < rows; r++) {
        const uint16_t* checkRow = ldpcCheckRow(rate, r);
        for (int c = 0; c < rowLen; c++) {
            const int v = checkRow[c];
            const int rr = role[v];
            if (rr < 0) throw std::runtime_error("CMMB LDPC: a column of H outside the codeword");
            if (rr < d->nsym) rowSet(&b[(size_t)r * w], rr);
            else d->rowInfo.push_back(rr - d->nsym);   // the information bits of the row
        }
        d->rowInfoStart[(size_t)r + 1] = (int)d->rowInfo.size();
        rowSet(&inv[(size_t)r * w], r);
    }

    // Gauss-Jordan on [B | I]: the identity becomes the inverse of B.
    for (int c = 0; c < d->nsym; c++) {
        int piv = -1;
        for (int r = c; r < rows; r++) {
            if (rowBit(&b[(size_t)r * w], c)) { piv = r; break; }
        }
        if (piv < 0) continue;                 // a column without a pivot: the matrix is singular
        d->rank++;
        if (piv != c) {
            for (int x = 0; x < w; x++) {
                std::swap(b[(size_t)c * w + x], b[(size_t)piv * w + x]);
                std::swap(inv[(size_t)c * w + x], inv[(size_t)piv * w + x]);
            }
        }
        const uint64_t* pb = &b[(size_t)c * w];
        const uint64_t* pi = &inv[(size_t)c * w];
        for (int r = 0; r < rows; r++) {
            if (r == c) continue;
            uint64_t* rb = &b[(size_t)r * w];
            uint64_t* ri = &inv[(size_t)r * w];
            if (!rowBit(rb, c)) continue;
            for (int x = 0; x < w; x++) { rb[x] ^= pb[x]; ri[x] ^= pi[x]; }
        }
    }
    d->inv = std::move(inv);
    return d;
}

} // namespace

// ---------------------------------------------------------------------------------------------------
// The encoder.
LdpcCode::LdpcCode(LdpcRate rate) : rate_(rate), data_(buildCodeData(rate)) {
    if (data_->rate != rate_) throw std::runtime_error("CMMB LDPC: the code data is not of this rate");
}

int LdpcCode::infoBits() const { return data_->info; }

int LdpcCode::codeLength() const { return kLdpcLength; }

// The parity bits: p = B^-1 (A s). The systematic part of H has three ones per row, so A s is a
// cheap sparse sum; the matrix-vector product with B^-1 is the dense one.
void LdpcCode::parityBits(const uint8_t* info, uint8_t* parity) const {
    const LdpcCodeData& d = *data_;
    const int w = d.w;
    const int rows = (int)d.rowInfoStart.size() - 1;
    uint64_t s[128];
    std::memset(s, 0, sizeof(uint64_t) * (size_t)((d.info + 63) / 64));
    for (int j = 0; j < d.info; j++) {
        if (bitAt(info, j)) s[j >> 6] |= 1ull << (j & 63);
    }
    // y = A s: the parity of the information bits of every row of H
    uint64_t y[128];
    std::memset(y, 0, sizeof(uint64_t) * (size_t)w);
    for (int r = 0; r < rows; r++) {
        uint8_t v = 0;
        for (int i = d.rowInfoStart[(size_t)r]; i < d.rowInfoStart[(size_t)r + 1]; i++) {
            const int j = d.rowInfo[(size_t)i];
            v ^= (uint8_t)((s[j >> 6] >> (j & 63)) & 1u);
        }
        if (v) y[r >> 6] |= 1ull << (r & 63);
    }
    // p = B^-1 y
    std::memset(parity, 0, (size_t)((d.nsym + 7) / 8));
    for (int r = 0; r < d.nsym; r++) {
        const uint64_t* m = &d.inv[(size_t)r * w];
        uint64_t acc = 0;
        for (int x = 0; x < w; x++) acc ^= m[x] & y[x];
        if (__builtin_parityll(acc)) bitSet(parity, r);
    }
}

// The whole codeword in the transmitted order: the bit i is c[COL_ORDER[i]], which is the parity
// bit p_i for i < 9216-K and the information bit s_{i+K-9216} above that.
void LdpcCode::encode(const uint8_t* info, uint8_t* codeword) const {
    const LdpcCodeData& d = *data_;
    uint8_t parity[(kLdpcLength + 7) / 8];
    parityBits(info, parity);
    std::memset(codeword, 0, (size_t)((kLdpcLength + 7) / 8));
    // 5.2, equation (10): the parity bit p_i goes to the codeword position COL_ORDER(i) and
    // the information bit s_j to COL_ORDER(9216-K+j). The columns of H are these codeword
    // positions, so the encoder and the decoder have to agree on them.
    const uint16_t* col = (rate_ == LdpcRate::Half) ? kColOrderHalf : kColOrderThreeQuarters;
    for (int i = 0; i < d.nsym; i++) {
        if (bitAt(parity, i)) bitSet(codeword, col[i]);
    }
    for (int i = 0; i < d.info; i++) {
        if (bitAt(info, i)) bitSet(codeword, col[d.nsym + i]);
    }
}

// ---------------------------------------------------------------------------------------------------
// The decoder: the belief propagation of a normalised min-sum over the 27648 edges of the graph.
struct LdpcDecoderState {
    LdpcRate rate = LdpcRate::Half;
    int info = 0;
    int nsym = 0;
    int rows = 0;                 // the number of check nodes
    int deg = 0;                  // the degree of a check node: 6 or 12
    std::vector<uint16_t> checkVars;   // rows * deg: the codeword positions of every check
    std::vector<uint8_t> checkSlot;    // rows * deg: the slot of the variable in its own check list
    std::vector<uint16_t> checkEdge;   // rows * deg: the offset v*3+slot of the edge in v2c and c2v
    std::vector<uint16_t> varIndex;     // the transmitted index of every codeword position
    std::vector<uint16_t> colOrder;     // Annex C: the codeword position of every transmitted bit
    std::vector<float> v2c;             // 9216 * 3: the messages of the variables to the checks
    std::vector<float> c2v;             // 9216 * 3: the messages of the checks to the variables
    std::vector<float> llr;             // 9216: the channel values of the codeword positions
    std::vector<uint8_t> hard;          // 9216: the hard decisions of the codeword positions
    std::unique_ptr<struct LdpcFast> fast;   // what decode() works in
    int iterations = 0;
    bool converged = false;
    ~LdpcDecoderState();
};

namespace {

// Builds the graph of one rate: the check nodes of Annex D, the variable nodes of the codeword
// positions and the permutation of Annex C.
std::shared_ptr<LdpcDecoderState> buildDecoderState(LdpcRate rate) {
    auto s = std::make_shared<LdpcDecoderState>();
    s->rate = rate;
    s->info = ldpcInfoBits(rate);
    s->nsym = kLdpcLength - s->info;
    s->rows = (rate == LdpcRate::Half) ? 4608 : 2304;
    s->deg = (rate == LdpcRate::Half) ? 6 : 12;
    const uint16_t* col = (rate == LdpcRate::Half) ? kColOrderHalf : kColOrderThreeQuarters;

    s->varIndex.assign(kLdpcLength, 0);
    s->colOrder.assign(col, col + kLdpcLength);
    for (int i = 0; i < kLdpcLength; i++) s->varIndex[col[i]] = (uint16_t)i;

    s->checkVars.assign((size_t)s->rows * s->deg, 0);
    s->checkSlot.assign((size_t)s->rows * s->deg, 0);
    s->checkEdge.assign((size_t)s->rows * s->deg, 0);
    std::vector<uint8_t> varCount((size_t)kLdpcLength, 0);
    for (int r = 0; r < s->rows; r++) {
        const uint16_t* checkRow = ldpcCheckRow(rate, r);
        for (int i = 0; i < s->deg; i++) {
            const int v = checkRow[i];
            s->checkVars[(size_t)r * s->deg + i] = (uint16_t)v;
            const int slot = varCount[(size_t)v]++;
            if (slot >= 3) throw std::runtime_error("CMMB LDPC: a column of H heavier than three");
            s->checkSlot[(size_t)r * s->deg + i] = (uint8_t)slot;
            s->checkEdge[(size_t)r * s->deg + i] = (uint16_t)(v * 3 + slot);
        }
    }
    s->v2c.assign((size_t)kLdpcLength * 3, 0.f);
    s->c2v.assign((size_t)kLdpcLength * 3, 0.f);
    s->llr.assign(kLdpcLength, 0.f);
    s->hard.assign(kLdpcLength, 0);
    return s;
}

} // namespace

LdpcDecoder::LdpcDecoder(LdpcRate rate) : rate_(rate), state_(buildDecoderState(rate)) {
    if (state_->rate != rate_) throw std::runtime_error("CMMB LDPC: the decoder state is not of this rate");
}

int LdpcDecoder::iterations() const { return state_->iterations; }

bool LdpcDecoder::converged() const { return state_->converged; }

// The number of parity checks that the hard decision of the soft bits breaks. The soft bits are in
// the transmitted order and the columns of H are in that same order, so the check of a row is the
// exclusive or of the soft bits of the columns the row names.
int LdpcDecoder::syndrome(const float* llr) const {
    const LdpcDecoderState& s = *state_;
    int bad = 0;
    for (int r = 0; r < s.rows; r++) {
        int p = 0;
        for (int i = 0; i < s.deg; i++) {
            const int v = s.checkVars[(size_t)r * s.deg + i];
            p ^= (llr[v] < 0.f) ? 1 : 0;
        }
        bad += p;
    }
    return bad;
}

// The soft bits arrive in the transmitted order, and the columns of H are in that same order, so the
// variable of the graph and the transmitted bit are the same index. The mapping vector of Annex C
// (kColOrderHalf, kColOrderThreeQuarters) must not be applied on top of H: the captured broadcast
// data only satisfies the parity checks without it (with it the decoder converges on two thirds of
// the codewords only), so the columns of Annex D are the transmitted positions already.
bool LdpcDecoder::decodeReference(const float* llr, uint8_t* out, int maxIterations) {
    LdpcDecoderState& s = *state_;
    const int rows = s.rows, deg = s.deg;
    const float kAlpha = 0.75f;           // the normalisation of the min-sum rule
    const float kClip = 1000.f;
    const float alpha = kAlpha;
    const int maxIter = maxIterations;

    // every decode starts from scratch: the messages of the checks are zero, the messages of the
    // variables are the channel values
    std::fill(s.c2v.begin(), s.c2v.end(), 0.f);
    for (int v = 0; v < kLdpcLength; v++) {
        const float l = llr[v];
        s.llr[v] = l;
        s.hard[v] = (uint8_t)(l < 0.f ? 1 : 0);
        for (int j = 0; j < 3; j++) s.v2c[(size_t)v * 3 + j] = l;
    }

    // The parity checks: the columns of H are the codeword positions.
    auto parityOk = [&]() {
        for (int r = 0; r < rows; r++) {
            int p = 0;
            for (int i = 0; i < deg; i++) p ^= s.hard[s.checkVars[(size_t)r * deg + i]];
            if (p) return false;
        }
        return true;
    };

    s.iterations = 0;
    s.converged = false;
    for (int iter = 1; iter <= maxIter; iter++) {
        s.iterations = iter;
        if (parityOk()) {
            s.converged = true;
            break;
        }
        if (iter == maxIter) break;

        // The variable nodes: the message to a check is the channel value plus the messages of the
        // other checks.
        for (int v = 0; v < kLdpcLength; v++) {
            float total = s.llr[v];
            for (int j = 0; j < 3; j++) total += s.c2v[(size_t)v * 3 + j];
            for (int j = 0; j < 3; j++) {
                float m = total - s.c2v[(size_t)v * 3 + j];
                if (m > kClip) m = kClip;
                else if (m < -kClip) m = -kClip;
                s.v2c[(size_t)v * 3 + j] = m;
                s.hard[v] = (uint8_t)(total < 0.f ? 1 : 0);
            }
        }

        // The check nodes: the normalised min-sum rule. The message to a variable is the product of
        // the signs of the other messages times the smallest of their magnitudes.
        for (int r = 0; r < rows; r++) {
            float min1 = 1e30f, min2 = 1e30f;
            int minIdx = -1, signAll = 1;
            for (int i = 0; i < deg; i++) {
                const int v = s.checkVars[(size_t)r * deg + i];
                const float m = s.v2c[(size_t)v * 3 + s.checkSlot[(size_t)r * deg + i]];
                if (m < 0.f) signAll = -signAll;
                const float a = std::fabs(m);
                if (a < min1) { min2 = min1; min1 = a; minIdx = i; }
                else if (a < min2) { min2 = a; }
            }
            for (int i = 0; i < deg; i++) {
                const int v = s.checkVars[(size_t)r * deg + i];
                const float m = s.v2c[(size_t)v * 3 + s.checkSlot[(size_t)r * deg + i]];
                const float mag = (i == minIdx) ? min2 : min1;
                float out2 = (float)(signAll * (m < 0.f ? -1 : 1)) * mag * alpha;
                if (out2 > kClip) out2 = kClip;
                else if (out2 < -kClip) out2 = -kClip;
                s.c2v[(size_t)v * 3 + s.checkSlot[(size_t)r * deg + i]] = out2;
            }
        }
    }

    // The hard decisions in the transmitted order.
    std::memset(out, 0, (size_t)((kLdpcLength + 7) / 8));
    for (int i = 0; i < kLdpcLength; i++) {
        if (s.hard[i]) bitSet(out, i);
    }
    return s.converged;
}

// The fast decoder. H is quasi-cyclic: the checks come in 256 blocks of 18 (rate 1/2) or 9 (rate 3/4) rows, and every block is the one before
// it moved by 36 columns. So the 256 checks that are the same row of all blocks form a layer that is worked on at once: its edge i sees the
// 256 columns of one residue (column mod 36), turned by a fixed distance.
//
// - Layered: a layer sees what the layers before it found in the same round, so a codeword needs about half the rounds of the flooding decoder.
// - 8 bits: the soft bits are brought to -31 .. 31 and so are the messages. A column has three messages, so a total stays within 4 * 31 = 124
//   and nothing ever saturates; the total of a bit is always exactly its soft bit plus its three messages.
// - Some rows meet the same residue twice (two bits of one check are 256-apart neighbours of a layer). The totals are therefore moved by the
//   change of each message and not overwritten, which is right in that case too.
struct LdpcFast {
    static constexpr int kZ = 256, kBase = 36;
    int layers = 0, deg = 0;
    uint8_t col[18][12] = {}, shift[18][12] = {};   // the residue of every edge of a layer, and the distance it is turned by
    alignas(64) int8_t total[kBase][2 * kZ];        // each column twice in a row, so that a turned one is read in one piece
    alignas(64) int8_t msg[18][12][kZ];

    explicit LdpcFast(LdpcRate rate) {
        layers = rate == LdpcRate::Half ? 18 : 9;
        deg = rate == LdpcRate::Half ? 6 : 12;
        for (int l = 0; l < layers; l++) for (int i = 0; i < deg; i++) {
            const int v = ldpcCheckRow(rate, l)[i];
            col[l][i] = (uint8_t)(v % kBase); shift[l][i] = (uint8_t)(v / kBase);
        }
    }
};

LdpcDecoderState::~LdpcDecoderState() = default;

namespace {

constexpr int kZ = LdpcFast::kZ;

// The soft bits to 8 bits: their mean goes to kMeanLevel, whatever scale they come in, and nothing beyond kMaxLevel is kept. The strong ones are
// cut early on purpose: what decides is how finely the weak ones of a fading channel (or the second bits of 16QAM) are told apart.
// Returns how many soft bits say anything (are not 0), and 0 when they have no finite mean; q is not written then.
constexpr float kMeanLevel = 20.f, kMaxLevel = 31.f;
DECT2_SIMD_BODY int quantBody(const float* llr, int8_t* q) {
    Vec8f sum = {};
    for (int i = 0; i < kLdpcLength; i += 8) {
        Vec8f v; DECT2_VEC_LOAD(v, llr + i);
        sum += v < 0.f ? -v : v;
    }
    float s = 0;
    for (int k = 0; k < 8; k++) s += sum[k];
    if (!(s > 0.f && s <= std::numeric_limits<float>::max())) return 0;   // (false for a NaN too)
    int known = 0;
    for (int i = 0; i < kLdpcLength; i += 64) {   // (counted in bytes, 64 at a time, which takes a fraction of the time)
        uint8_t some = 0;
        for (int k = 0; k < 64; k++) some = (uint8_t)(some + (llr[i + k] != 0.f));
        known += some;
    }
    const float g = kMeanLevel * (float)kLdpcLength / s;
    for (int i = 0; i < kLdpcLength; i++) {
        float v = llr[i] * g;
        v = v > kMaxLevel ? kMaxLevel : v;
        v = v < -kMaxLevel ? -kMaxLevel : v;
        q[i] = (int8_t)(v + (v < 0.f ? -0.5f : 0.5f));
    }
    return known;
}
DECT2_AVX2_DISPATCH(int, quant, (const float* llr, int8_t* q), (llr, q))

// Every parity check holds for the signs of the totals; stops at the first layer that does not
DECT2_SIMD_BODY bool parityBody(const LdpcFast& f) {
    for (int l = 0; l < f.layers; l++) {
        alignas(64) int8_t acc[kZ] = {};
        for (int i = 0; i < f.deg; i++) {
            const int8_t* p = f.total[f.col[l][i]] + f.shift[l][i];
            for (int z = 0; z < kZ; z++) acc[z] = (int8_t)(acc[z] ^ p[z]);
        }
        int8_t bad = 0;
        for (int z = 0; z < kZ; z++) bad = (int8_t)(bad | acc[z]);
        if (bad < 0) return false;
    }
    return true;
}
DECT2_AVX2_DISPATCH(bool, parity, (const LdpcFast& f), (f))

// One round: every layer once. The normalised min-sum rule of the reference with its factor 3/4, rounded to the nearest.
DECT2_SIMD_BODY void decodeRoundBody(LdpcFast& f) {
    alignas(64) int8_t q[12][kZ], mag[12][kZ];
    alignas(64) int8_t min1[kZ], min2[kZ], neg[kZ], d[2 * kZ];
    for (int l = 0; l < f.layers; l++) {
        std::memset(min1, 127, sizeof min1); std::memset(min2, 127, sizeof min2); std::memset(neg, 0, sizeof neg);
        for (int i = 0; i < f.deg; i++) {
            const int8_t *__restrict p = f.total[f.col[l][i]] + f.shift[l][i], *__restrict m = f.msg[l][i];
            int8_t *__restrict v = q[i], *__restrict a = mag[i];
            for (int z = 0; z < kZ; z++) {
                const int8_t x = (int8_t)(p[z] - m[z]);
                const int8_t ax = (int8_t)(x < 0 ? -x : x);
                v[z] = x; a[z] = ax;
                neg[z] = (int8_t)(neg[z] ^ x);
                const int8_t hi = min1[z] > ax ? min1[z] : ax;
                min2[z] = min2[z] < hi ? min2[z] : hi;
                min1[z] = min1[z] < ax ? min1[z] : ax;
            }
        }
        // the two smallest, limited and with the factor: (3 m + 2) / 4
        alignas(64) int8_t w1[kZ], w2[kZ];
        for (int z = 0; z < kZ; z++) {
            const int8_t a = min1[z] < 41 ? min1[z] : (int8_t)41, b = min2[z] < 41 ? min2[z] : (int8_t)41;
            w1[z] = (int8_t)(a - ((uint8_t)(a + 1) >> 2)); w2[z] = (int8_t)(b - ((uint8_t)(b + 1) >> 2));
        }
        for (int i = 0; i < f.deg; i++) {
            int8_t *__restrict p = f.total[f.col[l][i]], *__restrict m = f.msg[l][i];
            const int8_t *__restrict v = q[i], *__restrict a = mag[i];
            for (int z = 0; z < kZ; z++) {
                const int8_t w = a[z] == min1[z] ? w2[z] : w1[z];
                const int8_t sg = (int8_t)((int8_t)(neg[z] ^ v[z]) < 0 ? -1 : 0);
                const int8_t n = (int8_t)((w ^ sg) - sg);
                d[z] = (int8_t)(n - m[z]);
                m[z] = n;
            }
            std::memcpy(d + kZ, d, kZ);
            const int8_t *__restrict e = d + kZ - f.shift[l][i];
            for (int z = 0; z < kZ; z++) p[z] = (int8_t)(p[z] + e[z]);
            std::memcpy(p + kZ, p, kZ);
        }
    }
}
DECT2_AVX2_DISPATCH(void, decodeRound, (LdpcFast& f), (f))

} // namespace

// The rounds are counted as decodeReference counts them: the checks are looked at before every round, so a codeword without an error takes one.
bool LdpcDecoder::decode(const float* llr, uint8_t* out, int maxIterations) {
    LdpcDecoderState& s = *state_;
    if (!s.fast) s.fast = std::make_unique<LdpcFast>(rate_);
    LdpcFast& f = *s.fast;
    alignas(64) int8_t soft[kLdpcLength];
    s.iterations = 0;
    s.converged = false;
    // Fewer known bits than information bits do not name a codeword, but the unknown ones count as zeros and the word of zeros passes every check.
    // It is handed on as ones: the Reed-Solomon code would take the zeros for a good word as well.
    if (quant(llr, soft) < s.info) {
        std::fill(s.hard.begin(), s.hard.end(), (uint8_t)1);
        if (out) std::memset(out, 0xFF, (size_t)(kLdpcLength / 8));
        return false;
    }
    for (int z = 0; z < kZ; z++)
        for (int b = 0; b < LdpcFast::kBase; b++) f.total[b][z] = f.total[b][z + kZ] = soft[z * LdpcFast::kBase + b];
    std::memset(f.msg, 0, sizeof f.msg);
    for (int iter = 1; iter <= maxIterations; iter++) {
        s.iterations = iter;
        if (parity(f)) { s.converged = true; break; }
        if (iter == maxIterations) break;
        decodeRound(f);
    }
    // the hard decisions in the transmitted order, one byte each, and packed
    for (int z = 0; z < kZ; z++)
        for (int b = 0; b < LdpcFast::kBase; b++) s.hard[(size_t)(z * LdpcFast::kBase + b)] = (uint8_t)((uint8_t)f.total[b][z] >> 7);
    if (out)
        for (int i = 0; i < kLdpcLength / 8; i++) {
            unsigned r = 0;
            for (int k = 0; k < 8; k++) r |= (unsigned)s.hard[(size_t)i * 8 + (size_t)k] << k;
            out[i] = (uint8_t)r;
        }
    return s.converged;
}

const uint8_t* LdpcDecoder::hardBits() const { return state_->hard.data(); }

} // namespace dect2::cmmb
