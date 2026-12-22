// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// PDF text extraction (dect2/common/pdf_text.h). The file format: ISO 32000-1 (PDF 1.7); objects, streams, the standard security handler
// (section 7.6.3, algorithms 2, 4 and 5), content stream text operators (section 9.4) and ToUnicode CMaps (section 9.10.3).
#include "dect2/common/pdf_text.h"
#include "dect2/common/inflate.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace dect2::pdf {

// ------------------------------------------------------------------ MD5 (RFC 1321) and RC4
void md5(const uint8_t* d, size_t n, uint8_t out[16]) {
    static const uint32_t K[64] = {
        0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613, 0xfd469501, 0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be,
        0x6b901122, 0xfd987193, 0xa679438e, 0x49b40821, 0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d, 0x02441453, 0xd8a1e681, 0xe7d3fbc8,
        0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed, 0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a, 0xfffa3942, 0x8771f681, 0x6d9d6122, 0xfde5380c,
        0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70, 0x289b7ec6, 0xeaa127fa, 0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665,
        0xf4292244, 0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1, 0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1,
        0xf7537e82, 0xbd3af235, 0x2ad7d2bb, 0xeb86d391};
    static const int S[64] = {7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 5, 9, 14, 20, 5, 9, 14, 20, 5, 9, 14, 20, 5, 9, 14, 20,
                              4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21};
    uint32_t h[4] = {0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476};
    std::vector<uint8_t> m(d, d + n);
    m.push_back(0x80);
    while (m.size() % 64 != 56) m.push_back(0);
    const uint64_t bits = (uint64_t)n * 8;
    for (int i = 0; i < 8; i++) m.push_back((uint8_t)(bits >> (8 * i)));
    for (size_t off = 0; off < m.size(); off += 64) {
        uint32_t w[16];
        for (int i = 0; i < 16; i++) w[i] = (uint32_t)m[off + 4 * i] | (uint32_t)m[off + 4 * i + 1] << 8 | (uint32_t)m[off + 4 * i + 2] << 16 | (uint32_t)m[off + 4 * i + 3] << 24;
        uint32_t a = h[0], b = h[1], c = h[2], dd = h[3];
        for (int i = 0; i < 64; i++) {
            uint32_t f;
            int g;
            if (i < 16) { f = (b & c) | (~b & dd); g = i; }
            else if (i < 32) { f = (dd & b) | (~dd & c); g = (5 * i + 1) % 16; }
            else if (i < 48) { f = b ^ c ^ dd; g = (3 * i + 5) % 16; }
            else { f = c ^ (b | ~dd); g = (7 * i) % 16; }
            const uint32_t t = dd;
            dd = c; c = b;
            const uint32_t x = a + f + K[i] + w[g];
            b = b + ((x << S[i]) | (x >> (32 - S[i])));
            a = t;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += dd;
    }
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) out[4 * i + j] = (uint8_t)(h[i] >> (8 * j));
}

void rc4(const uint8_t* key, size_t keyLen, uint8_t* data, size_t n) {
    if (!keyLen) return;
    uint8_t s[256];
    for (int i = 0; i < 256; i++) s[i] = (uint8_t)i;
    for (int i = 0, j = 0; i < 256; i++) { j = (j + s[i] + key[(size_t)i % keyLen]) & 255; std::swap(s[i], s[j]); }
    int i = 0, j = 0;
    for (size_t k = 0; k < n; k++) {
        i = (i + 1) & 255; j = (j + s[i]) & 255; std::swap(s[i], s[j]);
        data[k] ^= s[(s[i] + s[j]) & 255];
    }
}

namespace {

// ------------------------------------------------------------------ objects and the parser
struct Obj {
    enum Type : uint8_t { Null, Bool, Num, Str, Name, Arr, Dict, Ref, Op } t = Null;
    double n = 0;
    int gen = 0;
    std::string s;          // the bytes of a string, a name, an operator
    std::vector<Obj> a;     // array items; a dictionary as key, value, key, value ...
    const Obj* get(const char* k) const {
        if (t != Dict) return nullptr;
        for (size_t i = 0; i + 1 < a.size(); i += 2) if (a[i].s == k) return &a[i + 1];
        return nullptr;
    }
    bool is(const char* name) const { return t == Name && s == name; }
};

bool isWs(uint8_t c) { return c == 0 || c == 9 || c == 10 || c == 12 || c == 13 || c == 32; }
bool isDelim(uint8_t c) { return c == '(' || c == ')' || c == '<' || c == '>' || c == '[' || c == ']' || c == '{' || c == '}' || c == '/' || c == '%'; }
bool isRegular(uint8_t c) { return !isWs(c) && !isDelim(c); }
int hexv(uint8_t c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

struct Lexer {
    const uint8_t* d;
    size_t n, pos;
    Lexer(const uint8_t* data, size_t size, size_t at = 0) : d(data), n(size), pos(at) {}
    void skip() {
        while (pos < n) {
            if (isWs(d[pos])) pos++;
            else if (d[pos] == '%') { while (pos < n && d[pos] != 10 && d[pos] != 13) pos++; }
            else break;
        }
    }
    std::string token() {
        const size_t b = pos;
        while (pos < n && isRegular(d[pos])) pos++;
        return std::string((const char*)d + b, pos - b);
    }
    static bool numeric(const std::string& t) {
        if (t.empty()) return false;
        bool digit = false;
        for (size_t i = 0; i < t.size(); i++) {
            const char c = t[i];
            if (c >= '0' && c <= '9') digit = true;
            else if (!((c == '+' || c == '-') && i == 0) && c != '.') return false;
        }
        return digit;
    }
    static bool integer(const std::string& t) { return !t.empty() && std::all_of(t.begin(), t.end(), [](char c) { return c >= '0' && c <= '9'; }); }
    // the next value; false at the end of the data
    bool value(Obj& o, int depth = 0) {
        o = Obj();
        skip();
        if (pos >= n || depth > 64) return false;
        const uint8_t c = d[pos];
        if (c == '<' && pos + 1 < n && d[pos + 1] == '<') {
            pos += 2;
            o.t = Obj::Dict;
            for (;;) {
                skip();
                if (pos >= n) return true;
                if (d[pos] == '>' && pos + 1 < n && d[pos + 1] == '>') { pos += 2; return true; }
                Obj k, v;
                if (!value(k, depth + 1)) return true;
                if (k.t != Obj::Name) continue;   // damaged: skip what is not a key
                if (!value(v, depth + 1)) { o.a.push_back(k); o.a.push_back(Obj()); return true; }
                o.a.push_back(std::move(k));
                o.a.push_back(std::move(v));
            }
        }
        if (c == '<') {
            pos++;
            o.t = Obj::Str;
            int hi = -1;
            while (pos < n && d[pos] != '>') {
                const int v = hexv(d[pos++]);
                if (v < 0) continue;
                if (hi < 0) hi = v; else { o.s += (char)(hi << 4 | v); hi = -1; }
            }
            if (hi >= 0) o.s += (char)(hi << 4);
            if (pos < n) pos++;
            return true;
        }
        if (c == '(') {
            pos++;
            o.t = Obj::Str;
            int depthP = 1;
            while (pos < n) {
                uint8_t ch = d[pos++];
                if (ch == '\\' && pos < n) {
                    ch = d[pos++];
                    switch (ch) {
                    case 'n': o.s += '\n'; break;
                    case 'r': o.s += '\r'; break;
                    case 't': o.s += '\t'; break;
                    case 'b': o.s += '\b'; break;
                    case 'f': o.s += '\f'; break;
                    case 13: if (pos < n && d[pos] == 10) pos++; break;   // a line continuation
                    case 10: break;
                    default:
                        if (ch >= '0' && ch <= '7') {
                            int v = ch - '0';
                            for (int k = 0; k < 2 && pos < n && d[pos] >= '0' && d[pos] <= '7'; k++) v = v * 8 + (d[pos++] - '0');
                            o.s += (char)(v & 255);
                        } else o.s += (char)ch;
                    }
                    continue;
                }
                if (ch == '(') depthP++;
                else if (ch == ')' && --depthP == 0) break;
                o.s += (char)ch;
            }
            return true;
        }
        if (c == '[') {
            pos++;
            o.t = Obj::Arr;
            for (;;) {
                skip();
                if (pos >= n) return true;
                if (d[pos] == ']') { pos++; return true; }
                Obj v;
                if (!value(v, depth + 1)) return true;
                o.a.push_back(std::move(v));
            }
        }
        if (c == '/') {
            pos++;
            o.t = Obj::Name;
            while (pos < n && isRegular(d[pos])) {
                if (d[pos] == '#' && pos + 2 < n && hexv(d[pos + 1]) >= 0 && hexv(d[pos + 2]) >= 0) { o.s += (char)(hexv(d[pos + 1]) << 4 | hexv(d[pos + 2])); pos += 3; }
                else o.s += (char)d[pos++];
            }
            return true;
        }
        if (!isRegular(c)) {   // a stray ) ] > { }: an operator of its own, so the caller moves on
            pos++;
            o.t = Obj::Op;
            o.s = std::string(1, (char)c);
            return true;
        }
        const std::string t = token();
        if (integer(t) && t.size() < 10) {   // "12 0 R"
            const size_t keep = pos;
            skip();
            const std::string g = token();
            if (integer(g) && g.size() < 7) {
                skip();
                if (pos < n && d[pos] == 'R' && (pos + 1 >= n || !isRegular(d[pos + 1]))) {
                    pos++;
                    o.t = Obj::Ref;
                    o.n = std::atof(t.c_str());
                    o.gen = std::atoi(g.c_str());
                    return true;
                }
            }
            pos = keep;
        }
        if (numeric(t)) { o.t = Obj::Num; o.n = std::atof(t.c_str()); return true; }
        if (t == "true" || t == "false") { o.t = Obj::Bool; o.n = t == "true"; return true; }
        if (t == "null") return true;
        o.t = Obj::Op;
        o.s = t;
        return true;
    }
};

// ------------------------------------------------------------------ the document
const uint8_t kPad[32] = {0x28, 0xBF, 0x4E, 0x5E, 0x4E, 0x75, 0x8A, 0x41, 0x64, 0x00, 0x4E, 0x56, 0xFF, 0xFA, 0x01, 0x08,
                          0x2E, 0x2E, 0x00, 0xB6, 0xD0, 0x68, 0x3E, 0x80, 0x2F, 0x0C, 0xA9, 0xFE, 0x64, 0x53, 0x69, 0x7A};

struct Top { int gen = 0; size_t at = 0; };

class Doc {
public:
    explicit Doc(const std::string& f) : f_(f), d_((const uint8_t*)f.data()), n_(f.size()) {}

    bool open(std::string& err) {
        if (f_.find("%PDF") == std::string::npos || f_.find("%PDF") > 1024) { err = "not a PDF file"; return false; }
        scanObjects();
        if (top_.empty()) { err = "the PDF has no objects (damaged file?)"; return false; }
        findTrailer();
        if (trailer_.t != Obj::Dict || !trailer_.get("Root")) { err = "the PDF has no document catalogue (damaged file?)"; return false; }
        if (const Obj* e = trailer_.get("Encrypt")) if (!security(*e, err)) return false;
        loadObjectStreams();
        return true;
    }

    const Obj* resolve(const Obj* o, int depth = 0) {
        while (o && o->t == Obj::Ref && depth++ < 16) o = object((int)o->n);
        return o && o->t == Obj::Ref ? nullptr : o;
    }
    const Obj* object(int num) {
        auto c = cache_.find(num);
        if (c != cache_.end()) return &c->second;
        Obj& o = cache_[num];
        auto t = top_.find(num);
        if (t != top_.end()) {
            Lexer lx(d_, n_, t->second.at);
            lx.value(o);
            if (crypt_ && num != encNum_ && !isXref(o)) decryptStrings(o, num, t->second.gen);
        } else {
            auto e = embedded_.find(num);
            if (e != embedded_.end()) o = e->second;
        }
        return &o;
    }
    // the decoded data of the stream object `num` (empty when it has none or uses a filter this reader does not know)
    bool stream(int num, std::string& out) {
        out.clear();
        auto t = top_.find(num);
        if (t == top_.end()) return false;
        const Obj* dict = object(num);
        size_t at = 0, len = 0;
        if (!dict || dict->t != Obj::Dict || !streamSpan(t->second.at, *dict, at, len)) return false;
        std::string raw = f_.substr(at, len);
        if (crypt_ && !isXref(*dict)) {
            const std::string k = objectKey(num, t->second.gen);
            rc4((const uint8_t*)k.data(), k.size(), (uint8_t*)&raw[0], raw.size());
        }
        return unfilter(*dict, raw, out);
    }
    const Obj& trailer() const { return trailer_; }

private:
    const std::string& f_;
    const uint8_t* d_;
    size_t n_;
    std::map<int, Top> top_;
    std::map<int, Obj> embedded_, cache_;
    Obj trailer_;
    bool crypt_ = false;
    int encNum_ = -1;
    std::string key_;

    static bool isXref(const Obj& o) { const Obj* t = o.get("Type"); return t && t->is("XRef"); }

    // every "num gen obj" in the file; a later definition (an incremental update) replaces an earlier one
    void scanObjects() {
        size_t p = 0;
        while ((p = f_.find("obj", p)) != std::string::npos) {
            const size_t hit = p;
            p += 3;
            if (p < n_ && isRegular(d_[p])) continue;   // "objstm" and the like
            size_t i = hit;
            if (i == 0 || !isWs(d_[i - 1])) continue;
            while (i > 0 && isWs(d_[i - 1])) i--;
            size_t ge = i;
            while (i > 0 && d_[i - 1] >= '0' && d_[i - 1] <= '9') i--;
            if (i == ge || ge - i > 6) continue;
            const int gen = std::atoi(f_.substr(i, ge - i).c_str());
            if (i == 0 || !isWs(d_[i - 1])) continue;
            while (i > 0 && isWs(d_[i - 1])) i--;
            const size_t ne = i;
            while (i > 0 && d_[i - 1] >= '0' && d_[i - 1] <= '9') i--;
            if (i == ne || ne - i > 9 || (i > 0 && isRegular(d_[i - 1]))) continue;
            const int num = std::atoi(f_.substr(i, ne - i).c_str());
            top_[num] = Top{gen, p};
        }
    }

    // the trailer: the last classic "trailer" dictionary, or the cross-reference stream's dictionary, whichever comes later in the file
    void findTrailer() {
        size_t best = 0;
        size_t p = 0;
        while ((p = f_.find("trailer", p)) != std::string::npos) {
            Lexer lx(d_, n_, p + 7);
            Obj o;
            if (lx.value(o) && o.t == Obj::Dict && o.get("Root") && p >= best) { trailer_ = o; best = p; }
            p += 7;
        }
        for (const auto& kv : top_) {
            Lexer lx(d_, n_, kv.second.at);
            Obj o;
            if (lx.value(o) && isXref(o) && o.get("Root") && kv.second.at >= best) { trailer_ = o; best = kv.second.at; }
        }
    }

    bool streamSpan(size_t objAt, const Obj& dict, size_t& at, size_t& len) {
        Lexer lx(d_, n_, objAt);
        Obj tmp;
        lx.value(tmp);
        size_t p = lx.pos;
        while (p < n_ && isWs(d_[p])) p++;
        if (f_.compare(p, 6, "stream") != 0) return false;
        p += 6;
        if (p < n_ && d_[p] == 13) p++;
        if (p < n_ && d_[p] == 10) p++;
        at = p;
        double L = -1;
        if (const Obj* l = dict.get("Length")) {
            if (l->t == Obj::Num) L = l->n;
            else if (l->t == Obj::Ref) {   // the length object is never encrypted (a number) and never in an object stream we need yet
                auto t = top_.find((int)l->n);
                if (t != top_.end()) { Lexer ll(d_, n_, t->second.at); Obj v; if (ll.value(v) && v.t == Obj::Num) L = v.n; }
                else { auto e = embedded_.find((int)l->n); if (e != embedded_.end() && e->second.t == Obj::Num) L = e->second.n; }
            }
        }
        if (L >= 0 && at + (size_t)L <= n_) {
            size_t q = at + (size_t)L;
            while (q < n_ && isWs(d_[q])) q++;
            if (f_.compare(q, 9, "endstream") == 0) { len = (size_t)L; return true; }
        }
        const size_t e = f_.find("endstream", at);   // a wrong /Length: up to the keyword, without the end of line before it
        if (e == std::string::npos) return false;
        size_t q = e;
        if (q > at && d_[q - 1] == 10) q--;
        if (q > at && d_[q - 1] == 13) q--;
        len = q - at;
        return true;
    }

    bool unfilter(const Obj& dict, std::string& data, std::string& out) {
        const Obj* f = dict.get("Filter");
        const Obj* pr = dict.get("DecodeParms");
        std::vector<const Obj*> filters, parms;
        if (f && f->t == Obj::Name) { filters.push_back(f); parms.push_back(pr && pr->t == Obj::Dict ? pr : nullptr); }
        else if (f && f->t == Obj::Arr) for (size_t i = 0; i < f->a.size(); i++) {
            filters.push_back(&f->a[i]);
            parms.push_back(pr && pr->t == Obj::Arr && i < pr->a.size() && pr->a[i].t == Obj::Dict ? &pr->a[i] : nullptr);
        }
        for (size_t i = 0; i < filters.size(); i++) {
            const Obj* x = resolve(filters[i]);
            if (!x || !(x->is("FlateDecode") || x->is("Fl"))) return false;
            size_t skip = 0;
            if (data.size() >= 2 && ((uint8_t)data[0] & 0x0F) == 8 && (((uint8_t)data[0] << 8) | (uint8_t)data[1]) % 31 == 0) skip = 2;
            std::vector<uint8_t> v;
            const bool ok = inflateRaw((const uint8_t*)data.data() + skip, data.size() - skip, v, 256u << 20);
            if (!ok && v.empty()) return false;   // a damaged end keeps what came out before it
            data.assign(v.begin(), v.end());
            if (const Obj* p = parms[i] ? resolve(parms[i]) : nullptr) {
                const Obj* pd = p->get("Predictor");
                const int predictor = pd && pd->t == Obj::Num ? (int)std::clamp(pd->n, 0.0, 100.0) : 1;
                if (predictor >= 10) {
                    const Obj* co = p->get("Columns");
                    const Obj* cl = p->get("Colors");
                    const Obj* bp = p->get("BitsPerComponent");
                    auto in = [](const Obj* x, double def, double hi) { return x && x->t == Obj::Num ? (int)std::clamp(x->n, 1.0, hi) : (int)def; };
                    const int cols = in(co, 1, 1 << 20), colors = in(cl, 1, 32), bpc = in(bp, 8, 16);
                    const int bpp = std::max(1, colors * bpc / 8), row = (cols * colors * bpc + 7) / 8;
                    if (row <= 0) return false;
                    std::string o;
                    std::vector<uint8_t> prev((size_t)row, 0), cur((size_t)row);
                    for (size_t r = 0; r + 1 + (size_t)row <= data.size(); r += (size_t)row + 1) {
                        const int type = (uint8_t)data[r];
                        for (int k = 0; k < row; k++) {
                            const int x = (uint8_t)data[r + 1 + (size_t)k], a = k >= bpp ? cur[(size_t)(k - bpp)] : 0, b = prev[(size_t)k], c = k >= bpp ? prev[(size_t)(k - bpp)] : 0;
                            int v2 = x;
                            if (type == 1) v2 = x + a;
                            else if (type == 2) v2 = x + b;
                            else if (type == 3) v2 = x + (a + b) / 2;
                            else if (type == 4) { const int pp = a + b - c, pa = std::abs(pp - a), pb = std::abs(pp - b), pc = std::abs(pp - c); v2 = x + (pa <= pb && pa <= pc ? a : pb <= pc ? b : c); }
                            cur[(size_t)k] = (uint8_t)v2;
                        }
                        o.append((const char*)cur.data(), cur.size());
                        prev = cur;
                    }
                    data = o;
                } else if (predictor == 2) return false;
            }
        }
        out.swap(data);
        return true;
    }

    // the standard security handler with the empty user password (algorithms 2, 4 and 5 of ISO 32000-1)
    bool security(const Obj& encRef, std::string& err) {
        if (encRef.t == Obj::Ref) encNum_ = (int)encRef.n;
        const Obj* e = encRef.t == Obj::Ref ? object(encNum_) : &encRef;
        if (!e || e->t != Obj::Dict) { err = "the PDF's encryption dictionary is missing"; return false; }
        const Obj* filter = e->get("Filter");
        if (!filter || !filter->is("Standard")) { err = "the PDF is protected by a security handler other than the standard one"; return false; }
        auto num = [&](const char* k, double def) { const Obj* x = resolve(e->get(k)); return x && x->t == Obj::Num ? x->n : def; };
        const int V = (int)std::clamp(num("V", 0), 0.0, 9.0), R = (int)std::clamp(num("R", 2), 0.0, 9.0);
        int bits = (int)std::clamp(num("Length", 40), 0.0, 4096.0);
        if (V >= 5 || R >= 5) { err = "the PDF is encrypted with AES-256, which OnAir cannot open"; return false; }
        if (V == 4) {
            const Obj* cf = e->get("CF");
            const Obj* stm = e->get("StmF");
            std::string name = stm && stm->t == Obj::Name ? stm->s : "Identity";
            if (name != "Identity") {
                const Obj* c = cf ? resolve(cf) : nullptr;
                const Obj* f = c ? resolve(c->get(name.c_str())) : nullptr;
                const Obj* cfm = f ? f->get("CFM") : nullptr;
                if (cfm && cfm->is("AESV2")) { err = "the PDF is encrypted with AES, which OnAir cannot open yet"; return false; }
                if (const Obj* l = f ? f->get("Length") : nullptr) if (l->t == Obj::Num) bits = l->n <= 16 ? (int)l->n * 8 : (int)l->n;
            }
        }
        if (V == 1) bits = 40;
        const int nKey = std::max(5, std::min(16, bits / 8));
        const Obj* O = e->get("O");
        const Obj* U = e->get("U");
        const Obj* P = e->get("P");
        if (!O || O->t != Obj::Str || !U || U->t != Obj::Str || !P || P->t != Obj::Num) { err = "the PDF's encryption dictionary is damaged"; return false; }
        std::string id0;
        if (const Obj* id = trailer_.get("ID")) if (id->t == Obj::Arr && !id->a.empty() && id->a[0].t == Obj::Str) id0 = id->a[0].s;
        std::string in((const char*)kPad, 32);
        in += O->s.substr(0, 32);
        const uint32_t p = (uint32_t)(int64_t)std::max(-2147483648.0, std::min(4294967295.0, P->n));
        for (int i = 0; i < 4; i++) in += (char)(p >> (8 * i));
        in += id0;
        const Obj* em = e->get("EncryptMetadata");
        if (R >= 4 && em && em->t == Obj::Bool && !em->n) in += std::string(4, '\xff');
        uint8_t h[16];
        md5((const uint8_t*)in.data(), in.size(), h);
        if (R >= 3) for (int i = 0; i < 50; i++) md5(h, (size_t)nKey, h);
        key_.assign((const char*)h, (size_t)nKey);
        // the empty user password must open it
        bool ok;
        if (R == 2) {
            uint8_t x[32];
            std::memcpy(x, kPad, 32);
            rc4((const uint8_t*)key_.data(), key_.size(), x, 32);
            ok = U->s.size() >= 32 && std::memcmp(x, U->s.data(), 32) == 0;
        } else {
            std::string t((const char*)kPad, 32);
            t += id0;
            uint8_t x[16];
            md5((const uint8_t*)t.data(), t.size(), x);
            for (int i = 0; i < 20; i++) {
                std::string k = key_;
                for (char& c : k) c = (char)((uint8_t)c ^ i);
                rc4((const uint8_t*)k.data(), k.size(), x, 16);
            }
            ok = U->s.size() >= 16 && std::memcmp(x, U->s.data(), 16) == 0;
        }
        if (!ok) { err = "the PDF needs a password to open"; return false; }
        crypt_ = true;
        cache_.clear();
        return true;
    }

    std::string objectKey(int num, int gen) const {
        std::string in = key_;
        for (int i = 0; i < 3; i++) in += (char)(num >> (8 * i));
        for (int i = 0; i < 2; i++) in += (char)(gen >> (8 * i));
        uint8_t h[16];
        md5((const uint8_t*)in.data(), in.size(), h);
        return std::string((const char*)h, std::min<size_t>(key_.size() + 5, 16));
    }
    void decryptStrings(Obj& o, int num, int gen) {
        if (o.t == Obj::Str) {
            const std::string k = objectKey(num, gen);
            if (!o.s.empty()) rc4((const uint8_t*)k.data(), k.size(), (uint8_t*)&o.s[0], o.s.size());
        } else if (o.t == Obj::Arr || o.t == Obj::Dict) for (Obj& x : o.a) decryptStrings(x, num, gen);
    }

    void loadObjectStreams() {
        for (const auto& kv : top_) {
            const Obj* o = object(kv.first);
            const Obj* t = o ? o->get("Type") : nullptr;
            if (!t || !t->is("ObjStm")) continue;
            const Obj* nn = o->get("N");
            const Obj* first = o->get("First");
            if (!nn || nn->t != Obj::Num || !first || first->t != Obj::Num || first->n < 0 || first->n > 1e9) continue;
            std::string s;
            if (!stream(kv.first, s)) continue;
            Lexer hl((const uint8_t*)s.data(), s.size());
            std::vector<std::pair<int, size_t>> at;
            for (int i = 0; i < (int)nn->n && i < 100000; i++) {
                Obj a, b;
                if (!hl.value(a) || !hl.value(b) || a.t != Obj::Num || b.t != Obj::Num || a.n < 0 || a.n > 1e9 || b.n < 0 || b.n > 1e9) break;
                at.push_back({(int)a.n, (size_t)b.n});
            }
            for (const auto& x : at) {
                const size_t p = (size_t)first->n + x.second;
                if (p >= s.size()) continue;
                Lexer lx((const uint8_t*)s.data(), s.size(), p);
                Obj v;
                if (lx.value(v)) embedded_[x.first] = std::move(v);
            }
        }
        cache_.clear();   // objects looked up before the object streams were read may have been missing
    }
};

// ------------------------------------------------------------------ fonts
void putUtf8(std::string& o, uint32_t c) {
    if (c < 0x80) o += (char)c;
    else if (c < 0x800) { o += (char)(0xC0 | c >> 6); o += (char)(0x80 | (c & 63)); }
    else if (c < 0x10000) { o += (char)(0xE0 | c >> 12); o += (char)(0x80 | (c >> 6 & 63)); o += (char)(0x80 | (c & 63)); }
    else { o += (char)(0xF0 | c >> 18); o += (char)(0x80 | (c >> 12 & 63)); o += (char)(0x80 | (c >> 6 & 63)); o += (char)(0x80 | (c & 63)); }
}
std::string utf16beToUtf8(const std::string& s) {
    std::string o;
    for (size_t i = 0; i + 1 < s.size(); i += 2) {
        uint32_t c = (uint32_t)(uint8_t)s[i] << 8 | (uint8_t)s[i + 1];
        if (c >= 0xD800 && c < 0xDC00 && i + 3 < s.size()) {
            const uint32_t lo = (uint32_t)(uint8_t)s[i + 2] << 8 | (uint8_t)s[i + 3];
            if (lo >= 0xDC00 && lo < 0xE000) { c = 0x10000 + ((c - 0xD800) << 10) + (lo - 0xDC00); i += 2; }
        }
        if (c) putUtf8(o, c);
    }
    return o;
}
uint32_t winAnsi(uint8_t c) {
    static const uint16_t hi[32] = {0x20AC, 0, 0x201A, 0x0192, 0x201E, 0x2026, 0x2020, 0x2021, 0x02C6, 0x2030, 0x0160, 0x2039, 0x0152, 0, 0x017D, 0,
                                    0, 0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014, 0x02DC, 0x2122, 0x0161, 0x203A, 0x0153, 0, 0x017E, 0x0178};
    return c >= 0x80 && c < 0xA0 ? hi[c - 0x80] : c;
}

struct Font {
    bool two = false;                          // Type0: two byte codes
    std::map<uint32_t, std::string> uni;       // (byte length << 24 | code) -> UTF-8
    std::map<uint32_t, double> w;              // code -> width in 1/1000 of the size
    double dw = 0;
    std::string text(uint32_t code, int len) const {
        auto it = uni.find((uint32_t)len << 24 | code);
        if (it != uni.end()) return it->second;
        std::string o;
        if (!two) putUtf8(o, winAnsi((uint8_t)code));
        return o;
    }
    double width(uint32_t code) const { auto it = w.find(code); return it != w.end() ? it->second : dw; }
};

void readCmap(const std::string& s, Font& f) {
    Lexer lx((const uint8_t*)s.data(), s.size());
    Obj o;
    while (lx.value(o)) {
        if (o.t == Obj::Op && o.s == "beginbfchar") {
            Obj a, b;
            while (lx.value(a) && !(a.t == Obj::Op && a.s == "endbfchar")) {
                if (!lx.value(b)) break;
                if (a.t == Obj::Str && b.t == Obj::Str && !a.s.empty() && a.s.size() <= 4) {
                    uint32_t c = 0;
                    for (char ch : a.s) c = c << 8 | (uint8_t)ch;
                    f.uni[(uint32_t)a.s.size() << 24 | c] = utf16beToUtf8(b.s);
                }
            }
        } else if (o.t == Obj::Op && o.s == "beginbfrange") {
            Obj a, b, c;
            while (lx.value(a) && !(a.t == Obj::Op && a.s == "endbfrange")) {
                if (!lx.value(b) || !lx.value(c)) break;
                if (a.t != Obj::Str || b.t != Obj::Str || a.s.empty() || a.s.size() > 4) continue;
                uint32_t lo = 0, hi = 0;
                for (char ch : a.s) lo = lo << 8 | (uint8_t)ch;
                for (char ch : b.s) hi = hi << 8 | (uint8_t)ch;
                if (hi < lo || hi - lo > 65535) continue;
                const uint32_t len = (uint32_t)a.s.size() << 24;
                if (c.t == Obj::Arr) {
                    for (uint32_t k = 0; k <= hi - lo && k < c.a.size(); k++) if (c.a[k].t == Obj::Str) f.uni[len | (lo + k)] = utf16beToUtf8(c.a[k].s);
                } else if (c.t == Obj::Str && !c.s.empty()) {
                    for (uint32_t k = 0; k <= hi - lo; k++) {
                        std::string dst = c.s;
                        uint32_t carry = k;   // the last byte(s) count up
                        for (size_t i = dst.size(); i-- > 0 && carry;) { const uint32_t v = (uint8_t)dst[i] + carry; dst[i] = (char)(v & 255); carry = v >> 8; }
                        f.uni[len | (lo + k)] = utf16beToUtf8(dst);
                    }
                }
            }
        }
    }
}

// ------------------------------------------------------------------ pages
struct Run { double y, x, xe, h; std::string text; };
struct M { double a = 1, b = 0, c = 0, d = 1, e = 0, f = 0; };
M mul(const M& p, const M& q) { return {p.a * q.a + p.b * q.c, p.a * q.b + p.b * q.d, p.c * q.a + p.d * q.c, p.c * q.b + p.d * q.d, p.e * q.a + p.f * q.c + q.e, p.e * q.b + p.f * q.d + q.f}; }

class Reader {
public:
    explicit Reader(Doc& doc) : doc_(doc) {}

    void page(const Obj* pg, const Obj* res, std::vector<std::string>& lines) {
        std::string content;
        const Obj* c = doc_.resolve(pg->get("Contents"));
        std::vector<const Obj*> parts;
        if (const Obj* raw = pg->get("Contents")) {
            if (raw->t == Obj::Ref && c && c->t != Obj::Arr) parts.push_back(raw);
            else if (c && c->t == Obj::Arr) for (const Obj& x : c->a) parts.push_back(&x);
        }
        for (const Obj* x : parts) {
            if (x->t != Obj::Ref) continue;
            std::string s;
            if (doc_.stream((int)x->n, s)) { content += s; content += '\n'; }
        }
        std::vector<Run> runs;
        run(content, res, M(), runs, 0);
        layout(runs, lines);
    }

private:
    Doc& doc_;
    std::map<const Obj*, Font> fonts_;

    const Font* font(const Obj* fontObj) {
        const Obj* f = doc_.resolve(fontObj);
        if (!f || f->t != Obj::Dict) return nullptr;
        auto it = fonts_.find(f);
        if (it != fonts_.end()) return &it->second;
        Font& F = fonts_[f];
        const Obj* st = f->get("Subtype");
        F.two = st && st->is("Type0");
        if (const Obj* tu = f->get("ToUnicode")) if (tu->t == Obj::Ref) { std::string s; if (doc_.stream((int)tu->n, s)) readCmap(s, F); }
        auto num = [](const Obj* o, double def) { return o && o->t == Obj::Num ? o->n : def; };
        if (F.two) {
            const Obj* dfs = doc_.resolve(f->get("DescendantFonts"));
            const Obj* df = dfs && dfs->t == Obj::Arr && !dfs->a.empty() ? doc_.resolve(&dfs->a[0]) : nullptr;
            F.dw = df ? num(doc_.resolve(df->get("DW")), 1000) : 1000;
            const Obj* W = df ? doc_.resolve(df->get("W")) : nullptr;
            if (W && W->t == Obj::Arr) {
                for (size_t i = 0; i + 1 < W->a.size();) {
                    const Obj* a = doc_.resolve(&W->a[i]);
                    const Obj* b = doc_.resolve(&W->a[i + 1]);
                    if (!a || a->t != Obj::Num || !b || a->n < 0 || a->n > 1e7) break;
                    if (b->t == Obj::Arr) {
                        for (size_t k = 0; k < b->a.size(); k++) F.w[(uint32_t)a->n + (uint32_t)k] = num(doc_.resolve(&b->a[k]), F.dw);
                        i += 2;
                    } else if (i + 2 < W->a.size()) {
                        const double wv = num(doc_.resolve(&W->a[i + 2]), F.dw);
                        const double hi = std::clamp(num(b, a->n), a->n, a->n + 70000);
                        for (uint32_t k = (uint32_t)a->n; k <= (uint32_t)hi; k++) F.w[k] = wv;
                        i += 3;
                    } else break;
                }
            }
        } else {
            const int first = (int)std::clamp(num(doc_.resolve(f->get("FirstChar")), 0), 0.0, 65535.0);
            const Obj* W = doc_.resolve(f->get("Widths"));
            if (W && W->t == Obj::Arr) for (size_t k = 0; k < W->a.size() && k < 65536; k++) F.w[(uint32_t)(first + (int)k)] = num(doc_.resolve(&W->a[k]), 0);
            const Obj* fd = doc_.resolve(f->get("FontDescriptor"));
            F.dw = fd ? num(doc_.resolve(fd->get("MissingWidth")), 0) : 0;
            if (F.w.empty() && F.dw == 0) F.dw = 500;   // a standard font without widths: about right for placing words
        }
        return &F;
    }

    void run(const std::string& content, const Obj* res, const M& ctm, std::vector<Run>& out, int depth) {
        if (depth > 8) return;
        res = doc_.resolve(res);
        const Obj* fonts = res ? doc_.resolve(res->get("Font")) : nullptr;
        const Obj* xobj = res ? doc_.resolve(res->get("XObject")) : nullptr;
        Lexer lx((const uint8_t*)content.data(), content.size());
        std::vector<Obj> st;
        std::vector<M> stack;
        M cm = ctm, tm, tlm;
        const Font* fnt = nullptr;
        double fs = 1, lead = 0, tc = 0, tw = 0, th = 1;
        auto n = [&](size_t back) { return st.size() >= back && st[st.size() - back].t == Obj::Num ? st[st.size() - back].n : 0.0; };
        Obj o;
        size_t ops = 0;
        while (lx.value(o) && ops++ < 20000000) {
            if (o.t != Obj::Op) { st.push_back(std::move(o)); if (st.size() > 64) st.erase(st.begin()); continue; }
            const std::string& op = o.s;
            if (op == "ID") {   // inline image data up to "EI"
                size_t p = lx.pos;
                for (;;) {
                    p = content.find("EI", p);
                    if (p == std::string::npos) { lx.pos = content.size(); break; }
                    if (p > 0 && isWs((uint8_t)content[p - 1]) && (p + 2 >= content.size() || !isRegular((uint8_t)content[p + 2]))) { lx.pos = p + 2; break; }
                    p += 2;
                }
            } else if (op == "q") stack.push_back(cm);
            else if (op == "Q") { if (!stack.empty()) { cm = stack.back(); stack.pop_back(); } }
            else if (op == "cm" && st.size() >= 6) cm = mul(M{n(6), n(5), n(4), n(3), n(2), n(1)}, cm);
            else if (op == "BT") { tm = tlm = M(); }
            else if (op == "Tf" && st.size() >= 2) {
                fs = n(1);
                const Obj& nm = st[st.size() - 2];
                fnt = fonts && nm.t == Obj::Name ? font(fonts->get(nm.s.c_str())) : nullptr;
            }
            else if (op == "TL") lead = n(1);
            else if (op == "Tc") tc = n(1);
            else if (op == "Tw") tw = n(1);
            else if (op == "Tz") th = n(1) / 100;
            else if ((op == "Td" || op == "TD") && st.size() >= 2) {
                if (op == "TD") lead = -n(1);
                tlm = mul(M{1, 0, 0, 1, n(2), n(1)}, tlm);
                tm = tlm;
            }
            else if (op == "Tm" && st.size() >= 6) { tlm = tm = M{n(6), n(5), n(4), n(3), n(2), n(1)}; }
            else if (op == "T*") { tlm = mul(M{1, 0, 0, 1, 0, -lead}, tlm); tm = tlm; }
            else if ((op == "Tj" || op == "'" || op == "\"" || op == "TJ") && !st.empty()) {
                if (op == "'" || op == "\"") { tlm = mul(M{1, 0, 0, 1, 0, -lead}, tlm); tm = tlm; }
                if (op == "\"" && st.size() >= 3) { tw = n(3); tc = n(2); }
                const Obj& arg = st.back();
                std::vector<const Obj*> parts;
                if (op == "TJ" && arg.t == Obj::Arr) for (const Obj& x : arg.a) parts.push_back(&x);
                else if (arg.t == Obj::Str) parts.push_back(&arg);
                if (fnt) {
                    std::string txt;
                    double x0 = NAN;
                    for (const Obj* p : parts) {
                        if (p->t == Obj::Str) {
                            const int len = fnt->two ? 2 : 1;
                            for (size_t i = 0; i + (size_t)len <= p->s.size(); i += (size_t)len) {
                                const uint32_t code = len == 2 ? ((uint32_t)(uint8_t)p->s[i] << 8 | (uint8_t)p->s[i + 1]) : (uint8_t)p->s[i];
                                if (std::isnan(x0)) x0 = mul(tm, cm).e;
                                txt += fnt->text(code, len);
                                const double adv = fnt->width(code) / 1000.0 * fs + tc + (!fnt->two && code == 32 ? tw : 0);
                                tm = mul(M{1, 0, 0, 1, adv * th, 0}, tm);
                            }
                        } else if (p->t == Obj::Num) {
                            if (p->n < -180) txt += ' ';
                            tm = mul(M{1, 0, 0, 1, -p->n / 1000.0 * fs * th, 0}, tm);
                        }
                    }
                    const M m = mul(tm, cm);
                    if (!std::isnan(x0) && txt.find_first_not_of(" \t") != std::string::npos)
                        out.push_back(Run{m.f, x0, m.e, std::fabs(fs) * std::hypot(m.c, m.d), txt});
                }
            }
            else if (op == "Do" && !st.empty() && st.back().t == Obj::Name && xobj) {
                const Obj* ref = xobj->get(st.back().s.c_str());
                const Obj* x = doc_.resolve(ref);
                const Obj* sub = x ? x->get("Subtype") : nullptr;
                if (ref && ref->t == Obj::Ref && sub && sub->is("Form")) {
                    std::string s;
                    if (doc_.stream((int)ref->n, s)) {
                        M fm;
                        if (const Obj* mx = doc_.resolve(x->get("Matrix"))) if (mx->t == Obj::Arr && mx->a.size() == 6) {
                            double v[6];
                            for (int k = 0; k < 6; k++) v[k] = mx->a[(size_t)k].t == Obj::Num ? mx->a[(size_t)k].n : (k == 0 || k == 3 ? 1 : 0);
                            fm = M{v[0], v[1], v[2], v[3], v[4], v[5]};
                        }
                        const Obj* xr = x->get("Resources");
                        run(s, xr ? xr : res, mul(fm, cm), out, depth + 1);
                    }
                }
            }
            st.clear();
        }
    }

    static void layout(std::vector<Run>& runs, std::vector<std::string>& lines) {
        std::stable_sort(runs.begin(), runs.end(), [](const Run& a, const Run& b) {
            const double ya = std::round(a.y), yb = std::round(b.y);
            return ya != yb ? ya > yb : a.x < b.x;
        });
        std::vector<std::pair<double, std::vector<const Run*>>> rows;
        for (const Run& r : runs) {
            if (!rows.empty() && std::fabs(rows.back().first - r.y) < std::max(2.0, r.h * 0.4)) rows.back().second.push_back(&r);
            else rows.push_back({r.y, {&r}});
        }
        for (auto& row : rows) {
            std::stable_sort(row.second.begin(), row.second.end(), [](const Run* a, const Run* b) { return a->x < b->x; });
            std::string t;
            double end = NAN;
            for (const Run* r : row.second) {
                if (!std::isnan(end) && r->x - end > 0.2 * r->h && !t.empty() && t.back() != ' ' && r->text[0] != ' ') t += ' ';
                t += r->text;
                end = r->xe;
            }
            std::string clean;   // one space between words, none at the ends
            for (char ch : t) {
                const bool sp = ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n';
                if (sp) { if (!clean.empty() && clean.back() != ' ') clean += ' '; }
                else clean += ch;
            }
            while (!clean.empty() && clean.back() == ' ') clean.pop_back();
            if (!clean.empty()) lines.push_back(clean);
        }
    }
};

void walkPages(Doc& doc, const Obj* node, const Obj* res, std::vector<std::pair<const Obj*, const Obj*>>& out, std::set<const Obj*>& seen, int depth, size_t maxPages) {
    node = doc.resolve(node);
    if (!node || node->t != Obj::Dict || depth > 64 || out.size() >= maxPages || !seen.insert(node).second) return;
    if (const Obj* r = node->get("Resources")) res = r;
    const Obj* kids = doc.resolve(node->get("Kids"));
    const Obj* type = node->get("Type");
    if (kids && kids->t == Obj::Arr && !(type && type->is("Page"))) { for (const Obj& k : kids->a) walkPages(doc, &k, res, out, seen, depth + 1, maxPages); return; }
    out.push_back({node, res});
}

} // namespace

bool textLines(const std::string& file, std::vector<std::vector<std::string>>& pages, std::string& err, size_t maxPages) {
    pages.clear();
    Doc doc(file);
    if (!doc.open(err)) return false;
    const Obj* root = doc.resolve(doc.trailer().get("Root"));
    if (!root || root->t != Obj::Dict) { err = "the PDF's document catalogue is missing"; return false; }
    std::vector<std::pair<const Obj*, const Obj*>> list;
    std::set<const Obj*> seen;
    walkPages(doc, root->get("Pages"), nullptr, list, seen, 0, maxPages);
    if (list.empty()) { err = "the PDF has no pages"; return false; }
    Reader rd(doc);
    for (const auto& p : list) {
        pages.emplace_back();
        rd.page(p.first, p.second, pages.back());
    }
    return true;
}

} // namespace dect2::pdf
