// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM test signal: the content of a packet mode data service, MOT objects (ETSI EN 301 234, TS 101 499) in MSC data groups (EN 300 401 clause 5.3.3.1).
// Written from the standards, not from the receiver's MotDecoder.
#include "dect2/drm/drm_gen.h"
#include "dect2/dab/dab.h"
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <utility>
#include "dect2/common/crc.h"
#include "dect2/common/endian.h"
#include "dect2/common/u8file.h"

namespace dect2 {

namespace {
uint32_t crc32(const uint8_t* d, size_t n, uint32_t crc = 0) { return dect2::crc::crc32Update(crc, d, n); }
void put32(std::vector<uint8_t>& v, uint32_t x) { dect2::endian::putBe32(v, x); }
void chunk(std::vector<uint8_t>& png, const char* type, const std::vector<uint8_t>& data) {
    put32(png, (uint32_t)data.size());
    std::vector<uint8_t> td(type, type + 4);
    td.insert(td.end(), data.begin(), data.end());
    png.insert(png.end(), td.begin(), td.end());
    put32(png, crc32(td.data(), td.size()));
}
void pixelRgb(int w, int h, int seed, int x, int y, uint8_t rgb[3]) {
    if (x == 0 || y == 0 || x == w - 1 || y == h - 1) { rgb[0] = rgb[1] = rgb[2] = 255; return; }
    rgb[0] = (uint8_t)((x * 255 / std::max(1, w - 1) + seed * 40) & 255);
    rgb[1] = (uint8_t)(y * 255 / std::max(1, h - 1));
    rgb[2] = (uint8_t)((seed * 83 + (x + y) * 3) & 255);
}

// a parameter of the header extension: 2 bit length class 3 (a length indicator follows), parameter id
void putParam(std::vector<uint8_t>& h, int id, const std::vector<uint8_t>& d) {
    h.push_back((uint8_t)(0xC0 | id));
    if (d.size() < 128) h.push_back((uint8_t)d.size());
    else { h.push_back((uint8_t)(0x80 | (d.size() >> 8))); h.push_back((uint8_t)d.size()); }
    h.insert(h.end(), d.begin(), d.end());
}
std::vector<uint8_t> withCharset(const std::string& s) {   // character set 15 (UTF-8) in the high nibble
    std::vector<uint8_t> v = {0xF0};
    v.insert(v.end(), s.begin(), s.end());
    return v;
}

class MotSource : public DrmDataSource {
public:
    MotSource(const std::vector<DrmMotObject>& objs, int segSize, bool dir, uint16_t firstTid, const std::string& index) : objs_(objs), seg_(std::max(8, segSize)), dir_(dir), tid0_(firstTid), index_(index) { build(); }
    std::vector<uint8_t> nextUnit() override {
        if (units_.empty()) return {};
        const std::vector<uint8_t>& u = units_[pos_];
        pos_ = (pos_ + 1) % units_.size();
        std::vector<uint8_t> g = u;
        // the continuity index of the data groups of a type counts up in the 4 bit field of the second byte (high nibble)
        g[1] = (uint8_t)((cont_ & 15) << 4);
        cont_++;
        const uint16_t c = dab::crc16(g.data(), (int)g.size() - 2);
        g[g.size() - 2] = (uint8_t)(c >> 8); g[g.size() - 1] = (uint8_t)c;
        return g;
    }

private:
    void segments(int type, uint16_t tid, const std::vector<uint8_t>& data) {
        const size_t n = std::max<size_t>(1, (data.size() + (size_t)seg_ - 1) / (size_t)seg_);
        for (size_t i = 0; i < n; i++) {
            const size_t at = i * (size_t)seg_, len = std::min((size_t)seg_, data.size() - std::min(at, data.size()));
            units_.push_back(drmGenMotGroup(type, tid, (int)i, i + 1 == n, 0, data.data() + at, len, 0));
        }
    }
    void build() {
        std::vector<std::vector<uint8_t>> heads;
        for (const DrmMotObject& o : objs_) heads.push_back(drmGenMotHeader(o));
        if (dir_) {
            std::vector<uint8_t> d;
            std::vector<uint8_t> ext;
            if (!index_.empty()) {   // DirectoryIndex: the profile (1: basic) and the name of the page to open first
                std::vector<uint8_t> p = {0x01};
                p.insert(p.end(), index_.begin(), index_.end());
                putParam(ext, 0x22, p);
            }
            size_t total = 13 + ext.size();
            for (const auto& h : heads) total += 2 + h.size();
            put32(d, (uint32_t)total & 0x3FFFFFFF);
            d.push_back((uint8_t)(objs_.size() >> 8)); d.push_back((uint8_t)objs_.size());
            d.push_back(0); d.push_back(0); d.push_back(0);                      // carousel period: not given
            d.push_back((uint8_t)(seg_ >> 8)); d.push_back((uint8_t)seg_);       // rfa and the segment size
            d.push_back((uint8_t)(ext.size() >> 8)); d.push_back((uint8_t)ext.size());   // directory extension
            d.insert(d.end(), ext.begin(), ext.end());
            for (size_t i = 0; i < heads.size(); i++) {
                const uint16_t tid = (uint16_t)(tid0_ + i);
                d.push_back((uint8_t)(tid >> 8)); d.push_back((uint8_t)tid);
                d.insert(d.end(), heads[i].begin(), heads[i].end());
            }
            segments(6, (uint16_t)(tid0_ + 0x100), d);
            for (size_t i = 0; i < objs_.size(); i++) segments(4, (uint16_t)(tid0_ + i), objs_[i].body);
        } else {
            for (size_t i = 0; i < objs_.size(); i++) {
                segments(3, (uint16_t)(tid0_ + i), heads[i]);
                segments(4, (uint16_t)(tid0_ + i), objs_[i].body);
            }
        }
    }
    std::vector<DrmMotObject> objs_;
    int seg_;
    bool dir_;
    uint16_t tid0_;
    std::string index_;
    std::vector<std::vector<uint8_t>> units_;
    size_t pos_ = 0;
    uint32_t cont_ = 0;
};

// The first n bytes of UTF-8 text, never inside a letter; after a space when there is one in the last third
size_t cutAt(const std::string& s, size_t n) {
    if (s.size() <= n) return s.size();
    size_t e = n;
    while (e > 0 && ((uint8_t)s[e] & 0xC0) == 0x80) e--;
    for (size_t i = e; i > e - e / 3; i--) if (s[i - 1] == ' ' || s[i - 1] == '\n') return i;
    return e > 0 ? e : n;
}
std::string trimmed(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && (uint8_t)s[a] <= ' ') a++;
    while (b > a && (uint8_t)s[b - 1] <= ' ') b--;
    return s.substr(a, b - a);
}

// Journaline data units: a JML object in an MSC data group with a 2 byte header (TS 102 979 clauses 5 and 8.1.1)
class JournalineSource : public DrmDataSource {
public:
    struct Page { std::string title, body; };
    JournalineSource(const std::string& name, const std::vector<Page>& pages) {
        std::vector<uint8_t> menu = {0x01};
        text(menu, name);
        for (size_t i = 0; i < pages.size(); i++) {
            const uint16_t id = (uint16_t)(i + 1);
            menu.push_back(0x02); menu.push_back((uint8_t)(id >> 8)); menu.push_back((uint8_t)id);
            text(menu, pages[i].title);
            std::vector<uint8_t> c = {0x01};
            text(c, pages[i].title);
            c.push_back(0x03);
            text(c, pages[i].body);
            c.push_back(0x00);
            pages_.push_back(object(id, 2, c));
        }
        menu.push_back(0x00);
        menu_ = object(0, 1, menu);
    }
    std::vector<uint8_t> nextUnit() override {   // the menu, four pages, the menu again, ...
        std::vector<uint8_t> g = {0x40, (uint8_t)((cont_++ & 15) << 4)};   // CRC flag, data group type 0
        const std::vector<uint8_t>* o = &menu_;
        if (turn_ > 0) { o = &pages_[page_]; page_ = (page_ + 1) % pages_.size(); }
        turn_ = (turn_ + 1) % (1 + (int)std::min<size_t>(4, pages_.size()));
        g.insert(g.end(), o->begin(), o->end());
        const uint16_t c = dab::crc16(g.data(), (int)g.size());
        g.push_back((uint8_t)(c >> 8)); g.push_back((uint8_t)c);
        return g;
    }
private:
    static void text(std::vector<uint8_t>& out, const std::string& s) {   // control bytes are codes of the format: a line end is 0x10, the others are left out
        for (const char ch : s) {
            const uint8_t b = (uint8_t)ch;
            if (b == '\n') out.push_back(0x10);
            else if (b == '\t') out.push_back(' ');
            else if (b >= 0x20) out.push_back(b);
        }
    }
    static std::vector<uint8_t> object(uint16_t id, int type, const std::vector<uint8_t>& content) {
        std::vector<uint8_t> o = {(uint8_t)(id >> 8), (uint8_t)id, (uint8_t)(type << 5)};
        o.insert(o.end(), content.begin(), content.end());
        return o;
    }
    std::vector<uint8_t> menu_;
    std::vector<std::vector<uint8_t>> pages_;
    size_t page_ = 0;
    int turn_ = 0;
    uint32_t cont_ = 0;
};

bool readUpTo(const std::filesystem::path& p, size_t most, std::vector<uint8_t>& out) {   // false: not readable, empty, or more than `most` bytes
    std::ifstream in(p, std::ios::binary);
    if (!in) return false;
    out.resize(most + 1);
    in.read(reinterpret_cast<char*>(out.data()), (std::streamsize)out.size());
    out.resize((size_t)in.gcount());
    return !out.empty() && out.size() <= most;
}
std::string utf8(const std::filesystem::path& p) { const auto s = p.generic_u8string(); return std::string(s.begin(), s.end()); }
std::string lowerExt(const std::filesystem::path& p) {
    std::string e = utf8(p.extension());
    for (char& c : e) c = (char)std::tolower((unsigned char)c);
    return e;
}
constexpr size_t kSlideMost = 50 * 1024, kSitePageMost = 100 * 1024, kSiteMost = 400 * 1024;
constexpr size_t kSlidesMost = 32, kSiteFilesMost = 64;

bool slideOf(const std::filesystem::path& p, DrmMotObject& o) {
    std::vector<uint8_t> b;
    if (!readUpTo(p, kSlideMost, b)) return false;
    const bool png = b.size() > 8 && b[0] == 0x89 && b[1] == 'P' && b[2] == 'N' && b[3] == 'G';
    const bool jpeg = b.size() > 3 && b[0] == 0xFF && b[1] == 0xD8 && b[2] == 0xFF;
    if (!png && !jpeg) return false;
    o.name = utf8(p.filename());
    o.contentType = 2; o.subtype = png ? 3 : 1;
    o.hasTrigger = true;   // show it as soon as it is there
    o.body = std::move(b);
    return true;
}
bool siteFileOf(const std::filesystem::path& p, const std::string& name, DrmMotObject& o) {
    const std::string e = lowerExt(p);
    int type = -1, sub = 0;
    if (e == ".html" || e == ".htm") { type = 1; sub = 2; }
    else if (e == ".txt" || e == ".css") { type = 1; sub = 0; }
    else if (e == ".gif") { type = 2; sub = 0; }
    else if (e == ".jpg" || e == ".jpeg") { type = 2; sub = 1; }
    else if (e == ".png") { type = 2; sub = 3; }
    if (type < 0) return false;
    std::vector<uint8_t> b;
    if (!readUpTo(p, kSitePageMost, b)) return false;
    o.name = name; o.contentType = type; o.subtype = sub; o.body = std::move(b);
    return true;
}
} // namespace

std::vector<std::string> drmTextMessages(const std::string& text) {
    std::vector<std::string> out;
    size_t at = 0;
    while (at <= text.size()) {
        size_t e = text.find_first_of("|\r\n", at);
        if (e == std::string::npos) e = text.size();
        std::string m = trimmed(text.substr(at, e - at));
        while (!m.empty()) {
            const size_t n = cutAt(m, 128);
            out.push_back(trimmed(m.substr(0, n)));
            m = trimmed(m.substr(n));
        }
        at = e + 1;
    }
    return out;
}

std::shared_ptr<DrmDataSource> makeDrmJournalineSource(const std::string& text) {
    constexpr size_t kBody = 3500, kTitle = 100, kPages = 100, kMenu = 3900;   // an object is at most 4092 bytes
    std::vector<std::string> lines;
    for (size_t at = text.compare(0, 3, "\xEF\xBB\xBF") == 0 ? 3 : 0; at < text.size();) {
        size_t e = text.find('\n', at);
        if (e == std::string::npos) e = text.size();
        std::string l = text.substr(at, e - at);
        while (!l.empty() && (l.back() == '\r' || l.back() == ' ')) l.pop_back();
        lines.push_back(l);
        at = e + 1;
    }
    auto title = [&](const std::string& s) { const std::string t = trimmed(s); return trimmed(t.substr(0, cutAt(t, kTitle))); };
    std::string name;
    std::vector<JournalineSource::Page> raw;
    const bool marked = std::any_of(lines.begin(), lines.end(), [](const std::string& l) { return !l.empty() && l[0] == '#'; });
    for (const std::string& l : lines) {
        if (!l.empty() && l[0] == '#') { raw.push_back({title(l.substr(l.find_first_not_of('#') == std::string::npos ? l.size() : l.find_first_not_of('#'))), ""}); continue; }
        if (name.empty() && raw.empty()) { name = title(l); if (!marked && !name.empty()) raw.push_back({name, ""}); continue; }
        if (!raw.empty()) raw.back().body += l + "\n";
    }
    if (name.empty()) name = "News";
    std::vector<JournalineSource::Page> pages;
    size_t menu = name.size() + 5;
    for (const auto& p : raw) {
        std::string rest = trimmed(p.body);
        int part = 1;
        do {
            const size_t n = cutAt(rest, kBody);
            std::string t = p.title.empty() ? "Page " + std::to_string(pages.size() + 1) : p.title;
            if (part > 1) t += " (" + std::to_string(part) + ")";
            menu += t.size() + 3;
            if (pages.size() >= kPages || menu > kMenu) break;
            pages.push_back({t, trimmed(rest.substr(0, n))});
            rest = trimmed(rest.substr(n));
            part++;
        } while (!rest.empty());
    }
    if (pages.empty()) return nullptr;
    return std::make_shared<JournalineSource>(name, pages);
}

std::shared_ptr<DrmDataSource> makeDrmFileSource(const std::string& path, int& app, std::string& err) {
    namespace fs = std::filesystem;
    err.clear();
    const fs::path p = u8file(path);
    std::error_code ec;
    const bool dir = fs::is_directory(p, ec);
    if (!dir && lowerExt(p) == ".txt") {
        std::vector<uint8_t> b;
        app = 0x44A;
        auto s = readUpTo(p, 256 * 1024, b) ? makeDrmJournalineSource(std::string(b.begin(), b.end())) : nullptr;
        if (!s) err = "The news pages must be a text file of at most 256 kB with something in it: they are not sent.";
        return s;
    }
    const std::string ext = lowerExt(p);
    fs::path site = dir ? p / "index.html" : (ext == ".html" || ext == ".htm") ? p : fs::path();
    if (dir && !fs::exists(site, ec)) site = p / "index.htm";
    if (!site.empty() && fs::exists(site, ec)) {   // the page and what is beside and below it
        const fs::path root = site.parent_path();
        app = 0x003;
        std::vector<fs::path> files;
        fs::recursive_directory_iterator it(root, fs::directory_options::skip_permission_denied, ec), end;
        for (size_t seen = 0; !ec && it != end && seen < 2000; it.increment(ec), seen++) {
            std::error_code e2;
            if (it->is_regular_file(e2) && it->path() != site) files.push_back(it->path());
        }
        std::sort(files.begin(), files.end());
        files.insert(files.begin(), site);
        std::vector<DrmMotObject> objs;
        size_t total = 0, left = 0;
        for (const fs::path& f : files) {
            DrmMotObject o;
            if (objs.size() >= kSiteFilesMost || !siteFileOf(f, utf8(f.lexically_relative(root)), o) || total + o.body.size() > kSiteMost) { left++; continue; }
            total += o.body.size();
            objs.push_back(std::move(o));
        }
        if (objs.empty() || objs[0].name != utf8(site.filename())) { err = "The first page of the website must be at most 100 kB: the website is not sent."; return nullptr; }
        if (left) err = std::to_string(left) + " files of the website's folder are not sent (only web pages, text and pictures of at most 100 kB each, 400 kB in all).";
        return makeDrmMotSource(objs, 1024, true, 1, objs[0].name);
    }
    app = 0x002;
    std::vector<fs::path> files;
    if (dir) {
        fs::directory_iterator it(p, fs::directory_options::skip_permission_denied, ec), end;
        for (size_t seen = 0; !ec && it != end && seen < 5000; it.increment(ec), seen++) {
            const std::string e = lowerExt(it->path());
            if (e == ".png" || e == ".jpg" || e == ".jpeg") files.push_back(it->path());
        }
        std::sort(files.begin(), files.end());
    } else files.push_back(p);
    std::vector<DrmMotObject> objs;
    size_t left = 0;
    for (const fs::path& f : files) {
        DrmMotObject o;
        if (objs.size() < kSlidesMost && slideOf(f, o)) objs.push_back(std::move(o)); else left++;
    }
    if (objs.empty()) {
        err = dir ? "The folder has no index.html and no JPEG or PNG picture of at most 50 kB: no data service is sent."
                  : "The slide show picture must be a JPEG or PNG of at most 50 kB: no slide show is sent.";
        return nullptr;
    }
    if (left) err = std::to_string(left) + " pictures of the folder are not sent (JPEG or PNG of at most 50 kB each, 32 at most).";
    return makeDrmMotSource(objs, 1024, false);
}

// ---------------------------------------------------------------- programme guide (TS 102 371) and TPEG

namespace {
void element(std::vector<uint8_t>& out, uint8_t tag, const std::vector<uint8_t>& body) {   // tag, length (0xFE: 16 bits, 0xFF: 24 bits follow), content
    out.push_back(tag);
    const size_t n = body.size();
    if (n < 0xFE) out.push_back((uint8_t)n);
    else if (n < 0x10000) { out.push_back(0xFE); out.push_back((uint8_t)(n >> 8)); out.push_back((uint8_t)n); }
    else { out.push_back(0xFF); out.push_back((uint8_t)(n >> 16)); out.push_back((uint8_t)(n >> 8)); out.push_back((uint8_t)n); }
    out.insert(out.end(), body.begin(), body.end());
}
void textElement(std::vector<uint8_t>& out, uint8_t tag, const std::string& s) {
    std::vector<uint8_t> cdata, b;   // bytes below 0x20 stand for tokens
    for (const char ch : s) cdata.push_back((uint8_t)ch < 0x20 ? (uint8_t)' ' : (uint8_t)ch);
    element(b, 0x01, cdata);
    element(out, tag, b);
}
void nameElement(std::vector<uint8_t>& out, const std::string& s) {   // mediumName holds 16 characters, longName 128
    if (s.size() <= 16) textElement(out, 0x11, s); else textElement(out, 0x12, s.substr(0, cutAt(s, 128)));
}
std::vector<uint8_t> idAttr(uint32_t sid) { return {0x80, 3, (uint8_t)(sid >> 16), (uint8_t)(sid >> 8), (uint8_t)sid}; }

class TpegSource : public DrmDataSource {
public:
    explicit TpegSource(std::vector<std::vector<uint8_t>> pieces) : p_(std::move(pieces)) {}
    std::vector<uint8_t> nextUnit() override {
        std::vector<uint8_t> g = {0x40, (uint8_t)((cont_++ & 15) << 4)};   // CRC flag, data group type 0
        g.insert(g.end(), p_[at_].begin(), p_[at_].end());
        at_ = (at_ + 1) % p_.size();
        const uint16_t c = dab::crc16(g.data(), (int)g.size());
        g.push_back((uint8_t)(c >> 8)); g.push_back((uint8_t)c);
        return g;
    }
private:
    std::vector<std::vector<uint8_t>> p_;
    size_t at_ = 0;
    uint32_t cont_ = 0;
};
} // namespace

std::vector<DrmGuideProgramme> drmParseGuide(const std::string& text, int mjdToday, std::vector<int>& bad) {
    std::vector<DrmGuideProgramme> out;
    bad.clear();
    int day = mjdToday, line = 0;
    for (size_t at = 0; at < text.size();) {
        size_t e = text.find('\n', at);
        if (e == std::string::npos) e = text.size();
        const std::string l = trimmed(text.substr(at, e - at));
        at = e + 1; line++;
        if (l.empty()) continue;
        int y = 0, mo = 0, d = 0, h = 0, m = 0, len = 0, used = 0;
        if (std::sscanf(l.c_str(), "%4d-%2d-%2d%n", &y, &mo, &d, &used) == 3 && (size_t)used == l.size() && y >= 2000 && mo >= 1 && mo <= 12 && d >= 1 && d <= 31) { day = drm::dateToMjd(y, mo, d); continue; }
        used = 0;
        if (std::sscanf(l.c_str(), "%2d:%2d %5d %n", &h, &m, &len, &used) != 3 || !used || h < 0 || h > 23 || m < 0 || m > 59 || len < 1 || len > 1092) { bad.push_back(line); continue; }
        const std::string rest = l.substr((size_t)used);   // 1092 minutes: the length is sent as 16 bits of seconds
        const size_t bar = rest.find('|');
        DrmGuideProgramme p;
        p.mjd = day; p.startMin = h * 60 + m; p.durationMin = len;
        p.title = trimmed(rest.substr(0, bar));
        if (bar != std::string::npos) p.description = trimmed(rest.substr(bar + 1));
        if (p.title.empty()) bad.push_back(line); else out.push_back(std::move(p));
    }
    return out;
}

std::shared_ptr<DrmDataSource> makeDrmEpgSource(const std::vector<DrmGuideService>& services) {
    std::vector<uint8_t> ensemble;
    std::vector<DrmMotObject> objs(1);
    uint32_t n = 0;   // the short id of a programme: a receiver tells programmes apart by it, so no two services share one
    for (const DrmGuideService& s : services) {
        std::vector<uint8_t> sv, scope, schedule, id = idAttr(s.serviceId);
        element(sv, 0x29, id);
        nameElement(sv, s.name);
        element(ensemble, 0x28, sv);
        if (s.programmes.empty()) continue;
        element(scope, 0x25, id);
        element(schedule, 0x24, scope);
        for (const DrmGuideProgramme& p : s.programmes) {
            std::vector<uint8_t> pr, time, loc, desc;
            n++;
            pr = {0x81, 3, (uint8_t)(n >> 16), (uint8_t)(n >> 8), (uint8_t)n};   // shortId
            nameElement(pr, p.title);
            const uint32_t t = ((uint32_t)p.mjd & 0x1FFFF) << 14 | (uint32_t)(p.startMin / 60) << 6 | (uint32_t)(p.startMin % 60);
            const int sec = p.durationMin * 60;
            time = {0x80, 4, (uint8_t)(t >> 24), (uint8_t)(t >> 16), (uint8_t)(t >> 8), (uint8_t)t, 0x81, 2, (uint8_t)(sec >> 8), (uint8_t)sec};
            element(loc, 0x2C, time);
            element(pr, 0x19, loc);
            if (!p.description.empty()) { textElement(desc, 0x1A, p.description.substr(0, cutAt(p.description, 180))); element(pr, 0x13, desc); }
            element(schedule, 0x1C, pr);
        }
        std::vector<uint8_t> epg;
        element(epg, 0x21, schedule);
        DrmMotObject o;
        char name[24];
        std::snprintf(name, sizeof name, "%06x.EHB", (unsigned)(s.serviceId & 0xFFFFFF));
        o.name = name; o.contentType = 7; o.subtype = 1;
        element(o.body, 0x02, epg);
        objs.push_back(std::move(o));
    }
    if (objs.size() < 2) return nullptr;
    std::vector<uint8_t> si;
    element(si, 0x26, ensemble);
    objs[0].name = "service.EIB"; objs[0].contentType = 7; objs[0].subtype = 0;
    element(objs[0].body, 0x03, si);
    return makeDrmMotSource(objs, 1024, true);
}

std::shared_ptr<DrmDataSource> makeDrmTpegSource(const std::vector<uint8_t>& b) {
    constexpr size_t kPiece = 1024, kMost = 8000;   // a data unit holds at most 8191 bytes
    if (b.empty()) return nullptr;
    std::vector<std::vector<uint8_t>> pieces;
    bool frames = true;
    for (size_t i = 0; i < b.size() && frames;) {
        const size_t n = i + 7 <= b.size() && b[i] == 0xFF && b[i + 1] == 0x0F ? 7 + ((size_t)b[i + 2] << 8 | b[i + 3]) : 0;
        if (!n || n > kMost || i + n > b.size()) { frames = false; break; }
        if (pieces.empty() || pieces.back().size() + n > kPiece) pieces.emplace_back();
        pieces.back().insert(pieces.back().end(), b.begin() + (ptrdiff_t)i, b.begin() + (ptrdiff_t)(i + n));
        i += n;
    }
    if (!frames) {
        pieces.clear();
        for (size_t i = 0; i < b.size(); i += kPiece) pieces.emplace_back(b.begin() + (ptrdiff_t)i, b.begin() + (ptrdiff_t)std::min(b.size(), i + kPiece));
    }
    return std::make_shared<TpegSource>(std::move(pieces));
}
std::shared_ptr<DrmDataSource> makeDrmTpegFileSource(const std::string& path, std::string& err) {
    std::vector<uint8_t> b;
    err.clear();
    auto s = readUpTo(u8file(path), 1024 * 1024, b) ? makeDrmTpegSource(b) : nullptr;
    if (!s) err = "The TPEG file must have something in it and be at most 1 MB: it is not sent.";
    return s;
}

std::vector<uint8_t> drmGenPng(int w, int h, int seed) {
    std::vector<uint8_t> png = {137, 80, 78, 71, 13, 10, 26, 10};
    std::vector<uint8_t> ihdr;
    put32(ihdr, (uint32_t)w); put32(ihdr, (uint32_t)h);
    for (uint8_t b : {8, 2, 0, 0, 0}) ihdr.push_back(b);                       // 8 bit RGB
    chunk(png, "IHDR", ihdr);
    std::vector<uint8_t> raw;
    for (int y = 0; y < h; y++) { raw.push_back(0); for (int x = 0; x < w; x++) { uint8_t c[3]; pixelRgb(w, h, seed, x, y, c); raw.insert(raw.end(), c, c + 3); } }
    std::vector<uint8_t> z = {0x78, 0x01, 0x01, (uint8_t)(raw.size() & 0xFF), (uint8_t)(raw.size() >> 8), (uint8_t)(~raw.size() & 0xFF), (uint8_t)((~raw.size() >> 8) & 0xFF)};
    z.insert(z.end(), raw.begin(), raw.end());                                  // one stored deflate block (the picture is small)
    uint32_t a = 1, b = 0;
    for (uint8_t v : raw) { a = (a + v) % 65521; b = (b + a) % 65521; }
    put32(z, b << 16 | a);
    chunk(png, "IDAT", z);
    chunk(png, "IEND", {});
    return png;
}

void drmGenPngPixels(int w, int h, int seed, std::vector<uint8_t>& rgba) {
    rgba.assign((size_t)w * (size_t)h * 4, 255);
    for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) pixelRgb(w, h, seed, x, y, &rgba[((size_t)y * (size_t)w + (size_t)x) * 4]);
}

std::vector<uint8_t> drmGenMotHeader(const DrmMotObject& o) {
    std::vector<uint8_t> ext;
    {   // ContentName: character set 15 (UTF-8) in the high nibble, then the text
        putParam(ext, 0x0C, withCharset(o.name));
    }
    if (!o.caption.empty()) putParam(ext, 0x17, withCharset(o.caption));
    if (o.hasTrigger) {
        // TriggerTime: validity flag, MJD (17 bits), LSI, confidence, UTC flag 0, hours (5), minutes (6); validity 0 = now
        uint32_t v = 0;
        if (o.trigMjd) v = (1u << 31) | ((uint32_t)o.trigMjd << 14) | ((uint32_t)o.trigHour << 6) | (uint32_t)o.trigMinute;
        ext.push_back((uint8_t)(0x80 | 0x05));                                  // length class 2: 4 bytes
        put32(ext, v);
    }
    if (o.categoryId >= 0) putParam(ext, 0x25, {(uint8_t)o.categoryId, (uint8_t)std::max(0, o.slideId)});
    if (!o.category.empty()) putParam(ext, 0x26, std::vector<uint8_t>(o.category.begin(), o.category.end()));
    if (!o.clickUrl.empty()) putParam(ext, 0x27, std::vector<uint8_t>(o.clickUrl.begin(), o.clickUrl.end()));
    const size_t hsize = 7 + ext.size();
    std::vector<uint8_t> h(7, 0);
    const size_t bs = o.body.size();
    h[0] = (uint8_t)(bs >> 20); h[1] = (uint8_t)(bs >> 12); h[2] = (uint8_t)(bs >> 4);
    h[3] = (uint8_t)(((bs & 15) << 4) | (hsize >> 9)); h[4] = (uint8_t)(hsize >> 1);
    h[5] = (uint8_t)(((hsize & 1) << 7) | ((o.contentType & 0x3F) << 1) | ((o.subtype >> 8) & 1));
    h[6] = (uint8_t)o.subtype;
    h.insert(h.end(), ext.begin(), ext.end());
    return h;
}

std::vector<uint8_t> drmGenMotGroup(int type, uint16_t tid, int segNo, bool last, int repetition, const uint8_t* seg, size_t n, int continuity) {
    // header: extension flag 0, CRC flag 1, segment flag 1, user access flag 1, data group type; continuity index and repetition index
    std::vector<uint8_t> g = {(uint8_t)(0x40 | 0x20 | 0x10 | type), (uint8_t)(((continuity & 15) << 4) | (repetition & 15))};
    g.push_back((uint8_t)((last ? 0x80 : 0) | ((segNo >> 8) & 0x7F))); g.push_back((uint8_t)segNo);   // segment field
    g.push_back(0x12); g.push_back((uint8_t)(tid >> 8)); g.push_back((uint8_t)tid);                  // user access field: transport id, length 2
    g.push_back((uint8_t)(n >> 8) & 0x1F); g.push_back((uint8_t)n);                                  // MOT segmentation header: repetition count 0, segment size
    g.insert(g.end(), seg, seg + n);
    const uint16_t c = dab::crc16(g.data(), (int)g.size());
    g.push_back((uint8_t)(c >> 8)); g.push_back((uint8_t)c);
    return g;
}

std::shared_ptr<DrmDataSource> makeDrmMotSource(const std::vector<DrmMotObject>& objects, int segSize, bool directoryMode, uint16_t firstTid,
                                                const std::string& directoryIndex) {
    return std::make_shared<MotSource>(objects, segSize, directoryMode, firstTid, directoryIndex);
}

} // namespace dect2
