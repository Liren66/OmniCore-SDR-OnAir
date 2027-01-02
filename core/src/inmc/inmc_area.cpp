// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/inmc/inmc_area.h"
#include "dect2/common/str.h"
#include <cctype>
#include <cstdlib>
#include <cstring>

namespace dect2 {
namespace inmc {

namespace {

constexpr size_t kMaxText = 16384, kMaxPoints = 64, kMaxAreas = 32;

bool digit(char c) { return std::isdigit((unsigned char)c) != 0; }
bool alpha(char c) { return std::isalpha((unsigned char)c) != 0; }
bool space(char c) { return c == ' ' || c == '\r' || c == '\n' || c == '\t'; }

struct Cur {
    const std::string& u;
    size_t i;
    char at(size_t k = 0) const { return i + k < u.size() ? u[i + k] : '\0'; }
    bool word(const char* w) {   // eats w when it is here and no letter follows
        const size_t n = std::strlen(w);
        if (u.compare(i, n, w) != 0 || alpha(at(n))) return false;
        i += n;
        return true;
    }
    void blanks(int max) { while (max-- > 0 && space(at())) i++; }
};

// the hemisphere after (or before) a number: 1 north/east, -1 south/west, 0 none
int hemi(Cur& c, bool lon) {
    if (c.word(lon ? "EAST" : "NORTH") || c.word(lon ? "E" : "N")) return 1;
    if (c.word(lon ? "WEST" : "SOUTH") || c.word(lon ? "W" : "S")) return -1;
    return 0;
}

// The digits of one angle: "34", "34.5", "3412.5", "341230", "34-12.5", "34 12 30". minutes: whether it had any.
bool number(Cur& c, bool lon, double& deg, bool& minutes) {
    double v[3] = {};
    int len[3] = {}, n = 0;
    bool frac = false;
    char sep = 0;
    while (n < 3 && !frac) {
        const size_t s = c.i;
        while (digit(c.at()) && c.i - s < 8) c.i++;
        len[n] = (int)(c.i - s);
        if (!len[n] || len[n] > 7) return false;
        if (c.at() == '.' && digit(c.at(1))) {
            frac = true;
            c.i++;
            while (digit(c.at()) && c.i - s < 16) c.i++;
        }
        v[n++] = std::atof(c.u.substr(s, c.i - s).c_str());
        const char x = c.at();
        if (frac || (x != '-' && x != ' ') || !digit(c.at(1)) || (sep && x != sep)) break;
        sep = x;
        c.i++;
    }
    const int maxDeg = lon ? 3 : 2;
    double d, m = 0, sec = 0;
    if (n == 1 && len[0] <= maxDeg) d = v[0];
    else if (n == 1 && (len[0] == maxDeg + 2 || (lon && len[0] == 4))) { d = (int)v[0] / 100; m = v[0] - d * 100; }        // ddmm, dddmm
    else if (n == 1 && !frac && (len[0] == maxDeg + 4 || (lon && len[0] == 6))) { const int x = (int)v[0]; d = x / 10000; m = x / 100 % 100; sec = x % 100; }
    else if (n > 1 && len[0] <= maxDeg && len[1] == 2 && (n < 3 || len[2] == 2) && (sep != ' ' || len[0] >= 2)) { d = v[0]; m = v[1]; sec = n > 2 ? v[2] : 0; }
    else return false;
    minutes = n > 1 || len[0] > maxDeg;
    if (m >= 60 || sec >= 60) return false;
    deg = d + m / 60 + sec / 3600;
    return deg <= (lon ? 180 : 90);
}

// one latitude or longitude, with its hemisphere after it ("34-12N") or before it ("N34-12")
bool angle(Cur& c, bool lon, double& out) {
    const bool prefix = alpha(c.at());
    int h = 0;
    if (prefix) {
        const char x = c.at();
        if (!(lon ? x == 'E' || x == 'W' : x == 'N' || x == 'S') || !(digit(c.at(1)) || (c.at(1) == ' ' && digit(c.at(2))))) return false;
        h = x == 'N' || x == 'E' ? 1 : -1;
        c.i++;
        c.blanks(1);
    }
    const size_t s = c.i;
    double deg;
    bool minutes;
    if (!number(c, lon, deg, minutes)) return false;
    if (prefix) {
        if (!minutes) return false;   // "WIND N 5 E 6" is no position
    } else {
        if (!minutes && lon && c.i - s < 3) return false;   // whole degrees are written with three digits of longitude
        c.blanks(1);
        h = hemi(c, lon);
        if (!h) return false;
    }
    out = h * deg;
    return true;
}

bool position(const std::string& u, size_t& i, InmcPoint& p) {
    Cur c{u, i};
    if (!angle(c, false, p.lat)) return false;
    for (int k = 0; k < 8; k++) {   // what may stand between the two
        const char x = c.at();
        if (space(x) || x == ',' || x == '/' || x == '-' || x == ':' || x == '.') c.i++;
        else if (!(c.word("AND") || c.word("LONGITUDE") || c.word("LONG") || c.word("LON"))) break;
    }
    if (!angle(c, true, p.lon)) return false;
    i = c.i;
    return true;
}

// "5 MILES", "500M", "2.5 NM", "10 KM" at c, in nautical miles; 0 when it is none
double distance(Cur& c) {
    const size_t s = c.i;
    while (digit(c.at()) || (c.at() == '.' && digit(c.at(1)))) c.i++;
    if (c.i == s || c.i - s > 6) return 0;
    const double v = std::atof(c.u.substr(s, c.i - s).c_str());
    c.blanks(2);
    if (c.word("NAUTICAL MILES") || c.word("NAUTICAL MILE") || c.word("MILES") || c.word("MILE") || c.word("NMI") || c.word("NM")) return v;
    if (c.word("KILOMETRES") || c.word("KILOMETERS") || c.word("KMS") || c.word("KM")) return v / 1.852;
    if (c.word("METRES") || c.word("METERS") || c.word("M")) return v / 1852;
    return 0;
}

// a radius phrase at i: "WITHIN 5 MILES OF", "WITHIN A RADIUS OF 5 NM", "RADIUS 5 NM", "5 MILE RADIUS"
double radiusAt(const std::string& u, size_t& i) {
    Cur c{u, i};
    double r = 0;
    const auto skip = [&c](const char* w) { c.blanks(3); const bool got = c.word(w); c.blanks(3); return got; };
    if (c.word("WITHIN")) {
        skip("A"); skip("RADIUS"); skip("OF");
        r = distance(c);
        const bool rad = skip("RADIUS");
        if (!skip("OF") && !rad) r = 0;
    } else if (c.word("RADIUS")) {
        skip("OF");
        r = distance(c);
    } else if (digit(c.at())) {
        r = distance(c);
        if (!skip("RADIUS")) r = 0;
    }
    if (r <= 0 || r > 2000) return 0;
    i = c.i;
    return r;
}

// "WITHIN 5 MILES OF ..." and "RADIUS 5 MILES OF/AROUND ..." speak of what follows
bool pointsForward(const std::string& u, size_t i, size_t e) {
    Cur c{u, e};
    c.blanks(3);
    return u.compare(i, 6, "WITHIN") == 0 || c.word("OF") || c.word("AROUND") || c.word("FROM") || c.word("CENTRED") || c.word("CENTERED");
}

// the written C-code at i, whole: the number of characters, 0 when there is none
size_t codeAt(const std::string& u, size_t i, InmcArea& a) {
    size_t e = i;
    while (e < u.size() && std::isalnum((unsigned char)u[e]) && e - i <= 12) e++;
    return (e - i == 10 || e - i == 12) && areaFromAddressCode(u.substr(i, e - i), a) ? e - i : 0;
}

}  // namespace

bool areaFromAddressCode(const std::string& code, InmcArea& out) {
    if (code.size() != 10 && code.size() != 12) return false;
    const std::string u = str::upper(code);
    for (size_t k = 0; k < u.size(); k++)
        if (k == 2 ? u[k] != 'N' && u[k] != 'S' : k == 6 ? u[k] != 'E' && u[k] != 'W' : !digit(u[k])) return false;
    const auto num = [&u](size_t at, size_t n) { return std::atoi(u.substr(at, n).c_str()); };
    const int lat = num(0, 2), lon = num(3, 3);
    if (lat > 90 || lon > 180) return false;
    InmcArea a;
    a.points.push_back({u[2] == 'N' ? (double)lat : -(double)lat, u[6] == 'E' ? (double)lon : -(double)lon});
    if (u.size() == 10) {
        a.kind = 2;
        a.radiusNm = num(7, 3);
        if (a.radiusNm <= 0) return false;
    } else {
        a.kind = 3;
        a.northDeg = num(7, 2);
        a.eastDeg = num(9, 3);
        if (a.northDeg <= 0 || a.eastDeg <= 0 || a.eastDeg > 360 || a.points[0].lat + a.northDeg > 90) return false;
    }
    out = a;
    return true;
}

std::vector<InmcArea> areasFromText(const std::string& text) {
    const std::string u = str::upper(text.size() > kMaxText ? text.substr(0, kMaxText) : text);
    std::vector<InmcArea> out;
    std::vector<InmcPoint> ring;     // the corners of the polygon being read
    size_t points = 0, last = 0;     // last: end of the last position
    bool bounded = false;            // inside a "BOUNDED BY" list
    double radius = 0;               // of a phrase waiting for its positions
    size_t radiusEnd = 0;
    bool radiusUsed = false;

    const auto add = [&out](int kind, const InmcPoint& p) {
        InmcArea a;
        a.kind = kind;
        a.points.push_back(p);
        out.push_back(a);
    };
    const auto close = [&] {
        if (ring.size() > 3 && ring.front().lat == ring.back().lat && ring.front().lon == ring.back().lon) ring.pop_back();
        if (ring.size() >= 3 && out.size() < kMaxAreas) { InmcArea a; a.kind = 4; a.points = ring; out.push_back(a); }
        else for (const auto& p : ring) if (out.size() < kMaxAreas) add(1, p);
        ring.clear();
        bounded = false;
    };

    for (size_t i = 0; i < u.size() && points < kMaxPoints && out.size() < kMaxAreas;) {
        const char x = u[i];
        const bool start = i == 0 || (!std::isalnum((unsigned char)u[i - 1]) && u[i - 1] != '.' && !(u[i - 1] == '-' && i > 1 && digit(u[i - 2])));   // not the middle of "34-12"
        if (!start || !std::isalnum((unsigned char)x)) { i++; continue; }
        InmcArea code;
        if (const size_t n = codeAt(u, i, code)) { out.push_back(code); points++; i += n; continue; }
        if (u.compare(i, 10, "BOUNDED BY") == 0 || u.compare(i, 12, "AREA JOINING") == 0 || u.compare(i, 16, "AREA ENCLOSED BY") == 0) {
            close();
            bounded = true;
            last = i + 16;
            radius = 0;
            i += 10;
            continue;
        }
        if (u.compare(i, 5, "TRACK") == 0 || u.compare(i, 4, "LINE") == 0) radius = 0;   // a distance from a line is not a circle
        size_t e = i;
        if (const double r = radiusAt(u, e)) {
            // a phrase just after a lone position belongs to it, one before positions to them
            const bool after = !bounded && last && i - last < 30 && !out.empty() && out.back().kind == 1 && !pointsForward(u, i, e);
            if (after) { out.back().kind = 2; out.back().radiusNm = r; }
            else { radius = r; radiusEnd = e; radiusUsed = false; }
            i = e;
            continue;
        }
        InmcPoint p;
        e = i;
        if ((digit(x) || x == 'N' || x == 'S') && position(u, e, p)) {
            points++;
            if (bounded) {
                if (!ring.empty() && i - last > 40) { close(); add(1, p); }
                else if (ring.empty() && i > last + 80) { bounded = false; add(1, p); }
                else ring.push_back(p);
            } else if (radius > 0 && i - (radiusUsed ? last : radiusEnd) < (radiusUsed ? 24u : 80u)) {
                add(2, p);
                out.back().radiusNm = radius;
                radiusUsed = true;
            } else {
                add(1, p);
                radius = 0;
            }
            last = e;
            i = e;
            continue;
        }
        while (i < u.size() && std::isalnum((unsigned char)u[i])) i++;   // no position here: on to the next word
    }
    close();
    return out;
}

}  // namespace inmc
}  // namespace dect2
