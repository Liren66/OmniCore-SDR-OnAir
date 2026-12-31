// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The DMR call log as CSV: the row of one call, the queue of finished calls (filled by the receivers, emptied by the interface) and the daily file.
#pragma once
#include "dect2/common/msg_log.h"
#include "dect2/dmr/dmr_tel.h"
#include <algorithm>
#include <cstdlib>
#include <deque>
#include <mutex>

namespace dect2::dmrcsv {

inline const std::vector<std::string>& columns() {
    static const std::vector<std::string> c = {"time_utc", "time", "frequency_mhz", "colour_code", "slot", "type", "talkgroup_id", "source_id", "talker_alias",
        "duration_s", "ber_percent", "system", "encrypted", "source", "target", "note", "start_s", "voice_frames", "fec_errors", "flags"};
    return c;
}

inline const char* kindName(int k) {
    static const char* n[5] = {"Group voice", "Private voice", "All call", "Data", "Control"};
    return k >= 0 && k < 5 ? n[k] : "?";
}

// Text that came over the air or from a user's list: one line, and nothing a spreadsheet would run as a formula
inline std::string safeText(const std::string& s) {
    std::string o = msglog::oneLine(s);
    if (!o.empty() && (o[0] == '=' || o[0] == '+' || o[0] == '-' || o[0] == '@')) o.insert(o.begin(), '\'');
    return o;
}

inline std::string fixed(double v, int dec) {   // '.' whatever the locale
    char b[40];
    snprintf(b, sizeof b, "%.*f", dec, v);
    for (char* p = b; *p; p++) if (*p == ',') *p = '.';
    return b;
}

struct Names { std::string source, target; };   // as the screen shows them (radio ID lists, fleet numbers); empty: the plain number

// mhz: the frequency to use when the call carries none of its own (0: unknown)
inline std::vector<std::string> row(const DmrCall& c, double mhz, timefmt::Zone z, bool label, const Names& names = {}) {
    const bool voice = c.kind <= 2;
    const bool group = c.kind == 0 || c.kind == 2;
    const std::string src = c.idsKnown && c.src ? std::to_string(c.src) : "";
    const std::string dst = c.idsKnown && c.dst ? std::to_string(c.dst) : "";
    std::string utc, shown, flags;
    if (c.unixSec > 0) {
        utc = timefmt::format((int64_t)c.unixSec, timefmt::Zone::Utc, timefmt::Style::DateClock, false);
        utc[10] = 'T'; utc += 'Z';
        shown = timefmt::format((int64_t)c.unixSec, z, timefmt::Style::DateClock, label);
    }
    auto flag = [&](bool on, const char* s) { if (on) { if (!flags.empty()) flags += ' '; flags += s; } };
    flag(c.emergency, "EMERG"); flag(c.privacy, "ENC"); flag(c.lateEntry, "LATE"); flag(!c.active && voice && !c.terminated, "NOEND");
    const double f = c.freqHz > 0 ? c.freqHz / 1e6 : mhz;
    const double dur = c.active && voice ? c.voiceFrames * 0.02 : std::max(0.0, c.endSec - c.startSec);
    return {utc, shown, f > 0 ? fixed(f, 5) : "", c.cc >= 0 ? std::to_string(c.cc) : "", c.slot ? std::to_string(c.slot) : "", kindName(c.kind),
            group ? dst : "", src, safeText(c.alias), voice || c.endSec > c.startSec ? fixed(dur, 1) : "",
            c.bitsChecked > 0 ? fixed(100.0 * c.bitErrors / c.bitsChecked, 2) : "", c.system ? dmrTrunkTypeName(c.system) : "",
            c.privacy ? "yes" : voice && c.idsKnown ? "no" : "", safeText(names.source.empty() ? src : names.source),
            safeText(names.target.empty() ? dst : names.target), safeText(c.note), fixed(c.startSec, 1), voice ? std::to_string(c.voiceFrames) : "",
            std::to_string(c.fecErrors), flags};
}

inline std::string line(const std::vector<std::string>& cells) {   // RFC 4180
    std::string o;
    for (size_t i = 0; i < cells.size(); i++) {
        if (i) o += ',';
        const std::string& s = cells[i];
        if (s.find_first_of(",\"\r\n") == std::string::npos) { o += s; continue; }
        o += '"';
        for (char ch : s) { if (ch == '"') o += '"'; o += ch; }
        o += '"';
    }
    return o + "\r\n";
}

// Finished calls on their way to the file: the receivers push from their threads, the interface takes them.
class Queue {
public:
    void push(const DmrCall& c) { std::lock_guard<std::mutex> g(m_); if (q_.size() >= 20000) q_.pop_front(); q_.push_back(c); }
    std::vector<DmrCall> take() { std::lock_guard<std::mutex> g(m_); std::vector<DmrCall> v(q_.begin(), q_.end()); q_.clear(); return v; }
private:
    std::mutex m_;
    std::deque<DmrCall> q_;
};
inline Queue& queue() { static Queue* q = new Queue; return *q; }   // never destroyed: a receiver's destructor may still push

// Appends calls to base-YYYY-MM-DD.csv, the header first when the file is new.
class File {
public:
    void setBase(const std::string& base) { base_ = base; }
    const std::string& base() const { return base_; }
    std::string pathFor(int64_t epoch, timefmt::Zone z) const { return msglog::dayPath(base_, epoch, z); }
    // false (and err) when the file cannot be written. A repeat of a terminator heard again after the receiver lost the channel is left out.
    bool append(const DmrCall& c, double mhz, timefmt::Zone z, bool label, const Names& names, std::string& err) {
        if (base_.empty()) { err = "no file chosen"; return false; }
        if (c.kind <= 2 && c.voiceFrames == 0 && c.terminated)
            for (const DmrCall& e : last_)
                if (e.kind == c.kind && e.slot == c.slot && e.src == c.src && e.dst == c.dst && std::fabs(e.freqHz - c.freqHz) < 6000 && std::fabs(c.unixSec - e.unixSec) <= 60 &&
                    c.unixSec - (e.unixSec + e.endSec - e.startSec) < 8.0) return true;
        const std::string p = pathFor(c.unixSec > 0 ? (int64_t)c.unixSec : unixNow(), z);
        std::error_code ec;
        const std::filesystem::path fp = u8file(p);
        if (fp.has_parent_path()) std::filesystem::create_directories(fp.parent_path(), ec);
        const bool fresh = !std::filesystem::exists(fp, ec) || std::filesystem::file_size(fp, ec) == 0;
        dect2::SaveStream o(fp, std::ios::binary | std::ios::app);
        if (!o) { err = "cannot write " + p; return false; }
        if (fresh) o << line(columns());
        o << line(row(c, mhz, z, label, names));
        o.flush();
        if (!o) { err = "cannot write " + p; return false; }
        last_.push_back(c);
        if (last_.size() > 32) last_.pop_front();
        return true;
    }
private:
    std::string base_;
    std::deque<DmrCall> last_;
};

} // namespace dect2::dmrcsv
