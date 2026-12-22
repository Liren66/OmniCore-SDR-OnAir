// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RDS2 type C groups and the RFT file transfer, see rds2_rft.h.
#include "dect2/fm/rds2_rft.h"
#include "dect2/common/crc.h"
#include <algorithm>

namespace dect2 {

namespace {
// bytes covered by one checksum: the whole file (mode 0) or 16, 32, 64, 128, 256 groups of five bytes; mode 7 picks by the size
size_t chunkBytes(int mode, size_t size) {
    if (mode == 0) return size;
    if (mode == 7) mode = size <= 40960 ? 1 : size <= 81920 ? 2 : 3;
    return mode <= 5 ? (size_t)5 * ((size_t)8 << mode) : 0;
}
size_t segments(size_t bytes) { return (bytes + 4) / 5; }
}

void Rds2Receiver::reset() {
    for (auto& p : pipes_) p.reset();
    apps_.clear();
    changes_++;
}

void Rds2Receiver::clearPipe(Pipe& p) {
    std::fill(p.have.begin(), p.have.end(), (uint8_t)0);
    p.nHave = 0;
    p.f.received = 0;
}

bool Rds2Receiver::group(const uint16_t b[4]) {
    const int fid = b[0] >> 14, fn = (b[0] >> 8) & 63;
    if (fid == 0 && fn == 0) return false;
    if (fid == 0 && (fn & 0x30) == 0x20) {                          // a piece of a file
        Pipe* p = pipes_[(size_t)(fn & 15)].get();
        if (!p || !p->known) return true;                           // its size is not known yet
        const int toggle = (b[0] >> 7) & 1;
        // A new toggle means new contents, but some encoders turn it at every repeat: pieces are kept when checksums can tell
        if (toggle != p->toggle) { if (p->toggle >= 0 && !p->f.crc) clearPipe(*p); p->toggle = toggle; }
        const size_t seg = (size_t)(b[0] & 127) << 8 | b[1] >> 8;
        if (seg >= segments(p->f.size)) return true;
        const uint8_t d[5] = {(uint8_t)b[1], (uint8_t)(b[2] >> 8), (uint8_t)b[2], (uint8_t)(b[3] >> 8), (uint8_t)b[3]};
        std::copy(d, d + 5, p->bytes.begin() + (std::ptrdiff_t)(seg * 5));
        if (!p->have[seg]) { p->have[seg] = 1; p->nHave++; p->f.received = std::min(p->f.size, p->nHave * 5); changes_++; }
        if (p->nHave == segments(p->f.size)) finish(*p);
        return true;
    }
    if (fid != 2 || fn != 0 || (b[0] & 0xC0) != 0) return true;     // channel data, or an assignment method that is not known
    const int ch = b[0] & 63, aid = b[1];
    auto a = std::find_if(apps_.begin(), apps_.end(), [&](const std::pair<int, int>& x) { return x.first == ch; });
    if (a == apps_.end()) { apps_.emplace_back(ch, aid); changes_++; }
    else if (a->second != aid) { a->second = aid; changes_++; }
    if (ch > 15 || aid != kRds2AidRft) return true;
    auto& slot = pipes_[(size_t)ch];
    if (!slot) slot = std::make_unique<Pipe>();
    Pipe& p = *slot;
    const int variant = b[2] >> 12;
    if (variant == 0) {
        const size_t size = (size_t)(b[2] & 3) << 16 | b[3];
        const bool twice = p.metaC == b[2] && p.metaD == b[3];
        const bool same = p.known && p.f.size == size && p.f.version == ((b[2] >> 8) & 7) && p.f.id == ((b[2] >> 2) & 63) && p.f.crc == (bool)((b[2] >> 11) & 1);
        p.metaC = b[2]; p.metaD = b[3];
        if (same || !twice || !size || size > kRds2MaxFile) return true;
        p.known = true;
        p.f.pipe = ch; p.f.size = size; p.f.version = (b[2] >> 8) & 7; p.f.id = (b[2] >> 2) & 63; p.f.crc = (b[2] >> 11) & 1;
        p.toggle = -1; p.crcMode = -1; p.crcs.clear();
        p.bytes.assign(segments(size) * 5, 0);
        p.have.assign(segments(size), 0);
        clearPipe(p);
        changes_++;
    } else if (variant == 1 && p.known) {                           // a checksum
        const int mode = (b[2] >> 9) & 7;
        const size_t len = chunkBytes(mode, p.f.size), at = b[2] & 511;
        if (!len) return true;
        const size_t n = (p.f.size + len - 1) / len;
        if (mode != p.crcMode || p.crcs.size() != n) { p.crcMode = mode; p.crcs.assign(n, -1); }
        if (at < n) p.crcs[at] = b[3];
        if (p.nHave == segments(p.f.size)) finish(p);
    }
    return true;
}

// every piece is here: the checksums decide; the pieces of a chunk that fails are collected again
void Rds2Receiver::finish(Pipe& p) {
    if (p.f.crc) {
        if (p.crcs.empty() || std::find(p.crcs.begin(), p.crcs.end(), -1) != p.crcs.end()) return;
        const size_t len = chunkBytes(p.crcMode, p.f.size);
        bool ok = true;
        for (size_t c = 0; c < p.crcs.size(); c++) {
            const size_t from = c * len, to = std::min(p.f.size, from + len);
            if (crc::crc16Genibus(p.bytes.data() + from, to - from) == p.crcs[c]) continue;
            ok = false;
            for (size_t s = from / 5; s < segments(to); s++) if (p.have[s]) { p.have[s] = 0; p.nHave--; }
            p.crcs[c] = -1;                                         // the checksum itself may be the old one
        }
        changes_++;
        if (!ok) { p.f.received = std::min(p.f.size, p.nHave * 5); return; }
    }
    std::vector<uint8_t> d(p.bytes.begin(), p.bytes.begin() + (std::ptrdiff_t)p.f.size);
    if (!p.f.data || *p.f.data != d) { p.f.data = std::make_shared<const std::vector<uint8_t>>(std::move(d)); p.f.serial = ++serial_; }
    clearPipe(p);                                                   // the next pass may bring new contents
    p.f.received = p.f.size;
    changes_++;
}

std::vector<Rds2File> Rds2Receiver::files() const {
    std::vector<Rds2File> v;
    for (const auto& p : pipes_) if (p && p->known) v.push_back(p->f);
    return v;
}

Rds2FileSender::Rds2FileSender(std::vector<uint8_t> file, int pipe, int id, int version) : file_(std::move(file)), pipe_(pipe & 15), id_(id & 63), version_(version & 7) {
    if (file_.size() > kRds2MaxFile) file_.clear();                 // cannot be addressed
    mode_ = file_.size() <= 40960 ? 1 : file_.size() <= 81920 ? 2 : 3;
    chunk_ = chunkBytes(mode_, file_.size());
    nCrc_ = (file_.size() + chunk_ - 1) / chunk_;
}

void Rds2FileSender::next(uint16_t b[4]) {
    const int k = step_;
    step_ = (step_ + 1) % 24;
    if (k == 0 || k == 12) {                                        // what the file is
        b[0] = (uint16_t)(0x8000 | pipe_); b[1] = (uint16_t)kRds2AidRft;
        b[2] = (uint16_t)(1 << 11 | version_ << 8 | id_ << 2 | (int)(file_.size() >> 16)); b[3] = (uint16_t)file_.size();
        return;
    }
    if (k == 6 || k == 18) {                                        // one checksum
        const size_t from = crcNo_ * chunk_, to = std::min(file_.size(), from + chunk_);
        b[0] = (uint16_t)(0x8000 | pipe_); b[1] = (uint16_t)kRds2AidRft;
        b[2] = (uint16_t)(1 << 12 | mode_ << 9 | (int)crcNo_); b[3] = crc::crc16Genibus(file_.data() + from, to - from);
        crcNo_ = (crcNo_ + 1) % nCrc_;
        return;
    }
    auto at = [&](size_t i) { const size_t p = seg_ * 5 + i; return p < file_.size() ? (int)file_[p] : 0; };
    b[0] = (uint16_t)(0x2000 | pipe_ << 8 | (int)(seg_ >> 8));      // the toggle bit stays 0: the contents never change while on the air
    b[1] = (uint16_t)((int)(seg_ & 255) << 8 | at(0));
    b[2] = (uint16_t)(at(1) << 8 | at(2));
    b[3] = (uint16_t)(at(3) << 8 | at(4));
    seg_ = (seg_ + 1) % segments(file_.size());
}

} // namespace dect2
