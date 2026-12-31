// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdzero/hdzero_gen.h"
#include "dect2/common/stable_random.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/spin.h"
#include <cmath>

namespace dect2::hdzero {

Generator::Generator(const GenConfig& c, CellSource src) : c_(c), m_(*modeOf(c.mode)), src_(std::move(src)), rng_(c.seed) {
    const double rate = m_.narrow ? kNarrowRate : kWideRate;
    rs_.configure(rate * (1 + c.clockPpm * 1e-6), c.rateHz, 24);
    // cells of power 1 and about 48 pilots of power 16/9
    scale_ = (float)(1 / std::sqrt(824 + 48 * 16.0 / 9));
    tail_.assign(64, cf32(0, 0));
}

void Generator::queue(const Packet& p) {
    const auto v = packetBytes(p);
    bytes_.insert(bytes_.end(), v.begin(), v.end());
}

int Generator::linkBit() {
    if (blockBit_ == kBlockBits) {
        blockBit_ = 0;
        if (bytes_.empty()) block_ = idleBlock(place_);
        else {
            uint8_t v[15] = {};   // zeros behind the last packet
            for (uint8_t& b : v) if (!bytes_.empty()) { b = bytes_.front(); bytes_.pop_front(); }
            block_ = dataBlock(place_, v);
        }
        place_ = (place_ + 1) % kPlaces;
    }
    const int b = block_[(size_t)blockBit_ >> 3] >> (7 - (blockBit_ & 7)) & 1;
    blockBit_++;
    return b;
}

void Generator::symbol(Kind kind, std::vector<cf32>& out) {
    const Plan& pl = plan();
    cf32 v[kFft] = {};
    const auto put = [&](int c, cf32 x) { v[(c - kEdge + kFft) % kFft] = x * scale_; };
    for (int c : pl.pilots[phase_]) put(c, cf32(kPilotLevel * pl.pilotSign[c], 0));
    if (kind == Kind::Picture) {
        const float in = (float)(1 / std::sqrt(1 + c_.levelRatio * c_.levelRatio)), outer = (float)c_.levelRatio * in;
        int n = 0;
        for (int c : pl.cells[phase_]) {
            const unsigned x = (at_ < end_ ? cells_[at_++] : rng_() & 15u) ^ pl.scramble[n++];
            put(c, cf32((x & 4 ? outer : in) * (x & 1 ? 1.f : -1.f), (x & 8 ? outer : in) * (x & 2 ? 1.f : -1.f)));
        }
    } else {
        const float a = std::sqrt(4.f / 3.f);
        for (int c : pl.cells[phase_]) put(c, cf32(a * (kind == Kind::Sync ? pl.sync : pl.fill)[c], 0));
    }
    for (int k : kLinkCarriers) {
        code_ = code_ << 1 | (unsigned)linkBit();
        const auto bit = [&](int d) { return code_ >> d & 1; };
        const unsigned q = bit(0) ^ bit(2) ^ bit(3) ^ bit(5) ^ bit(6), i = bit(0) ^ bit(1) ^ bit(2) ^ bit(3) ^ bit(6);
        put(k + kEdge, cf32(i ? 0.70711f : -0.70711f, q ? 0.70711f : -0.70711f));
    }
    fft_.inverse(v);
    out.insert(out.end(), v + kFft - kGuard, v + kFft);
    out.insert(out.end(), v, v + kFft);
    phase_ = (phase_ + 3) & 3;
}

void Generator::next(std::vector<cf32>& out) {
    native_.clear();
    const int len = m_.frameSymbols + (frame_ % (uint64_t)m_.longEvery == (uint64_t)m_.longEvery - 1);
    const bool tail3 = m_.id == ModeId::P540x90Crop || m_.id == ModeId::P540x60;   // the picture before ends in symbols 0 to 2, elsewhere in symbol 2 alone
    const int start = m_.pictureStart + ((m_.id == ModeId::P540x90 || m_.id == ModeId::P540x60) && frame_ % 2 ? 1 : 0);
    const int cells = cellsSent(frame_), need = (int)std::ceil(cells / 823.25), room = len - start + (tail3 ? 3 : 1);   // a fill symbol where there is one symbol too many
    const int spare = room > need ? room - need : 0;
    for (int s = 0; s < len; s++) {
        if (s == start) { cells_.assign((size_t)m_.cells(), 0); src_(frame_, cells_); at_ = 0; end_ = (size_t)cells; }
        Kind k = Kind::Picture;
        if (s == kHeaderFirst) k = Kind::Sync;
        else if ((s < 2 && !tail3) || (s > 2 && s < start)) k = Kind::Fill;
        else if (s >= start && (s - start) * spare / (len - start) != (s - start + 1) * spare / (len - start)) k = Kind::Fill;
        symbol(k, native_);
    }
    frame_++;
    const double rate = m_.narrow ? kNarrowRate : kWideRate;
    if (c_.echoDb > -100) {   // a fraction of a sample between two of them is good enough for a smooth channel
        const double d = c_.echoUs * 1e-6 * rate;
        const size_t whole = (size_t)d;
        const float f = (float)(d - (double)whole);
        const cf32 g = std::polar((float)std::pow(10, c_.echoDb / 20), (float)(2 * math::kPi * c_.echoTurns));
        std::vector<cf32> x = tail_;
        x.insert(x.end(), native_.begin(), native_.end());
        for (size_t i = 0; i < native_.size(); i++) native_[i] += g * (x[i + 64 - whole] * (1 - f) + x[i + 63 - whole] * f);
        tail_.assign(x.end() - 64, x.end());
    }
    const double step = 2 * math::kPi * (c_.offsetHz / rate + c_.centreCarriers / kFft);
    dsp::spin(native_.data(), native_.data(), native_.size(), nco_, step);
    nco_ = std::fmod(nco_ + step * (double)native_.size(), 2 * math::kPi);
    const size_t from = out.size();
    if (rs_.passthrough()) out.insert(out.end(), native_.begin(), native_.end());
    else rs_.process(native_.data(), native_.size(), out);
    if (c_.swapIq) for (size_t i = from; i < out.size(); i++) out[i] = cf32(out[i].imag(), out[i].real());
    if (c_.snrDb < 100) {
        const double occupied = m_.narrow ? kOccupiedNarrow : kOccupiedWide;
        dect2::normal_distribution<float> g(0.f, (float)std::sqrt(0.5 * std::pow(10, -c_.snrDb / 10) * c_.rateHz / occupied));
        for (size_t i = from; i < out.size(); i++) { const float a = g(rng_), b = g(rng_); out[i] += cf32(a, b); }
    }
}

} // namespace dect2::hdzero
