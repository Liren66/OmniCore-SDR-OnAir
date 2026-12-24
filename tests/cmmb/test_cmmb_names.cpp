// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CMMB CLCH (NIT/CMCT) and ESG service name decoding into DVB NIT/SDT inside MPEG-TS.
#include "dect2/cmmb/cmmb_chain.h"
#include "dect2/cmmb/cmmb_defs.h"
#include "dect2/cmmb/cmmb_fec.h"
#include "dect2/cmmb/cmmb_ldpc.h"
#include "dect2/cmmb/cmmb_mfs.h"
#include "dect2/common/inflate.h"
#include "dect2/tv/ts.h"
#include "../common/test_util.h"
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
using namespace dect2::cmmb;

namespace {

struct BitWriter {
    std::vector<uint8_t> buf;
    int bitPos = 0;
    void put(uint32_t v, int nbits) {
        for (int i = nbits - 1; i >= 0; i--) {
            if ((bitPos & 7) == 0) buf.push_back(0);
            if ((v >> i) & 1u) buf[buf.size() - 1] |= (uint8_t)(1u << (7 - (bitPos & 7)));
            bitPos++;
        }
    }
    void putBytes(const uint8_t* p, size_t n) {
        for (size_t i = 0; i < n; i++) put(p[i], 8);
    }
    void alignByte() {
        while (bitPos & 7) put(0, 1);
    }
};

void appendCrc(std::vector<uint8_t>& v) {
    const uint32_t c = mfsCrc32(v.data(), v.size());
    v.push_back((uint8_t)(c >> 24));
    v.push_back((uint8_t)(c >> 16));
    v.push_back((uint8_t)(c >> 8));
    v.push_back((uint8_t)c);
}

uint8_t crc8Mux(const uint8_t* d, size_t n) {
    uint8_t crc = 0;
    for (size_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
    }
    return crc;
}

std::vector<uint8_t> wrapMode2Block(int type, int dataUnitType, const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> out;
    out.push_back(0x55);
    out.push_back((uint8_t)((type << 4) | ((payload.size() >> 8) & 0x0F)));
    out.push_back((uint8_t)(payload.size() & 0xFF));
    if (type == 2) out.push_back((uint8_t)dataUnitType);
    out.push_back(crc8Mux(out.data(), out.size()));
    out.insert(out.end(), payload.begin(), payload.end());
    return out;
}

std::vector<uint8_t> buildMfsFrame(int mfId, const std::vector<std::vector<uint8_t>>& subframes) {
    BitWriter bw;
    bw.put(0x00000001u, 32);
    const int hdrLen = 12 + 3 * (int)subframes.size();
    bw.put((uint32_t)hdrLen, 8);
    bw.put(1, 5);   // proto
    bw.put(1, 5);   // proto_min
    bw.put((uint32_t)mfId, 6);
    bw.put(0, 2);   // eb
    bw.put(0, 1);   // next
    bw.put(0, 3);   // rsv
    bw.put(1, 2);   // advance
    for (int i = 0; i < 6; i++) bw.put(0, 4);   // versions
    bw.put(0, 4);   // rsv
    bw.put((uint32_t)subframes.size(), 4);
    for (const auto& sf : subframes) bw.put((uint32_t)sf.size(), 24);
    bw.alignByte();
    std::vector<uint8_t> out = bw.buf;
    appendCrc(out);
    for (const auto& sf : subframes) out.insert(out.end(), sf.begin(), sf.end());
    return out;
}

std::vector<uint8_t> buildNitTable(int networkId, const std::vector<uint8_t>& nameGb) {
    BitWriter bw;
    bw.put(0x01, 8);   // table_id NIT
    bw.put(0, 4);      // version
    bw.put(0, 4);      // rsv
    bw.put(0xEE, 8);   // time MJD+BCD (40 bits)
    bw.put(0x52090606u, 32);
    bw.putBytes((const uint8_t*)"CHN", 3);
    bw.put(2, 4);      // level
    bw.put((uint32_t)networkId, 12);
    bw.put((uint32_t)nameGb.size(), 8);
    bw.putBytes(nameGb.data(), nameGb.size());
    bw.put(20, 8);     // freq_no
    bw.put(53000000u, 32);
    bw.put(0, 4);      // 8 MHz
    bw.put(0, 4);      // 0 others
    bw.put(0, 4);      // 0 neighbours
    bw.put(0, 4);      // rsv
    bw.alignByte();
    std::vector<uint8_t> out = bw.buf;
    appendCrc(out);
    return out;
}

std::vector<uint8_t> buildCmctTable(int freqNo, int version, const std::vector<CmctMf>& mfs) {
    BitWriter bw;
    bw.put(0x02, 8);
    bw.put((uint32_t)freqNo, 8);
    bw.put((uint32_t)version, 4);
    bw.put(0, 6);
    bw.put((uint32_t)mfs.size(), 6);
    for (const auto& mf : mfs) {
        bw.put((uint32_t)mf.mfId, 6);
        bw.put((uint32_t)mf.rs, 2);
        bw.put((uint32_t)mf.interleave, 2);
        bw.put(mf.ldpc == LdpcRate::ThreeQuarters ? 1u : 0u, 2);
        bw.put((uint32_t)mf.mod, 2);
        bw.put(0, 1);
        bw.put((uint32_t)mf.scrambler, 3);
        bw.put((uint32_t)mf.slots.size(), 6);
        for (int s : mf.slots) {
            bw.put((uint32_t)s, 6);
            bw.put(0, 2);
        }
        bw.put(0, 4);
        bw.put((uint32_t)mf.subframes.size(), 4);
        for (const auto& sf : mf.subframes) {
            bw.put((uint32_t)sf.subframeId, 4);
            bw.put(0, 4);
            bw.put((uint32_t)sf.serviceId, 16);
        }
    }
    bw.alignByte();
    std::vector<uint8_t> out = bw.buf;
    appendCrc(out);
    return out;
}

void pushLe32(std::vector<uint8_t>& v, uint32_t x) {
    v.push_back((uint8_t)(x & 0xFF));
    v.push_back((uint8_t)((x >> 8) & 0xFF));
    v.push_back((uint8_t)((x >> 16) & 0xFF));
    v.push_back((uint8_t)((x >> 24) & 0xFF));
}

// Valid RFC 1952 gzip wrapping using stored deflate blocks (no external zlib needed).
std::vector<uint8_t> gzipStore(const std::string& data) {
    std::vector<uint8_t> out = {0x1F, 0x8B, 0x08, 0x00, 0, 0, 0, 0, 0x00, 0xFF};
    size_t off = 0;
    do {
        const size_t chunk = std::min<size_t>(65535, data.size() - off);
        const bool last = (off + chunk >= data.size());
        out.push_back(last ? 0x01 : 0x00);
        const uint16_t len = (uint16_t)chunk;
        const uint16_t nlen = (uint16_t)~len;
        out.push_back((uint8_t)(len & 0xFF));
        out.push_back((uint8_t)(len >> 8));
        out.push_back((uint8_t)(nlen & 0xFF));
        out.push_back((uint8_t)(nlen >> 8));
        out.insert(out.end(), data.begin() + (long)off, data.begin() + (long)(off + chunk));
        off += chunk;
    } while (off < data.size());
    pushLe32(out, crc32Ieee((const uint8_t*)data.data(), data.size()));
    pushLe32(out, (uint32_t)data.size());
    return out;
}

std::vector<uint8_t> buildEsgSection(int blk, int typ, int cod, int sec, int tot, const std::vector<uint8_t>& pay) {
    std::vector<uint8_t> out;
    out.push_back((uint8_t)blk);
    out.push_back((uint8_t)((typ << 4) | (cod & 7)));
    out.push_back((uint8_t)sec);
    out.push_back((uint8_t)tot);
    out.push_back((uint8_t)(pay.size() >> 8));
    out.push_back((uint8_t)(pay.size() & 0xFF));
    out.insert(out.end(), pay.begin(), pay.end());
    appendCrc(out);
    return out;
}

std::vector<uint8_t> buildVideoSection() {
    // Minimal H.264 IDR NAL wrapped in a Mode-2 mux block inside one video unit.
    const std::vector<uint8_t> nal = {0x65, 0x88, 0x84, 0x00, 0x10};
    const std::vector<uint8_t> unit = wrapMode2Block(0, 0, nal);
    BitWriter hw;
    hw.put(7, 12);   // 2 + 5 bytes unit descriptor (16+3+3+1+1+16 = 40 bits)
    hw.put(0, 4);
    hw.put((uint32_t)unit.size(), 16);
    hw.put(0, 3);    // I-frame
    hw.put(0, 3);    // stream 0
    hw.put(1, 1);    // end
    hw.put(1, 1);    // rel_time present
    hw.put(0, 16);   // rel_time = 0
    hw.alignByte();
    std::vector<uint8_t> sec = hw.buf;
    appendCrc(sec);
    sec.insert(sec.end(), unit.begin(), unit.end());
    return sec;
}

std::vector<uint8_t> buildAudioSection() {
    const std::vector<uint8_t> pay = {5, 0x21, 0x10, 0x05, 0x00, 0x00};
    const std::vector<uint8_t> unit = wrapMode2Block(1, 0, pay);
    std::vector<uint8_t> sec;
    sec.push_back(1);   // 1 unit
    sec.push_back((uint8_t)(unit.size() >> 8));
    sec.push_back((uint8_t)(unit.size() & 0xFF));
    sec.push_back(0x1F);
    sec.push_back(0x00);
    sec.push_back(0x00);
    appendCrc(sec);
    sec.insert(sec.end(), unit.begin(), unit.end());
    return sec;
}

std::vector<uint8_t> buildDataSection(const std::vector<std::pair<int, std::vector<uint8_t>>>& units) {
    std::vector<uint8_t> sec;
    sec.push_back((uint8_t)units.size());
    for (const auto& u : units) {
        sec.push_back((uint8_t)u.first);
        sec.push_back((uint8_t)(u.second.size() >> 8));
        sec.push_back((uint8_t)(u.second.size() & 0xFF));
    }
    appendCrc(sec);
    for (const auto& u : units) sec.insert(sec.end(), u.second.begin(), u.second.end());
    return sec;
}

std::vector<uint8_t> buildSubframe(bool withVid, bool withAud, const std::vector<uint8_t>& dataSec) {
    const std::vector<uint8_t> vidSec = withVid ? buildVideoSection() : std::vector<uint8_t>{};
    const std::vector<uint8_t> audSec = withAud ? buildAudioSection() : std::vector<uint8_t>{};
    const bool withData = !dataSec.empty();

    BitWriter bw;
    bw.put(0, 8);   // placeholder for hdrLen
    bw.put(1, 1);   // start_time present
    bw.put(withVid ? 1u : 0u, 1);
    bw.put(withAud ? 1u : 0u, 1);
    bw.put(withData ? 1u : 0u, 1);
    bw.put(1, 1);   // ext present
    bw.put(0, 3);
    bw.put(90000u, 32);
    if (withVid) {
        bw.put((uint32_t)vidSec.size(), 21);
        bw.put(1, 3);   // nVid = 1
    }
    if (withAud) {
        bw.put((uint32_t)audSec.size(), 21);
        bw.put(1, 3);   // nAud = 1
    }
    if (withData) {
        bw.put((uint32_t)dataSec.size(), 21);
        bw.put(1, 3);
    }
    if (withVid) {
        bw.put(1, 3);   // H.264
        bw.put(0, 5);
    }
    if (withAud) {
        bw.put(1, 4);   // HE-AAC
        bw.put(0, 1);   // br
        bw.put(1, 1);   // sr present
        bw.put(0, 1);   // desc
        bw.put(0, 1);
        bw.put(5, 4);   // 48 kHz code
        bw.put(0, 4);
    }
    bw.alignByte();
    std::vector<uint8_t> out = bw.buf;
    out[0] = (uint8_t)out.size();
    appendCrc(out);
    out.insert(out.end(), vidSec.begin(), vidSec.end());
    out.insert(out.end(), audSec.begin(), audSec.end());
    out.insert(out.end(), dataSec.begin(), dataSec.end());
    return out;
}

std::vector<uint8_t> encodeRsBlock(const CmctMf& mf, const std::vector<uint8_t>& frameBytes) {
    const int mi = byteInterleaverRowsMode(mf.interleave, mf.ldpc);
    const int krs = rsInfoBytes(mf.rs);
    const size_t infoCap = (size_t)mi * (size_t)krs;
    std::vector<uint8_t> payload(infoCap, 0);
    std::copy_n(frameBytes.begin(), std::min(frameBytes.size(), infoCap), payload.begin());
    std::vector<uint8_t> rsRows((size_t)mi * 240, 0);
    std::vector<uint8_t> rowInfo((size_t)krs, 0);
    for (int r = 0; r < mi; r++) {
        for (int j = 0; j < krs; j++) rowInfo[(size_t)j] = payload[(size_t)j * (size_t)mi + (size_t)r];
        rsEncode(mf.rs, rowInfo.data(), &rsRows[(size_t)r * 240]);
    }
    std::vector<uint8_t> out((size_t)mi * 240, 0);
    byteInterleave(mi, rsRows.data(), rsRows.size(), out.data());
    return out;
}

std::vector<cf32> encodeSlotCarriers(Modulation mod, LdpcRate rate, int slotNumber, bool byteSync,
                                     const uint8_t* slotBytes, size_t nBytes, bool corruptLastCw = false) {
    const Geometry& g = geometry();
    const int bps = bitsPerSymbol(mod);
    const int kldpc = ldpcInfoBits(rate);
    const int nCw = 15 * bps;
    const size_t need = (size_t)nCw * (size_t)kldpc / 8;
    std::vector<uint8_t> info(need, 0);
    if (slotBytes && nBytes) std::copy_n(slotBytes, std::min(nBytes, need), info.begin());

    static const LdpcCode codeHalf(LdpcRate::Half);
    static const LdpcCode codeThreeQ(LdpcRate::ThreeQuarters);
    const LdpcCode& code = (rate == LdpcRate::ThreeQuarters) ? codeThreeQ : codeHalf;
    std::vector<uint8_t> coded((size_t)nCw * (size_t)kLdpcLength / 8, 0);
    for (int c = 0; c < nCw; c++) {
        code.encode(&info[(size_t)c * (size_t)kldpc / 8], &coded[(size_t)c * (size_t)kLdpcLength / 8]);
    }
    if (corruptLastCw && nCw > 0) {
        const size_t cwBytes = (size_t)kLdpcLength / 8;
        const size_t off = (size_t)(nCw - 1) * cwBytes;
        for (size_t i = 0; i < cwBytes; i++) coded[off + i] ^= 0xAAu;
    }
    const size_t blkBytes = (size_t)g.payloadCarriers / 8;
    std::vector<uint8_t> il((size_t)bps * blkBytes, 0);
    for (int b = 0; b < bps; b++) {
        bitInterleave(&coded[(size_t)b * blkBytes], (size_t)g.payloadCarriers, &il[(size_t)b * blkBytes]);
    }
    const QamPoint* pts = constellation(mod);
    std::vector<cf32> syms((size_t)g.payloadCarriers);
    for (int s = 0; s < g.payloadCarriers; s++) {
        uint8_t bits[4] = {};
        for (int k = 0; k < bps; k++) {
            const size_t j = (size_t)s * (size_t)bps + (size_t)k;
            bits[k] = (uint8_t)((il[j >> 3] >> (j & 7)) & 1u);
        }
        const QamPoint& q = pts[labelFromBits(mod, bits)];
        syms[(size_t)s] = cf32(q.re, q.im);
    }

    std::vector<char> isCont((size_t)g.validCarriers, 0);
    std::vector<int> txInfoBit((size_t)g.validCarriers, -1);
    for (int p : continuousPilotPositions()) isCont[(size_t)p] = 1;
    const auto& infoPos = txInfoPilotPositions();
    for (int b = 0; b < 16; b++)
        for (int k = 0; k < 4; k++) txInfoBit[(size_t)infoPos[(size_t)(b * 4 + k)]] = b;

    bool ti[16] = {};
    for (int i = 0; i < 6; i++) ti[i] = ((slotNumber >> (5 - i)) & 1) != 0;
    ti[6] = byteSync;

    std::vector<cf32> carriers((size_t)g.symbols * (size_t)g.validCarriers, cf32(0, 0));
    for (int n = 0; n < g.symbols; n++) {
        int data = 0;
        const size_t base = (size_t)n * (size_t)g.validCarriers;
        for (int i = 0; i < g.validCarriers; i++) {
            if (isScatteredPilot(n, i)) carriers[base + (size_t)i] = cf32(1.f, 0.f);
            else if (isCont[(size_t)i]) {
                const int b = txInfoBit[(size_t)i];
                const QamPoint& q = constellation(Modulation::Bpsk)[(b >= 0 && ti[b]) ? 1 : 0];
                carriers[base + (size_t)i] = cf32(q.re, q.im);
            } else {
                const int p = n * g.dataCarriers + data++;
                if (p < g.payloadCarriers) carriers[base + (size_t)i] = syms[(size_t)p];
            }
        }
    }
    return carriers;
}

const TsService* findService(const TsSnapshot& snap, int id) {
    for (const auto& sv : snap.services) {
        if (sv.id == id) return &sv;
    }
    return nullptr;
}

// GB18030 bytes for "CMMB_北京20频道"
const std::vector<uint8_t> kNitNameGb = {
    0x43, 0x4D, 0x4D, 0x42, 0x5F,
    0xB1, 0xB1, 0xBE, 0xA9,
    0x32, 0x30,
    0xC6, 0xB5, 0xB5, 0xC0,
};

std::vector<CmctMf> makeSampleCmct() {
    CmctMf mf0;
    mf0.mfId = 0; mf0.rs = RsCode::R240; mf0.interleave = 1; mf0.ldpc = LdpcRate::Half; mf0.mod = Modulation::Bpsk;
    mf0.slots = {0}; mf0.subframes = {{1, 65535}, {2, 65535}};

    CmctMf mf1;
    mf1.mfId = 1; mf1.rs = RsCode::R192; mf1.interleave = 1; mf1.ldpc = LdpcRate::Half; mf1.mod = Modulation::Qpsk;
    mf1.slots = {1}; mf1.subframes = {{1, 254}};

    CmctMf mf2;
    mf2.mfId = 2; mf2.rs = RsCode::R192; mf2.interleave = 3; mf2.ldpc = LdpcRate::Half; mf2.mod = Modulation::Qpsk;
    mf2.slots = {2, 3, 4, 5}; mf2.subframes = {{1, 601}};

    CmctMf mf6;
    mf6.mfId = 6; mf6.rs = RsCode::R192; mf6.interleave = 3; mf6.ldpc = LdpcRate::Half; mf6.mod = Modulation::Qpsk;
    mf6.slots = {6, 7, 8, 9}; mf6.subframes = {{1, 605}};

    CmctMf mf7;
    mf7.mfId = 7; mf7.rs = RsCode::R192; mf7.interleave = 3; mf7.ldpc = LdpcRate::Half; mf7.mod = Modulation::Qpsk;
    mf7.slots = {10, 11, 12, 13}; mf7.subframes = {{1, 607}};

    CmctMf mf8;
    mf8.mfId = 8; mf8.rs = RsCode::R192; mf8.interleave = 3; mf8.ldpc = LdpcRate::Half; mf8.mod = Modulation::Qpsk;
    mf8.slots = {14, 15, 16, 17}; mf8.subframes = {{1, 608}};

    CmctMf mf9;
    mf9.mfId = 9; mf9.rs = RsCode::R192; mf9.interleave = 1; mf9.ldpc = LdpcRate::Half; mf9.mod = Modulation::Qpsk;
    mf9.slots = {18}; mf9.subframes = {{1, 2002}, {2, 2003}};

    return {mf0, mf1, mf2, mf6, mf7, mf8, mf9};
}

const char* kSampleEsgXml =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
    "<esg:ESGDATA xmlns:esg=\"urn:cmmb:esg:2007\">"
    "<Service ServiceID=\"601\"><ServiceName lang=\"zho\"><ServiceNameStr>CCTV-1</ServiceNameStr></ServiceName><forFree>true</forFree></Service>"
    "<Service ServiceID=\"605\"><ServiceName lang=\"zho\"><ServiceNameStr>CCTV-新闻</ServiceNameStr></ServiceName><forFree>true</forFree></Service>"
    "<Service ServiceID=\"607\"><ServiceName lang=\"zho\"><ServiceNameStr>BTV-北京</ServiceNameStr></ServiceName><forFree>false</forFree></Service>"
    "<Service ServiceID=\"608\"><ServiceName lang=\"zho\"><ServiceNameStr>重温经典</ServiceNameStr></ServiceName><forFree>true</forFree></Service>"
    "<Service ServiceID=\"2002\"><ServiceName lang=\"zho\"><ServiceNameStr>广播甲</ServiceNameStr></ServiceName><forFree>true</forFree></Service>"
    "<Service ServiceID=\"2003\"><ServiceName lang=\"zho\"><ServiceNameStr>广播乙</ServiceNameStr></ServiceName><forFree>true</forFree></Service>"
    "</esg:ESGDATA>";

void testMfsClchEsgAndRadio() {
    const auto cmct = makeSampleCmct();
    const auto clch = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 15, cmct)});

    // Verify direct CLCH parser
    ClchInfo parsed;
    CHECK(parseClchFrame(clch.data(), clch.size(), parsed), "parseClchFrame succeeds");
    CHECK(parsed.hasNit && parsed.networkId == 20, "NIT parsed");
    CHECK(parsed.networkName == "CMMB_北京20频道", "NIT UTF-8 name got '%s'", parsed.networkName.c_str());
    CHECK(parsed.hasCmct && parsed.freqNo == 20 && parsed.mfs.size() == cmct.size(), "CMCT parsed");

    // Split gzipped ESG XML into 2 sections wrapped in Mode-2 data blocks.
    const std::vector<uint8_t> gz = gzipStore(kSampleEsgXml);
    const size_t mid = gz.size() / 2;
    const std::vector<uint8_t> sec0 = buildEsgSection(7, 1, 1, 0, 2, {gz.begin(), gz.begin() + (long)mid});
    const std::vector<uint8_t> sec1 = buildEsgSection(7, 1, 1, 1, 2, {gz.begin() + (long)mid, gz.end()});
    const auto esgFrame = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, sec0)}, {0, wrapMode2Block(2, 0, sec1)}}))});

    const auto mf2 = buildMfsFrame(2, {buildSubframe(true, true, {})});
    const auto mf6 = buildMfsFrame(6, {buildSubframe(true, true, {})});
    const auto mf7 = buildMfsFrame(7, {buildSubframe(true, true, {})});
    const auto mf8 = buildMfsFrame(8, {buildSubframe(true, true, {})});
    const auto mf9 = buildMfsFrame(9, {buildSubframe(false, true, {}), buildSubframe(false, true, {})});

    // Mid-stream startup: MF2 arrives before CLCH (tsid=1, fallback prog=2).
    MfsToTs mux;
    TsDemux demux;
    mux.setSink([&](const uint8_t* pk) { demux.feed(pk); });
    CHECK(mux.feedFrame(mf2.data(), mf2.size()), "pre-CLCH MF2 accepted");
    CHECK(findService(demux.snapshot(), 2) != nullptr, "fallback Service 2 created before CLCH");

    // CLCH + ESG + business frames replace stale Service 2 with real ServiceIDs & names.
    CHECK(mux.feedFrame(clch.data(), clch.size()), "CLCH accepted");
    CHECK(mux.feedFrame(esgFrame.data(), esgFrame.size()), "ESG accepted");
    CHECK(mux.feedFrame(mf2.data(), mf2.size()), "MF2 accepted");
    CHECK(mux.feedFrame(mf6.data(), mf6.size()), "MF6 accepted");
    CHECK(mux.feedFrame(mf7.data(), mf7.size()), "MF7 accepted");
    CHECK(mux.feedFrame(mf8.data(), mf8.size()), "MF8 accepted");
    CHECK(mux.feedFrame(mf9.data(), mf9.size()), "MF9 accepted");

    const TsSnapshot snap = demux.snapshot();
    CHECK(snap.networkName == "CMMB_北京20频道", "TS NIT network name got '%s'", snap.networkName.c_str());
    CHECK(findService(snap, 2) == nullptr, "stale fallback Service 2 cleared after CLCH");

    auto checkTv = [&](int sid, const char* name, bool ca) {
        const TsService* sv = findService(snap, sid);
        CHECK(sv != nullptr, "service %d missing", sid);
        if (!sv) return;
        CHECK(sv->havePmt && sv->haveSdt, "service %d missing PMT/SDT", sid);
        CHECK(sv->name == name, "service %d name got '%s' expected '%s'", sid, sv->name.c_str(), name);
        CHECK(sv->type == 0x01, "service %d type got %d", sid, sv->type);
        CHECK(sv->caFlag == ca, "service %d caFlag got %d expected %d", sid, (int)sv->caFlag, (int)ca);
    };
    checkTv(601, "CCTV-1", false);
    checkTv(605, "CCTV-新闻", false);
    checkTv(607, "BTV-北京", true);
    checkTv(608, "重温经典", false);

    // Multi-subframe audio-only services get distinct progNums, PIDs, type 0x02, no video stream.
    const TsService* r1 = findService(snap, 2002);
    const TsService* r2 = findService(snap, 2003);
    CHECK(r1 && r2, "radio services 2002/2003 present");
    if (r1 && r2) {
        CHECK(r1->havePmt && r1->haveSdt && r1->name == "广播甲" && r1->type == 0x02, "radio 2002 metadata");
        CHECK(r2->havePmt && r2->haveSdt && r2->name == "广播乙" && r2->type == 0x02, "radio 2003 metadata");
        CHECK(r1->pmtPid != r2->pmtPid && r1->pcrPid != r2->pcrPid, "radio PIDs distinct");
        bool r1HasVid = false, r2HasVid = false;
        for (const auto& s : r1->streams) if (s.kind == "video") r1HasVid = true;
        for (const auto& s : r2->streams) if (s.kind == "video") r2HasVid = true;
        CHECK(!r1HasVid && !r2HasVid, "audio-only services have no video stream");
    }

    // Uncompressed Mode-1 ESG (cod == 0) + mfFilter still gets service names.
    const std::string xml2 = "<ESGDATA><Service ServiceID=\"605\"><ServiceNameStr>新闻台</ServiceNameStr><forFree>true</forFree></Service></ESGDATA>";
    const auto rawSec = buildEsgSection(9, 1, 0, 0, 1, {xml2.begin(), xml2.end()});
    const auto esgRaw = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, rawSec}}))});
    MfsToTs muxF;
    TsDemux demuxF;
    muxF.setMfFilter(6);
    muxF.setSink([&](const uint8_t* pk) { demuxF.feed(pk); });
    muxF.feedFrame(clch.data(), clch.size());
    muxF.feedFrame(esgRaw.data(), esgRaw.size());
    muxF.feedFrame(mf2.data(), mf2.size());
    muxF.feedFrame(mf6.data(), mf6.size());
    const TsSnapshot snapF = demuxF.snapshot();
    CHECK(findService(snapF, 601) == nullptr, "filtered MF2 excluded");
    const TsService* sf6 = findService(snapF, 605);
    CHECK(sf6 && sf6->name == "新闻台", "filtered MF6 still got uncompressed Mode-1 ESG name");
}

void testHostileInputs() {
    const auto cmct = makeSampleCmct();
    const auto clch = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 1, cmct)});
    const std::string goodXml = "<ESGDATA><Service ServiceID=\"605\"><ServiceNameStr>CCTV-新闻</ServiceNameStr></Service></ESGDATA>";
    const auto goodSec = buildEsgSection(1, 1, 0, 0, 1, {goodXml.begin(), goodXml.end()});
    const auto esgGood = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, goodSec)}}))});
    const auto mf6 = buildMfsFrame(6, {buildSubframe(true, true, {})});

    MfsToTs mux;
    TsDemux demux;
    mux.setSink([&](const uint8_t* pk) { demux.feed(pk); });
    mux.feedFrame(clch.data(), clch.size());
    mux.feedFrame(esgGood.data(), esgGood.size());
    mux.feedFrame(mf6.data(), mf6.size());

    // 1. Oversize dataLen
    {
        BitWriter bw;
        bw.put(0, 8); bw.put(0x10, 8); bw.put(0x1FFFFF, 21); bw.put(1, 3); bw.alignByte();
        std::vector<uint8_t> sub = bw.buf; sub[0] = (uint8_t)sub.size(); appendCrc(sub); sub.resize(sub.size() + 4, 0);
        const auto bad = buildMfsFrame(1, {sub});
        mux.feedFrame(bad.data(), bad.size());
    }
    // 2. Bad data segment CRC
    {
        auto ds = buildDataSection({{0, wrapMode2Block(2, 0, goodSec)}});
        ds[ds.size() - 1] ^= 0xFF;
        const auto bad = buildMfsFrame(1, {buildSubframe(false, false, ds)});
        mux.feedFrame(bad.data(), bad.size());
    }
    // 3. Bad ESG CRC, tot=0, tot=200, sec>=tot, corrupt gzip, malformed XML
    {
        auto badCrc = goodSec; badCrc.back() ^= 1;
        auto tot0 = buildEsgSection(2, 1, 0, 0, 0, {1, 2, 3});
        auto tot200 = buildEsgSection(3, 1, 0, 0, 200, {1, 2, 3});
        auto secGe = buildEsgSection(4, 1, 0, 2, 2, {1, 2, 3});
        auto badGz = buildEsgSection(5, 1, 1, 0, 1, {0x1F, 0x8B, 0x08, 0xFF, 0xAA, 0xBB});
        auto badXml = buildEsgSection(6, 1, 0, 0, 1, {'<', 'b', 'a', 'd'});
        const auto bad = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({
            {0, badCrc}, {0, tot0}, {0, tot200}, {0, secGe}, {0, badGz}, {0, badXml}
        }))});
        mux.feedFrame(bad.data(), bad.size());
    }
    // 4. Truncated NIT/CMCT
    {
        std::vector<uint8_t> nitTrunc = {0x01, 0x00, 0x00};
        appendCrc(nitTrunc);
        std::vector<uint8_t> cmctTrunc = {0x02, 0x14, 0x10, 0x05, 0xFF};
        appendCrc(cmctTrunc);
        const auto badClch = buildMfsFrame(0, {nitTrunc, cmctTrunc});
        ClchInfo ci;
        CHECK(!parseClchFrame(badClch.data(), badClch.size(), ci), "truncated NIT/CMCT rejected");
    }

    const TsSnapshot snapAfter = demux.snapshot();
    const TsService* sv = findService(snapAfter, 605);
    CHECK(sv && sv->name == "CCTV-新闻", "hostile inputs did not corrupt existing name");
}

void testChainEndToEnd() {
    const auto cmct = makeSampleCmct();
    // Subset matching Beijing 530 MHz: MF0 (slot 0, BPSK), MF1 (slot 1, ESG), MF6 (slots 2..5, TV 605).
    CmctMf mf0 = cmct[0];
    CmctMf mf1 = cmct[1];
    CmctMf mf6 = cmct[3];
    mf6.slots = {2, 3, 4, 5};
    const std::vector<CmctMf> mfs = {mf0, mf1, mf6};

    const auto clchFrame = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 15, mfs)});
    const auto gz = gzipStore(kSampleEsgXml);
    const auto esgSec = buildEsgSection(1, 1, 1, 0, 1, gz);
    const auto esgFrame = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, esgSec)}}))});
    const auto bizFrame = buildMfsFrame(6, {buildSubframe(true, true, {})});

    const auto esgStream = encodeRsBlock(mf1, esgFrame);   // 17,280 bytes = 1 slot
    const auto bizStream = encodeRsBlock(mf6, bizFrame);   // 69,120 bytes = 4 slots

    // Feed through Chain with default config (QPSK 1/2 RS(240,240)), testing inline (0) and threaded (2).
    for (int workers : {0, 2}) {
        TxConfig defCfg;
        Chain chain(defCfg, workers);
        chain.setBlocking(true);
        TsDemux demux;
        auto cb = [&](const uint8_t* pk, size_t n, double) {
            for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
        };

        // Frame 0: push slots 0..5 back-to-back with NO intermediate flush().
        const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchFrame.data(), clchFrame.size());
        const auto s1 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 1, true, esgStream.data(), 17280);
        chain.pushSlot(s0.data(), s0.size());
        chain.pushSlot(s1.data(), s1.size());
        for (int k = 0; k < 4; k++) {
            const auto sk = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2 + k, (k % 2) == 0,
                                               bizStream.data() + (size_t)k * 17280, 17280);
            chain.pushSlot(sk.data(), sk.size());
        }
        chain.flush(cb);

        const TsSnapshot snap = demux.snapshot();
        CHECK(snap.networkName == "CMMB_北京20频道", "chain(%d) NIT name got '%s'", workers, snap.networkName.c_str());
        CHECK(findService(snap, 6) == nullptr, "chain(%d) no stale Service 6", workers);
        const TsService* sv = findService(snap, 605);
        CHECK(sv != nullptr, "chain(%d) service 605 missing", workers);
        if (sv) {
            CHECK(sv->havePmt && sv->haveSdt && sv->name == "CCTV-新闻", "chain(%d) 605 name got '%s'", workers,
                  sv->name.c_str());
            bool hasV = false, hasA = false;
            for (const auto& st : sv->streams) {
                if (st.kind == "video") hasV = true;
                if (st.kind == "audio") hasA = true;
            }
            CHECK(hasV && hasA, "chain(%d) 605 has video+audio", workers);
        }
    }
}

void testRemapAndSubframeOrder() {
    auto cmct = makeSampleCmct();
    // Reverse subframe descriptor order inside MF9: subframe 2 (2003) listed before subframe 1 (2002).
    for (auto& mf : cmct) {
        if (mf.mfId == 9) mf.subframes = {{2, 2003}, {1, 2002}};
    }
    const auto clch1 = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 1, cmct)});
    const auto gz1 = gzipStore(kSampleEsgXml);
    const auto esg1 = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(1, 1, 1, 0, 1, gz1))}}))});
    const auto mf9 = buildMfsFrame(9, {buildSubframe(false, true, {}), buildSubframe(false, true, {})});
    const auto mf2 = buildMfsFrame(2, {buildSubframe(true, true, {})});

    MfsToTs mux;
    TsDemux demux;
    mux.setSink([&](const uint8_t* pk) { demux.feed(pk); });
    mux.feedFrame(clch1.data(), clch1.size());
    mux.feedFrame(esg1.data(), esg1.size());
    mux.feedFrame(mf9.data(), mf9.size());
    mux.feedFrame(mf2.data(), mf2.size());

    // Subframe 0 must still map to 2002 (广播甲) on PID 0x189, subframe 1 to 2003 (广播乙) on PID 0x600.
    const TsSnapshot s1 = demux.snapshot();
    const TsService* r2002 = findService(s1, 2002);
    const TsService* r2003 = findService(s1, 2003);
    CHECK(r2002 && r2002->name == "广播甲" && r2002->pcrPid == 0x189, "subframeId 1 mapped regardless of CMCT order");
    CHECK(r2003 && r2003->name == "广播乙" && r2003->pcrPid == 0x600, "subframeId 2 mapped regardless of CMCT order");

    // Same-frequency CMCT remap: replace MF2 ServiceID 601 -> 609. Old 601 must disappear downstream.
    for (auto& mf : cmct) {
        if (mf.mfId == 2) mf.subframes = {{1, 609}};
    }
    const auto clch2 = buildMfsFrame(0, {buildCmctTable(20, 2, cmct)});
    const std::string xml2 = "<ESGDATA><Service ServiceID=\"609\"><ServiceNameStr>CCTV-9</ServiceNameStr></Service></ESGDATA>";
    const auto esg2 = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(2, 1, 0, 0, 1, {xml2.begin(), xml2.end()}))}}))});
    mux.feedFrame(clch2.data(), clch2.size());
    mux.feedFrame(esg2.data(), esg2.size());
    mux.feedFrame(mf2.data(), mf2.size());
    const TsSnapshot s2 = demux.snapshot();
    CHECK(findService(s2, 601) == nullptr, "same-freq remap cleared stale ServiceID 601");
    const TsService* n609 = findService(s2, 609);
    CHECK(n609 && n609->name == "CCTV-9", "same-freq remap populated ServiceID 609");

    // Switching freqNo clears stale NIT and ESG names (and immediately empties downstream services).
    const auto clchFreq21 = buildMfsFrame(0, {buildCmctTable(21, 1, cmct)});
    mux.feedFrame(clchFreq21.data(), clchFreq21.size());
    const TsSnapshot s3Pre = demux.snapshot();
    CHECK(s3Pre.services.empty(), "freq switch immediately cleared stale services before next media frame");
    CHECK(s3Pre.networkName.empty(), "freq switch cleared stale network name before next media frame");
    mux.feedFrame(mf2.data(), mf2.size());
    const TsSnapshot s3 = demux.snapshot();
    CHECK(s3.networkName.empty(), "freq switch did not leak old network name onto new freq");
    const TsService* f21_609 = findService(s3, 609);
    CHECK(f21_609 && f21_609->name.empty(), "freq switch cleared stale ESG name for reused ServiceID");

    // Standalone NIT-only control frame updates network name.
    const std::vector<uint8_t> nitName2 = {'N', 'E', 'W', '_', 'N', 'E', 'T'};
    const auto nitOnly = buildMfsFrame(0, {buildNitTable(21, nitName2)});
    mux.feedFrame(nitOnly.data(), nitOnly.size());
    CHECK(demux.snapshot().networkName == "NEW_NET", "standalone NIT frame updated network name");

    // Removing the only active filtered MF emits an empty PAT with new TSID immediately.
    {
        auto fCmct = makeSampleCmct();
        const auto fClch1 = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 1, fCmct)});
        const auto fEsg = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(1, 1, 1, 0, 1, gz1))}}))});
        const auto fMf6 = buildMfsFrame(6, {buildSubframe(true, true, {})});
        MfsToTs fMux;
        fMux.setMfFilter(6);
        TsDemux fDemux;
        fMux.setSink([&](const uint8_t* pk) { fDemux.feed(pk); });
        fMux.feedFrame(fClch1.data(), fClch1.size());
        fMux.feedFrame(fEsg.data(), fEsg.size());
        fMux.feedFrame(fMf6.data(), fMf6.size());
        const TsSnapshot fs1 = fDemux.snapshot();
        CHECK(findService(fs1, 605) != nullptr, "filtered MF6 populated service 605");

        std::vector<CmctMf> withoutMf6;
        for (const auto& mf : fCmct) {
            if (mf.mfId != 6) withoutMf6.push_back(mf);
        }
        const auto fClch2 = buildMfsFrame(0, {buildCmctTable(20, 2, withoutMf6)});
        fMux.feedFrame(fClch2.data(), fClch2.size());
        const TsSnapshot fs2 = fDemux.snapshot();
        CHECK(fs2.services.empty(), "removing filtered MF6 immediately cleared downstream services");
        CHECK(fs2.networkName == "CMMB_北京20频道", "same-freq removal preserved current NIT name");
    }
}

void testChainBpskThreeQuartersAndNitOnly() {
    auto cmct = makeSampleCmct();
    CmctMf mf0 = cmct[0];
    CmctMf mf1 = cmct[1];
    CmctMf mf6 = cmct[3];
    mf6.slots = {2, 3, 4, 5};
    const auto clchFrame = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 15, {mf0, mf1, mf6})});
    const auto gz = gzipStore(kSampleEsgXml);
    const auto esgFrame = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(1, 1, 1, 0, 1, gz))}}))});
    const auto bizFrame = buildMfsFrame(6, {buildSubframe(true, true, {})});
    const auto esgStream = encodeRsBlock(mf1, esgFrame);
    const auto bizStream = encodeRsBlock(mf6, bizFrame);

    // Configure Chain as BPSK 3/4 (not 1/2): CLCH probe must still decode BPSK 1/2.
    TxConfig cfg;
    cfg.mod = Modulation::Bpsk;
    cfg.rate = LdpcRate::ThreeQuarters;
    Chain chain(cfg, 2);
    chain.setBlocking(true);
    TsDemux demux;
    auto cb = [&](const uint8_t* pk, size_t n, double) {
        for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
    };
    const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchFrame.data(), clchFrame.size());
    const auto s1 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 1, true, esgStream.data(), 17280);
    chain.pushSlot(s0.data(), s0.size());
    chain.pushSlot(s1.data(), s1.size());
    for (int k = 0; k < 4; k++) {
        const auto sk = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2 + k, (k % 2) == 0,
                                           bizStream.data() + (size_t)k * 17280, 17280);
        chain.pushSlot(sk.data(), sk.size());
    }
    // Standalone NIT-only frame on slot 0 after activation.
    const std::vector<uint8_t> nitUpdated = {'B', 'J', '_', 'N', 'I', 'T', '2'};
    const auto nitFrame = buildMfsFrame(0, {buildNitTable(20, nitUpdated)});
    const auto s0Nit = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, nitFrame.data(), nitFrame.size());
    chain.pushSlot(s0Nit.data(), s0Nit.size());
    chain.flush(cb);

    const TsSnapshot snap = demux.snapshot();
    CHECK(snap.networkName == "BJ_NIT2", "BPSK 3/4 + standalone NIT got '%s'", snap.networkName.c_str());
    const TsService* sv = findService(snap, 605);
    CHECK(sv && sv->name == "CCTV-新闻", "BPSK 3/4 still activated CMCT and named 605");
}

void testReview2Regressions() {
    const auto cmct = makeSampleCmct();
    CmctMf mf0 = cmct[0];
    CmctMf mf1 = cmct[1];
    CmctMf mf6 = cmct[3];
    mf6.slots = {2, 3, 4, 5};
    const auto clchFrame = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 15, {mf0, mf1, mf6})});
    const auto gz = gzipStore(kSampleEsgXml);
    const auto esgFrame = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(1, 1, 1, 0, 1, gz))}}))});
    const auto bizFrame = buildMfsFrame(6, {buildSubframe(true, true, {})});
    const auto esgStream = encodeRsBlock(mf1, esgFrame);
    const auto bizStream = encodeRsBlock(mf6, bizFrame);

    // 1. Raw MFS callback is isolated from PacketCb.
    {
        TxConfig defCfg;
        Chain chain(defCfg, 0);
        size_t rawCalls = 0, pktCalls = 0;
        std::vector<uint8_t> rawGot;
        chain.setRawMfsCallback([&](const uint8_t* p, size_t n, double) {
            rawCalls++;
            rawGot.assign(p, p + n);
        });
        const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchFrame.data(), clchFrame.size());
        chain.pushSlot(s0.data(), s0.size());
        chain.flush([&](const uint8_t*, size_t, double) { pktCalls++; });
        CHECK(pktCalls == 0, "raw MFS mode did not invoke TS PacketCb");
        CHECK(rawCalls == 1 && rawGot == clchFrame, "raw MFS callback received exact CLCH frame");
    }

    // 2. Back-to-back CMCT reconfiguration without poll()/flush() keeps per-slot snapshots.
    {
        CmctMf mf6v2 = mf6;
        mf6v2.interleave = 2;
        mf6v2.rs = RsCode::R224;
        mf6v2.slots = {2, 3};
        mf6v2.subframes = {{1, 609}};
        const auto clchV2 = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 16, {mf0, mf6v2})});
        const auto bizStreamV2 = encodeRsBlock(mf6v2, bizFrame);   // 34,560 bytes = 2 slots

        for (int workers : {0, 2}) {
            TxConfig defCfg;
            Chain chain(defCfg, workers);
            chain.setBlocking(true);
            TsDemux demux;
            bool saw605 = false;
            auto cb = [&](const uint8_t* pk, size_t n, double) {
                for (size_t i = 0; i < n; i++) {
                    demux.feed(pk + i * 188);
                    if (!saw605 && findService(demux.snapshot(), 605) != nullptr) saw605 = true;
                }
            };
            const auto s0v1 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchFrame.data(), clchFrame.size());
            chain.pushSlot(s0v1.data(), s0v1.size());
            for (int k = 0; k < 4; k++) {
                const auto sk = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2 + k, (k % 2) == 0,
                                                   bizStream.data() + (size_t)k * 17280, 17280);
                chain.pushSlot(sk.data(), sk.size());
            }
            const auto s0v2 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchV2.data(), clchV2.size());
            chain.pushSlot(s0v2.data(), s0v2.size());
            for (int k = 0; k < 2; k++) {
                const auto sk = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2 + k, k == 0,
                                                   bizStreamV2.data() + (size_t)k * 17280, 17280);
                chain.pushSlot(sk.data(), sk.size());
            }
            chain.flush(cb);
            const TsSnapshot snap = demux.snapshot();
            CHECK(saw605, "back-to-back CMCT(%d) assembled frame 0 service 605 with old config", workers);
            CHECK(findService(snap, 609) != nullptr, "back-to-back CMCT(%d) assembled frame 1 service 609", workers);
            CHECK(findService(snap, 605) == nullptr, "back-to-back CMCT(%d) cleared old service 605", workers);
        }
    }

    // 3. Partial MF buffers are discarded across physical frame boundaries (with and without Slot 0).
    for (bool withSlot0Boundary : {true, false}) {
        TxConfig defCfg;
        Chain chain(defCfg, 0);
        TsDemux demux;
        size_t tsPkts = 0;
        auto cb = [&](const uint8_t* pk, size_t n, double) {
            tsPkts += n;
            for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
        };
        const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchFrame.data(), clchFrame.size());
        const auto s1 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 1, true, esgStream.data(), 17280);
        const auto s2 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2, true, bizStream.data(), 17280);
        const auto s3 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 3, false, bizStream.data() + 17280, 17280);
        const auto s4 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 4, true, bizStream.data() + 2 * 17280, 17280);
        const auto s5 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 5, false, bizStream.data() + 3 * 17280, 17280);
        chain.pushSlot(s0.data(), s0.size());
        chain.pushSlot(s2.data(), s2.size());
        chain.pushSlot(s3.data(), s3.size());
        if (withSlot0Boundary) chain.pushSlot(s0.data(), s0.size());
        else chain.pushSlot(s1.data(), s1.size());
        chain.pushSlot(s4.data(), s4.size());
        chain.pushSlot(s5.data(), s5.size());
        chain.flush(cb);
        CHECK(tsPkts == 0 && demux.snapshot().services.empty(),
              "frame boundary (%s) discarded partial MF", withSlot0Boundary ? "slot0" : "wrap");
    }

    // 4. CLCH probe tolerates a bad trailing LDPC codeword.
    {
        TxConfig defCfg;
        Chain chain(defCfg, 0);
        TsDemux demux;
        auto cb = [&](const uint8_t* pk, size_t n, double) {
            for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
        };
        const auto s0BadTail =
            encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchFrame.data(), clchFrame.size(), true);
        const auto s1 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 1, true, esgStream.data(), 17280);
        chain.pushSlot(s0BadTail.data(), s0BadTail.size());
        chain.pushSlot(s1.data(), s1.size());
        for (int k = 0; k < 4; k++) {
            const auto sk = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2 + k, (k % 2) == 0,
                                               bizStream.data() + (size_t)k * 17280, 17280);
            chain.pushSlot(sk.data(), sk.size());
        }
        chain.flush(cb);
        const TsSnapshot snap = demux.snapshot();
        CHECK(snap.networkName == "CMMB_北京20频道", "bad trailing CLCH cw preserved NIT name");
        const TsService* sv = findService(snap, 605);
        CHECK(sv && sv->name == "CCTV-新闻", "bad trailing CLCH cw still decoded service 605");
    }

    // 5. Control/ESG-only frames do not increment Chain::Stats::packets/bytes.
    {
        TxConfig defCfg;
        Chain chain(defCfg, 0);
        size_t cbCalls = 0;
        auto cb = [&](const uint8_t*, size_t, double) { cbCalls++; };
        const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchFrame.data(), clchFrame.size());
        const auto s1 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 1, true, esgStream.data(), 17280);
        chain.pushSlot(s0.data(), s0.size());
        chain.pushSlot(s1.data(), s1.size());
        chain.flush(cb);
        const Chain::Stats stCtrl = chain.stats();
        CHECK(cbCalls == 0 && stCtrl.packets == 0 && stCtrl.bytes == 0,
              "control+ESG only left stats zero (calls=%zu pkts=%llu bytes=%llu)", cbCalls,
              (unsigned long long)stCtrl.packets, (unsigned long long)stCtrl.bytes);
        for (int k = 0; k < 4; k++) {
            const auto sk = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2 + k, (k % 2) == 0,
                                               bizStream.data() + (size_t)k * 17280, 17280);
            chain.pushSlot(sk.data(), sk.size());
        }
        chain.flush(cb);
        const Chain::Stats stBiz = chain.stats();
        CHECK(cbCalls > 0 && stBiz.packets > 0 && stBiz.bytes == stBiz.packets * 188,
              "business TS updated packets/bytes accurately (pkts=%llu bytes=%llu)",
              (unsigned long long)stBiz.packets, (unsigned long long)stBiz.bytes);
    }
}

void testReview3Regressions() {
    const auto cmct = makeSampleCmct();
    CmctMf mf0 = cmct[0];
    CmctMf mf1 = cmct[1];
    CmctMf mf6 = cmct[3];
    mf6.slots = {2, 3, 4, 5};
    const auto clchFrame = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 15, {mf0, mf1, mf6})});
    const auto gz = gzipStore(kSampleEsgXml);
    const auto esgFrame = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(1, 1, 1, 0, 1, gz))}}))});
    const auto bizFrame = buildMfsFrame(6, {buildSubframe(true, true, {})});
    const auto esgStream = encodeRsBlock(mf1, esgFrame);
    const auto bizStream = encodeRsBlock(mf6, bizFrame);

    // 1. Non-blocking duplicate CMCT decoded mid-MF must not bump cmctGen or drop the MF.
    {
        TxConfig defCfg;
        Chain chain(defCfg, 1);
        chain.setBlocking(false);
        TsDemux demux;
        auto cb = [&](const uint8_t* pk, size_t n, double) {
            for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
        };
        const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchFrame.data(), clchFrame.size());
        chain.pushSlot(s0.data(), s0.size());
        chain.flush(cb);
        const uint64_t baseOk = chain.stats().codewordsOk;
        // Also verifies Finding 6: QPSK default probing BPSK 1/2 CLCH reports 15 codewords, not 30.
        CHECK(baseOk == 15 && chain.stats().codewordsBad == 0,
              "CLCH probe reported %llu ok / %llu bad (expected 15 / 0)",
              (unsigned long long)baseOk, (unsigned long long)chain.stats().codewordsBad);

        chain.pauseWorkerForTest(true);
        chain.pushSlot(s0.data(), s0.size());
        const auto s2 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2, true, bizStream.data(), 17280);
        chain.pushSlot(s2.data(), s2.size());
        chain.pauseWorkerForTest(false);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
        while (chain.stats().codewordsOk < baseOk + 45 && std::chrono::steady_clock::now() < deadline) {
            chain.poll(cb);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        CHECK(chain.stats().codewordsOk >= baseOk + 45, "duplicate CLCH + slot 2 decoded before slot 3");
        for (int k = 1; k < 4; k++) {
            const auto sk = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2 + k, (k % 2) == 0,
                                               bizStream.data() + (size_t)k * 17280, 17280);
            chain.pushSlot(sk.data(), sk.size());
        }
        chain.flush(cb);
        const TsSnapshot snap = demux.snapshot();
        CHECK(findService(snap, 605) != nullptr, "duplicate CMCT mid-MF did not drop service 605");
    }

    // 2. Valid CMCT revoking all business MFs clears old routing.
    {
        TxConfig defCfg;
        Chain chain(defCfg, 0);
        TsDemux demux;
        auto cb = [&](const uint8_t* pk, size_t n, double) {
            for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
        };
        const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchFrame.data(), clchFrame.size());
        const auto revoke = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 16, {mf0})});
        const auto s0Revoke = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, revoke.data(), revoke.size());
        chain.pushSlot(s0.data(), s0.size());
        chain.pushSlot(s0Revoke.data(), s0Revoke.size());
        for (int k = 0; k < 4; k++) {
            const auto sk = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2 + k, (k % 2) == 0,
                                               bizStream.data() + (size_t)k * 17280, 17280);
            chain.pushSlot(sk.data(), sk.size());
        }
        chain.flush(cb);
        CHECK(demux.snapshot().services.empty(), "CMCT revoking all business MFs cleared old routing");
    }

    // 3. Fallback program number skips real CMCT ServiceIDs and does not borrow ESG names.
    {
        CmctMf m9;
        m9.mfId = 9;
        m9.slots = {6};
        m9.subframes = {{1, 2002}};   // subframe 2 missing -> default fallback 1000 + 9*16 + 1 = 1145
        CmctMf m2;
        m2.mfId = 2;
        m2.slots = {7};
        m2.subframes = {{1, 1145}};   // real ServiceID collides with MF9's default fallback
        const auto c = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 1, {mf0, mf1, m2, m9})});
        const std::string xml =
            "<ESGDATA>"
            "<Service ServiceID=\"2002\"><ServiceNameStr>RADIO_2002</ServiceNameStr></Service>"
            "<Service ServiceID=\"1145\"><ServiceNameStr>REAL_1145</ServiceNameStr></Service>"
            "</ESGDATA>";
        const auto e = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(1, 1, 0, 0, 1, {xml.begin(), xml.end()}))}}))});
        const auto f9 = buildMfsFrame(9, {buildSubframe(false, true, {}), buildSubframe(false, true, {})});
        const auto f2 = buildMfsFrame(2, {buildSubframe(true, true, {})});
        MfsToTs mux;
        TsDemux demux;
        mux.setSink([&](const uint8_t* pk) { demux.feed(pk); });
        mux.feedFrame(c.data(), c.size());
        mux.feedFrame(e.data(), e.size());
        mux.feedFrame(f9.data(), f9.size());
        const TsSnapshot pre = demux.snapshot();
        CHECK(findService(pre, 1145) == nullptr, "fallback program number did not reserve CMCT ServiceID 1145");
        const TsService* fb = findService(pre, 1146);
        CHECK(fb && fb->name.empty(), "fallback program number got 1146 without ESG name");
        mux.feedFrame(f2.data(), f2.size());
        const TsSnapshot post = demux.snapshot();
        const TsService* real = findService(post, 1145);
        CHECK(real && real->name == "REAL_1145", "real CMCT ServiceID 1145 kept its id and ESG name");
    }

    // 4. Periodic SDT/NIT re-emission triggers even when every subframe emits 2 AUs (always even).
    {
        MfsToTs mux;
        TsDemux lateDemux;
        bool feedLate = false;
        mux.setSink([&](const uint8_t* pk) {
            if (feedLate) lateDemux.feed(pk);
        });
        mux.feedFrame(clchFrame.data(), clchFrame.size());
        mux.feedFrame(esgFrame.data(), esgFrame.size());
        mux.feedFrame(bizFrame.data(), bizFrame.size());
        feedLate = true;
        for (int i = 0; i < 19; i++) mux.feedFrame(bizFrame.data(), bizFrame.size());
        const TsSnapshot lateSnap = lateDemux.snapshot();
        CHECK(lateSnap.networkName == "CMMB_北京20频道", "late-joining demux got periodic NIT");
        const TsService* sv = findService(lateSnap, 605);
        CHECK(sv && sv->name == "CCTV-新闻", "late-joining demux got periodic SDT name");
    }

    // 5. Re-entrant setRawMfsCallback({}) inside callback does not deadlock.
    {
        TxConfig defCfg;
        Chain chain(defCfg, 0);
        size_t rawCalls = 0;
        chain.setRawMfsCallback([&](const uint8_t*, size_t, double) {
            rawCalls++;
            chain.setRawMfsCallback({});
        });
        TsDemux demux;
        auto cb = [&](const uint8_t* pk, size_t n, double) {
            for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
        };
        const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchFrame.data(), clchFrame.size());
        const auto s1 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 1, true, esgStream.data(), 17280);
        // Only ONE Slot 0 is sent (captured by rawMfsCb before unregistering); metadata must stay synced.
        chain.pushSlot(s0.data(), s0.size());
        chain.flush(cb);
        chain.pushSlot(s1.data(), s1.size());
        for (int k = 0; k < 4; k++) {
            const auto sk = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2 + k, (k % 2) == 0,
                                               bizStream.data() + (size_t)k * 17280, 17280);
            chain.pushSlot(sk.data(), sk.size());
        }
        chain.flush(cb);
        const TsSnapshot snap = demux.snapshot();
        const TsService* sv = findService(snap, 605);
        CHECK(rawCalls == 1 && snap.networkName == "CMMB_北京20频道" && sv && sv->name == "CCTV-新闻",
              "re-entrant raw callback unregister kept control tables synced and resumed TS cleanly");
    }

    // 7. ESG pay -> free clears TsService::caFlag.
    {
        MfsToTs mux;
        TsDemux demux;
        mux.setSink([&](const uint8_t* pk) { demux.feed(pk); });
        mux.feedFrame(clchFrame.data(), clchFrame.size());
        const std::string xmlPay =
            "<ESGDATA><Service ServiceID=\"605\"><ServiceNameStr>CCTV-新闻</ServiceNameStr><forFree>false</forFree></Service></ESGDATA>";
        const auto ePay = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(1, 1, 0, 0, 1, {xmlPay.begin(), xmlPay.end()}))}}))});
        mux.feedFrame(ePay.data(), ePay.size());
        mux.feedFrame(bizFrame.data(), bizFrame.size());
        const TsSnapshot sPay = demux.snapshot();
        const TsService* svPay = findService(sPay, 605);
        CHECK(svPay && svPay->caFlag, "ESG forFree=false set caFlag");

        // Partial ESG updates omitting <forFree> must keep existing caFlag=true.
        const std::string xmlNameOnly =
            "<ESGDATA><Service ServiceID=\"605\"><ServiceNameStr>CCTV-新闻HD</ServiceNameStr></Service></ESGDATA>";
        const auto eNameOnly = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(2, 1, 0, 0, 1, {xmlNameOnly.begin(), xmlNameOnly.end()}))}}))});
        mux.feedFrame(eNameOnly.data(), eNameOnly.size());
        const TsSnapshot sNameOnly = demux.snapshot();
        const TsService* svNameOnly = findService(sNameOnly, 605);
        CHECK(svNameOnly && svNameOnly->name == "CCTV-新闻HD" && svNameOnly->caFlag,
              "ESG name-only update without <forFree> preserved caFlag");

        const std::string xmlEmptySvc = "<ESGDATA><Service ServiceID=\"605\"/></ESGDATA>";
        const auto eEmptySvc = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(3, 1, 0, 0, 1, {xmlEmptySvc.begin(), xmlEmptySvc.end()}))}}))});
        mux.feedFrame(eEmptySvc.data(), eEmptySvc.size());
        const TsSnapshot sEmptySvc = demux.snapshot();
        const TsService* svEmptySvc = findService(sEmptySvc, 605);
        CHECK(svEmptySvc && svEmptySvc->caFlag, "empty ESG <Service> without <forFree> preserved caFlag");

        const std::string xmlFree =
            "<ESGDATA><Service ServiceID=\"605\"><ServiceNameStr>CCTV-新闻</ServiceNameStr><forFree>true</forFree></Service></ESGDATA>";
        const auto eFree = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(4, 1, 0, 0, 1, {xmlFree.begin(), xmlFree.end()}))}}))});
        mux.feedFrame(eFree.data(), eFree.size());
        const TsSnapshot sFree = demux.snapshot();
        const TsService* svFree = findService(sFree, 605);
        CHECK(svFree && !svFree->caFlag, "ESG forFree=true cleared caFlag");
    }
}

void testReview4Regressions() {
    const auto cmct = makeSampleCmct();
    CmctMf mf0 = cmct[0];
    CmctMf mf1 = cmct[1];
    CmctMf mf6 = cmct[3];
    mf6.slots = {2, 3, 4, 5};
    const auto clchFrame = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 15, {mf0, mf1, mf6})});
    const auto gz = gzipStore(kSampleEsgXml);
    const auto esgFrame = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(1, 1, 1, 0, 1, gz))}}))});
    const auto bizFrame = buildMfsFrame(6, {buildSubframe(true, true, {})});

    // 1. Non-blocking mode rejects a single-slot MF enqueued under an older CMCT after collect() sees revocation.
    {
        CmctMf mf6Single = mf6;
        mf6Single.interleave = 1;
        mf6Single.rs = RsCode::R192;
        mf6Single.slots = {2};
        mf6Single.subframes = {{1, 605}};
        const auto singleStream = encodeRsBlock(mf6Single, bizFrame);   // 17,280 bytes = 1 slot
        const auto clchV1 = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 1, {mf0, mf6Single})});
        const auto clchRevoke = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 2, {mf0})});
        const auto s0v1 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchV1.data(), clchV1.size());
        const auto s0Rev = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchRevoke.data(), clchRevoke.size());
        const auto s2 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2, true, singleStream.data(), 17280);

        TxConfig defCfg;
        Chain chain(defCfg, 1);
        chain.setBlocking(false);
        TsDemux demux;
        auto cb = [&](const uint8_t* pk, size_t n, double) {
            for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
        };
        chain.pushSlot(s0v1.data(), s0v1.size());
        chain.flush(cb);
        chain.pauseWorkerForTest(true);
        chain.pushSlot(s0Rev.data(), s0Rev.size());
        chain.pushSlot(s2.data(), s2.size());   // queued with old v1 routedMf before s0Rev decodes
        chain.pauseWorkerForTest(false);
        chain.flush(cb);
        CHECK(demux.snapshot().services.empty(), "revoked single-slot MF queued under old CMCT was rejected");
    }

    // 2. Concurrent consecutive Slot 0 frames keep the newer CMCT active.
    {
        CmctMf mf6v2 = mf6;
        mf6v2.interleave = 1;
        mf6v2.rs = RsCode::R192;
        mf6v2.slots = {3};
        mf6v2.subframes = {{1, 609}};
        const auto singleStreamV2 = encodeRsBlock(mf6v2, bizFrame);
        const auto clchV2 = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 2, {mf0, mf6v2})});
        const auto s0v1 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchFrame.data(), clchFrame.size());
        const auto s0v2 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchV2.data(), clchV2.size());
        const auto s3 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 3, true, singleStreamV2.data(), 17280);

        TxConfig defCfg;
        Chain chain(defCfg, 2);
        chain.setBlocking(true);
        TsDemux demux;
        auto cb = [&](const uint8_t* pk, size_t n, double) {
            for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
        };
        chain.pushSlot(s0v1.data(), s0v1.size());
        chain.pushSlot(s0v2.data(), s0v2.size());
        chain.pushSlot(s3.data(), s3.size());
        chain.flush(cb);
        const TsSnapshot snap = demux.snapshot();
        CHECK(findService(snap, 609) != nullptr && findService(snap, 605) == nullptr,
              "consecutive Slot 0 frames kept newer CMCT v2 active");
    }

    // 3. Same-freqNo switch with different networkId clears ESG, CA, and services.
    {
        MfsToTs mux;
        TsDemux demux;
        mux.setSink([&](const uint8_t* pk) { demux.feed(pk); });
        const std::vector<uint8_t> netA = {'N', 'E', 'T', '_', 'A'};
        const std::vector<uint8_t> netB = {'N', 'E', 'T', '_', 'B'};
        const auto cA = buildMfsFrame(0, {buildNitTable(20, netA), buildCmctTable(20, 1, {mf0, mf1, mf6})});
        const std::string xmlA =
            "<ESGDATA><Service ServiceID=\"605\"><ServiceNameStr>OLD_A</ServiceNameStr><forFree>false</forFree></Service></ESGDATA>";
        const auto eA = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(1, 1, 0, 0, 1, {xmlA.begin(), xmlA.end()}))}}))});
        mux.feedFrame(cA.data(), cA.size());
        mux.feedFrame(eA.data(), eA.size());
        mux.feedFrame(bizFrame.data(), bizFrame.size());
        const TsSnapshot sA = demux.snapshot();
        const TsService* svA = findService(sA, 605);
        CHECK(sA.networkName == "NET_A" && svA && svA->name == "OLD_A" && svA->caFlag, "network 20 populated OLD_A");

        const auto cB = buildMfsFrame(0, {buildNitTable(21, netB), buildCmctTable(20, 1, {mf0, mf1, mf6})});
        mux.feedFrame(cB.data(), cB.size());
        const TsSnapshot sBPre = demux.snapshot();
        CHECK(sBPre.services.empty() && sBPre.networkName == "NET_B",
              "same-freq networkId switch immediately cleared services and updated NIT");
        mux.feedFrame(bizFrame.data(), bizFrame.size());
        const TsSnapshot sB = demux.snapshot();
        const TsService* svB = findService(sB, 605);
        CHECK(svB && svB->name.empty() && !svB->caFlag,
              "same-freq networkId switch cleared stale ESG name and CA flag");
    }

    // 4. Fallback program number promoted to formal CMCT ServiceID publishes SDT.
    {
        CmctMf m9;
        m9.mfId = 9;
        m9.slots = {6};
        m9.subframes = {{1, 2002}};   // subframe 2 gets fallback 1145
        const auto c1 = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 1, {mf0, mf1, m9})});
        const std::string xml =
            "<ESGDATA>"
            "<Service ServiceID=\"2002\"><ServiceNameStr>RADIO_2002</ServiceNameStr></Service>"
            "<Service ServiceID=\"1145\"><ServiceNameStr>FORMAL_1145</ServiceNameStr></Service>"
            "</ESGDATA>";
        const auto e = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(1, 1, 0, 0, 1, {xml.begin(), xml.end()}))}}))});
        const auto f9 = buildMfsFrame(9, {buildSubframe(false, true, {}), buildSubframe(false, true, {})});
        MfsToTs mux;
        TsDemux demux;
        mux.setSink([&](const uint8_t* pk) { demux.feed(pk); });
        mux.feedFrame(c1.data(), c1.size());
        mux.feedFrame(e.data(), e.size());
        mux.feedFrame(f9.data(), f9.size());
        const TsSnapshot pre = demux.snapshot();
        const TsService* fbPre = findService(pre, 1145);
        CHECK(fbPre && fbPre->name.empty(), "fallback 1145 initially skipped SDT");

        m9.subframes = {{1, 2002}, {2, 1145}};
        const auto c2 = buildMfsFrame(0, {buildCmctTable(20, 2, {mf0, mf1, m9})});
        mux.feedFrame(c2.data(), c2.size());
        const TsSnapshot post = demux.snapshot();
        const TsService* fbPost = findService(post, 1145);
        CHECK(fbPost && fbPost->name == "FORMAL_1145", "promoted formal ServiceID 1145 published SDT immediately");
    }

    // 6. Explicit empty NIT (nameLen=0) clears downstream networkName.
    {
        MfsToTs mux;
        TsDemux demux;
        mux.setSink([&](const uint8_t* pk) { demux.feed(pk); });
        mux.feedFrame(clchFrame.data(), clchFrame.size());
        mux.feedFrame(bizFrame.data(), bizFrame.size());
        CHECK(demux.snapshot().networkName == "CMMB_北京20频道", "initial NIT name present");
        const auto emptyNit = buildMfsFrame(0, {buildNitTable(20, {})});
        mux.feedFrame(emptyNit.data(), emptyNit.size());
        CHECK(demux.snapshot().networkName.empty(), "explicit empty NIT cleared downstream networkName");
    }

    // 7. XML encoding declaration with whitespace around '=' converts GB2312/GB18030 properly.
    {
        const std::string prefix =
            "<?xml version=\"1.0\" encoding = \"GB2312\"?>"
            "<ESGDATA><Service ServiceID=\"605\"><ServiceNameStr>CCTV-";
        const std::string suffix = "</ServiceNameStr></Service></ESGDATA>";
        std::vector<uint8_t> xmlGb(prefix.begin(), prefix.end());
        xmlGb.insert(xmlGb.end(), {0xD0, 0xC2, 0xCE, 0xC5});   // GB18030 "新闻"
        xmlGb.insert(xmlGb.end(), suffix.begin(), suffix.end());
        const auto eGb = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(1, 1, 0, 0, 1, xmlGb))}}))});
        MfsToTs mux;
        TsDemux demux;
        mux.setSink([&](const uint8_t* pk) { demux.feed(pk); });
        mux.feedFrame(clchFrame.data(), clchFrame.size());
        mux.feedFrame(eGb.data(), eGb.size());
        mux.feedFrame(bizFrame.data(), bizFrame.size());
        const TsSnapshot snap = demux.snapshot();
        const TsService* sv = findService(snap, 605);
        CHECK(sv && sv->name == "CCTV-新闻", "GB2312 XML with spaces around '=' decoded name");
    }
}

void testReview5Regressions() {
    const auto cmct = makeSampleCmct();
    CmctMf mf0 = cmct[0];
    CmctMf mf1 = cmct[1];
    CmctMf mf6 = cmct[3];
    mf6.slots = {2, 3, 4, 5};
    CmctMf mf6Single = mf6;
    mf6Single.interleave = 1;
    mf6Single.rs = RsCode::R192;
    mf6Single.slots = {2};
    mf6Single.subframes = {{1, 605}};
    const auto clchFrame = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 15, {mf0, mf1, mf6})});
    const auto bizFrame = buildMfsFrame(6, {buildSubframe(true, true, {})});
    const auto bizStream = encodeRsBlock(mf6, bizFrame);
    const auto singleStream = encodeRsBlock(mf6Single, bizFrame);

    // 1. Standalone NIT networkId change clears old CMCT mappings and slot routing.
    {
        TxConfig defCfg;
        Chain chain(defCfg, 0);
        TsDemux demux;
        auto cb = [&](const uint8_t* pk, size_t n, double) {
            for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
        };
        const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchFrame.data(), clchFrame.size());
        chain.pushSlot(s0.data(), s0.size());
        for (int k = 0; k < 4; k++) {
            const auto sk = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2 + k, (k % 2) == 0,
                                               bizStream.data() + (size_t)k * 17280, 17280);
            chain.pushSlot(sk.data(), sk.size());
        }
        chain.flush(cb);
        CHECK(findService(demux.snapshot(), 605) != nullptr, "net 20 initially created service 605");

        const std::vector<uint8_t> netB = {'N', 'E', 'T', '_', 'B'};
        const auto nit21Only = buildMfsFrame(0, {buildNitTable(21, netB)});
        const auto s0Nit21 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, nit21Only.data(), nit21Only.size());
        chain.pushSlot(s0Nit21.data(), s0Nit21.size());
        for (int k = 0; k < 4; k++) {
            const auto sk = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2 + k, (k % 2) == 0,
                                               bizStream.data() + (size_t)k * 17280, 17280);
            chain.pushSlot(sk.data(), sk.size());
        }
        chain.flush(cb);
        CHECK(demux.snapshot().services.empty(), "standalone NIT networkId change invalidated old CMCT routing");
    }

    // 2. Non-blocking pre-CMCT legacy tasks queued before first Slot 0 decoded are rejected once CMCT activates.
    {
        const auto clchEmpty = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 1, {mf0})});
        const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchEmpty.data(), clchEmpty.size());
        std::vector<uint8_t> legacyPayload(2 * 17280, 0);
        for (size_t off = 0; off + 188 <= legacyPayload.size(); off += 188) {
            legacyPayload[off] = 0x47;
            legacyPayload[off + 1] = 0x00;
            legacyPayload[off + 2] = 0x00;
            legacyPayload[off + 3] = 0x10;
        }
        const auto s2 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2, true, legacyPayload.data(), 17280);
        const auto s3 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 3, false, legacyPayload.data() + 17280, 17280);

        TxConfig defCfg;
        Chain chain(defCfg, 1);
        chain.setBlocking(false);
        size_t tsPkts = 0;
        chain.pauseWorkerForTest(true);
        chain.pushSlot(s0.data(), s0.size());
        chain.pushSlot(s2.data(), s2.size());
        chain.pushSlot(s3.data(), s3.size());
        chain.pauseWorkerForTest(false);
        chain.flush([&](const uint8_t*, size_t n, double) { tsPkts += n; });
        CHECK(tsPkts == 0, "pre-CMCT legacy tasks rejected after CMCT activation (got %zu pkts)", tsPkts);
    }

    // 3. finishCmctMf() rejects foreign hdrMf != mf.mfId (including foreign MF_ID=0).
    {
        const auto clchSingle = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 1, {mf0, mf6Single})});
        const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchSingle.data(), clchSingle.size());
        const auto foreignMf7 = buildMfsFrame(7, {buildSubframe(true, true, {})});
        const auto foreignMf7Stream = encodeRsBlock(mf6Single, foreignMf7);
        const std::vector<uint8_t> badNit = {'F', 'O', 'R', 'E', 'I', 'G', 'N', '_', 'N', 'I', 'T'};
        const auto foreignMf0 = buildMfsFrame(0, {buildNitTable(99, badNit)});
        const auto foreignMf0Stream = encodeRsBlock(mf6Single, foreignMf0);

        TxConfig defCfg;
        Chain chain(defCfg, 0);
        TsDemux demux;
        auto cb = [&](const uint8_t* pk, size_t n, double) {
            for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
        };
        chain.pushSlot(s0.data(), s0.size());
        const auto s2Mf7 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2, true, foreignMf7Stream.data(), 17280);
        chain.pushSlot(s2Mf7.data(), s2Mf7.size());
        const auto s2Mf0 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2, true, foreignMf0Stream.data(), 17280);
        chain.pushSlot(s2Mf0.data(), s2Mf0.size());
        chain.flush(cb);
        const TsSnapshot snap = demux.snapshot();
        CHECK(snap.services.empty() && snap.networkName.empty(), "foreign MF_ID=7 and MF_ID=0 inside MF6 slot rejected");
    }

    // 4. Uncorrectable RS block in finishCmctMf() is dropped instead of emitting corrupted media.
    {
        const auto clchSingle = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 1, {mf0, mf6Single})});
        const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, clchSingle.data(), clchSingle.size());
        std::vector<uint8_t> badStream = singleStream;
        // Corrupt 40 columns of row 0 in the payload region (RS(240,192) corrects at most 24 byte errors).
        for (size_t c = 0; c < 40; c++) badStream[(100 + c) * 72 + 0] ^= 0xFF;
        const auto s2Bad = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2, true, badStream.data(), 17280);

        TxConfig defCfg;
        Chain chain(defCfg, 0);
        TsDemux demux;
        auto cb = [&](const uint8_t* pk, size_t n, double) {
            for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
        };
        chain.pushSlot(s0.data(), s0.size());
        chain.pushSlot(s2Bad.data(), s2Bad.size());
        chain.flush(cb);
        const Chain::Stats st = chain.stats();
        CHECK(st.rsBlocksBad > 0 && st.packets == 0 && demux.snapshot().services.empty(),
              "uncorrectable RS block dropped (rsBad=%llu pkts=%llu)",
              (unsigned long long)st.rsBlocksBad, (unsigned long long)st.packets);
    }

    // 5. netIdChanged on FIRST CMCT clears pre-CMCT ESG cache.
    {
        MfsToTs mux;
        TsDemux demux;
        mux.setSink([&](const uint8_t* pk) { demux.feed(pk); });
        const std::vector<uint8_t> netA = {'N', 'E', 'T', '_', 'A'};
        const std::vector<uint8_t> netB = {'N', 'E', 'T', '_', 'B'};
        const auto nitA = buildMfsFrame(0, {buildNitTable(20, netA)});
        const std::string xmlA =
            "<ESGDATA><Service ServiceID=\"605\"><ServiceNameStr>OLD_A</ServiceNameStr><forFree>false</forFree></Service></ESGDATA>";
        const auto esgA = buildMfsFrame(1, {buildSubframe(false, false, buildDataSection({{0, wrapMode2Block(2, 0, buildEsgSection(1, 1, 0, 0, 1, {xmlA.begin(), xmlA.end()}))}}))});
        mux.feedFrame(nitA.data(), nitA.size());
        mux.feedFrame(esgA.data(), esgA.size());
        const auto cB = buildMfsFrame(0, {buildNitTable(21, netB), buildCmctTable(20, 1, {mf0, mf1, mf6})});
        mux.feedFrame(cB.data(), cB.size());
        mux.feedFrame(bizFrame.data(), bizFrame.size());
        const TsSnapshot snap = demux.snapshot();
        const TsService* sv = findService(snap, 605);
        CHECK(snap.networkName == "NET_B" && sv && sv->name.empty() && !sv->caFlag,
              "first CMCT with changed networkId cleared pre-CMCT ESG cache");
    }

    // 6. Chain::slotConfig() reports dynamic CMCT modulation/rate/RS and unassigned slots.
    {
        CmctMf mfQam16;
        mfQam16.mfId = 6;
        mfQam16.mod = Modulation::Qam16;
        mfQam16.ldpc = LdpcRate::ThreeQuarters;
        mfQam16.rs = RsCode::R176;
        mfQam16.interleave = 3;
        mfQam16.scrambler = 0;
        mfQam16.slots = {2, 3};
        mfQam16.subframes = {{1, 605}};
        const auto c16 = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 1, {mf0, mfQam16})});
        const auto s0 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, c16.data(), c16.size());
        TxConfig defCfg;
        Chain chain(defCfg, 0);
        chain.pushSlot(s0.data(), s0.size());
        chain.flush([](const uint8_t*, size_t, double) {});
        TxConfig sc;
        double mbps = -1.0;
        CHECK(chain.slotConfig(0, sc, &mbps) && sc.mod == Modulation::Bpsk && sc.rate == LdpcRate::Half &&
                  sc.rs == RsCode::R240 && mbps > 0.0,
              "slotConfig(0) reported BPSK 1/2 RS(240,240) and mux bitrate %.3f", mbps);
        CHECK(chain.slotConfig(2, sc, &mbps) && sc.mod == Modulation::Qam16 &&
                  sc.rate == LdpcRate::ThreeQuarters && sc.rs == RsCode::R176,
              "slotConfig(2) reported 16QAM 3/4 RS(240,176)");
        CHECK(!chain.slotConfig(39, sc, &mbps), "slotConfig(39) reported unassigned");
    }

    // 7. Unrelated MF7 route change mid-MF6 does not clear MF6's in-progress buffer.
    {
        CmctMf mf7v1;
        mf7v1.mfId = 7;
        mf7v1.mod = Modulation::Qpsk;
        mf7v1.ldpc = LdpcRate::Half;
        mf7v1.rs = RsCode::R192;
        mf7v1.interleave = 1;
        mf7v1.slots = {6};
        mf7v1.subframes = {{1, 607}};
        CmctMf mf7v2 = mf7v1;
        mf7v2.slots = {7};
        const auto cV1 = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 1, {mf0, mf6, mf7v1})});
        const auto cV2 = buildMfsFrame(0, {buildNitTable(20, kNitNameGb), buildCmctTable(20, 2, {mf0, mf6, mf7v2})});
        const auto s0v1 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, cV1.data(), cV1.size());
        const auto s0v2 = encodeSlotCarriers(Modulation::Bpsk, LdpcRate::Half, 0, true, cV2.data(), cV2.size());

        TxConfig defCfg;
        Chain chain(defCfg, 1);
        chain.setBlocking(false);
        TsDemux demux;
        auto cb = [&](const uint8_t* pk, size_t n, double) {
            for (size_t i = 0; i < n; i++) demux.feed(pk + i * 188);
        };
        chain.pushSlot(s0v1.data(), s0v1.size());
        chain.flush(cb);
        const uint64_t baseOk = chain.stats().codewordsOk;

        chain.pauseWorkerForTest(true);
        chain.pushSlot(s0v2.data(), s0v2.size());
        const auto s2 = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2, true, bizStream.data(), 17280);
        chain.pushSlot(s2.data(), s2.size());
        chain.pauseWorkerForTest(false);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
        while (chain.stats().codewordsOk < baseOk + 45 && std::chrono::steady_clock::now() < deadline) {
            chain.poll(cb);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        CHECK(chain.stats().codewordsOk >= baseOk + 45, "MF7-changing CLCH + MF6 slot 2 decoded before slot 3");
        for (int k = 1; k < 4; k++) {
            const auto sk = encodeSlotCarriers(Modulation::Qpsk, LdpcRate::Half, 2 + k, (k % 2) == 0,
                                               bizStream.data() + (size_t)k * 17280, 17280);
            chain.pushSlot(sk.data(), sk.size());
        }
        chain.flush(cb);
        CHECK(findService(demux.snapshot(), 605) != nullptr,
              "unrelated MF7 route change mid-MF6 kept MF6 buffer intact");
    }
}

} // namespace

int main() {
    testMfsClchEsgAndRadio();
    testHostileInputs();
    testRemapAndSubframeOrder();
    testChainEndToEnd();
    testChainBpskThreeQuartersAndNitOnly();
    testReview2Regressions();
    testReview3Regressions();
    testReview4Regressions();
    testReview5Regressions();
    return testSummary("cmmb_names");
}
