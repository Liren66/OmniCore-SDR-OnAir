// CMMB (GY/T 220.2 / GY/T 220.3 / GY/Z 234): multiplex-frame demux to an MPEG-TS the TV player
// already consumes. Parses CLCH (NIT/CMCT) and ESG service tables into DVB NIT/SDT.
//
// Real IQ (QPSK business frames) carries Mode-2 multiplex blocks (0x55…) whose video payloads are
// RFC 3984 H.264. Audio algo (GY/Z 234): 0=DRA, 1=HE-AAC, 2=AAC; HE-AAC/AAC remux to ADTS in the TS;
// DRA (algo 0) remuxes as stream_type 0x14 + DRA1 when the Mode-2 RTP payload yields 0x7FFF frames.
#pragma once
#include "dect2/cmmb/cmmb_defs.h"
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace dect2::cmmb {

struct CmctSubframe {
    int subframeId = 0;   // 1-based subframe index in CMCT
    int serviceId = 0;    // 16-bit CMMB ServiceID
};

struct CmctMf {
    int mfId = -1;
    RsCode rs = RsCode::R240;
    int interleave = 1;   // GY/T 220.1 Table 2 mode 1..3
    LdpcRate ldpc = LdpcRate::Half;
    Modulation mod = Modulation::Qpsk;
    bool modValid = true;
    bool ldpcValid = true;
    int scrambler = 0;    // 0..7
    std::vector<int> slots;
    std::vector<CmctSubframe> subframes;
};

struct ClchInfo {
    bool hasNit = false;
    int networkId = 0;
    std::string networkName;   // UTF-8
    bool hasCmct = false;
    int freqNo = 0;
    int cmctVersion = -1;
    std::vector<CmctMf> mfs;
};

// Parse a GY/T 220.2 MF_ID=0 control multiplex frame (header + CRC-checked NIT/CMCT tables).
bool parseClchFrame(const uint8_t* mfs, size_t n, ClchInfo& out);

// GY/T 220.1 Table 2: byte interleaver rows MI for interleave mode (1..3) and LDPC rate.
// Half: {72, 144, 288}; ThreeQuarters: {108, 216, 432}.
int byteInterleaverRowsMode(int interleaveMode, LdpcRate rate);

struct MfsToTsStats {
    uint64_t frames = 0;       // CRC-valid multiplex frames fed
    uint64_t subframes = 0;    // subframe headers that CRC-checked
    uint64_t videoAus = 0;     // H.264 access units remuxed
    uint64_t audioAus = 0;     // audio access units remuxed (AAC ADTS or DRA)
    uint64_t tsPackets = 0;    // 188-byte packets emitted
    uint64_t mfIdMask = 0;     // bit i set when MF_ID i was seen with video/audio
    uint64_t clchFrames = 0;   // CRC-valid MF_ID=0 control frames parsed
    uint64_t esgServices = 0;  // distinct ESG services with a name
};

// One remuxer: feed complete GY/T 220.2 multiplex frames; get 188-byte TS packets out.
class MfsToTs {
public:
    using Sink = std::function<void(const uint8_t* packet188)>;
    void setSink(Sink cb) { sink_ = std::move(cb); }
    // -1: every MF_ID that carries video/audio; else only that identifier (CLCH and ESG are still parsed).
    void setMfFilter(int mfId) { mfFilter_ = mfId; }
    void reset();
    // Returns false when the buffer is not a CRC-valid multiplex frame.
    bool feedFrame(const uint8_t* mfs, size_t n);
    // Parses CLCH and ESG metadata without creating programs or emitting TS packets.
    bool feedMetadataOnly(const uint8_t* mfs, size_t n);
    MfsToTsStats stats() const { return st_; }

private:
    struct EsgService {
        std::string name;
        bool freeCa = false;
    };
    struct EsgBlock {
        int total = 0;
        int coding = -1;
        size_t bytes = 0;
        std::map<int, std::vector<uint8_t>> sections;
    };
    struct ProgramInfo {
        int progNum = 0;
        int pmtPid = 0;
        int vPid = 0;
        int aPid = 0;
        bool hasVideo = false;
        bool hasAudio = false;
        bool fromCmct = false;
        int audioStreamType = 0;   // 0x0F ADTS AAC or 0x14 DRA
    };

    Sink sink_;
    int mfFilter_ = -1;
    MfsToTsStats st_;
    int cc_[8192] = {};
    int patVersion_ = 0;
    int pmtVersion_ = 0;
    int sdtVersion_ = 0;
    int nitVersion_ = 0;
    int tsid_ = 1;
    int onid_ = 0x434D;
    bool cmctActive_ = false;
    int cmctFreqNo_ = -1;
    int tsidGen_ = 0;
    int nitNetworkId_ = 0;
    bool haveNit_ = false;
    std::string networkName_;
    std::map<int, std::vector<int>> cmctSubs_;   // MF_ID -> ServiceIDs in subframe order
    std::map<int, EsgService> esgServices_;
    std::map<int, EsgBlock> esgBlocks_;
    std::vector<int> esgBlockOrder_;
    std::map<int, ProgramInfo> programs_;        // key = (mfId << 4) | subIdx
    int nextExtraPid_ = 0;
    uint64_t lastTableAus_ = 0;

    bool applyClch(const ClchInfo& info, bool& muxInvalidated);
    void parseDataSection(const uint8_t* d, size_t n, bool& esgChanged);
    bool parseEsgSection(const uint8_t* s, size_t n, bool& esgChanged);
    ProgramInfo* ensureProgram(int mfId, int subIdx, bool& changed);
    void emit(int pid, const uint8_t* d, size_t n, int64_t pcr = -1);
    void emitPsi(int pid, int tableId, int ext, int version, const std::vector<uint8_t>& body, int secNum = 0,
                 int lastSecNum = 0, uint8_t flagsHi = 0xB0);
    void emitTables();
    void emitSdt();
    void emitNit();
    void emitPes(int pid, int streamId, const std::vector<uint8_t>& es, int64_t pts);
};

// Parse helpers shared with diagnostics (Annex A CRC).
// ADTS wrapping of one raw AAC access unit (empty when it does not fit the 13 bit length) and the core rate index for a signalled sample-rate code.
std::vector<uint8_t> cmmbAdtsFrame(const uint8_t* au, size_t n, int srIdx, int channels);
int cmmbAacCoreSrIdx(int code);
uint32_t mfsCrc32(const uint8_t* data, size_t n);
bool mfsHeaderOk(const uint8_t* p, size_t n, int* mfId, int* headerBytes, int* payloadBytes);

} // namespace dect2::cmmb
