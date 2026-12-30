// CMMB (GY/T 220.1-2006): the receiver (see cmmb_rx.h).
//
// The samples of the radio in, the transport stream packets out:
//
//   the samples -> the front end (10 MHz, the carrier offset gone, the timing kept) -> the carriers
//   of the slot -> the chain (cmmb_chain.h) -> the packets
//
// The configuration of the signal (the constellation, the LDPC rate and the Reed-Solomon code) is
// not detected: the system information of 4.4 is out of scope, so the receiver runs in the
// configuration it was built for (QPSK, rate 1/2, RS(240,224), the scrambler option 0) and says
// so in the telemetry.
#include "dect2/cmmb/cmmb_rx.h"
#include "dect2/common/stage_prof.h"

#include "dect2/cmmb/cmmb_chain.h"
#include "dect2/cmmb/cmmb_defs.h"
#include "dect2/cmmb/cmmb_ofdm.h"
#include "cmmb_slotinfo.h"

#include <algorithm>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace dect2::cmmb {

namespace {

// A sample that is not a finite number counts as zero: one alone would spoil every running sum of the front end behind it. By its bits, all ones in
// the exponent, so no compiler option can take the test away. A block without one, which is nearly every one, is only read.
void zeroNonFinite(cf32* x, size_t n) {
    constexpr uint32_t kExponent = 0x7F800000u;
    const auto exponent = [](float v) { return std::bit_cast<uint32_t>(v) & kExponent; };
    for (size_t at = 0; at < n; at += 1024) {
        const size_t count = std::min<size_t>(1024, n - at);
        const float* f = reinterpret_cast<const float*>(x + at);
        uint32_t most = 0;
        for (size_t i = 0; i < 2 * count; i++) most = std::max(most, exponent(f[i]));
        if (most != kExponent) continue;
        for (size_t i = at; i < at + count; i++)
            if (exponent(x[i].real()) == kExponent || exponent(x[i].imag()) == kExponent) x[i] = cf32(0, 0);
    }
}

// Modulation error ratio / C/N of the equalised data carriers (decision error vs unit-power
// constellation of 5.4). The front end already divides data by the channel; pilots are left
// unequalised, so their spread is channel variation across the band — not noise (see cmmb_chain).
// Do not re-scale with slotGain. Every 16th data carrier is enough.
double slotMer(const cf32* carriers, Modulation mod) {
    const Geometry& g = geometry();
    const QamPoint* pts = constellation(mod);
    const int npts = constellationSize(mod);
    if (!pts || npts < 1) return 0;
    // The squared decision errors of every 16th data carrier. Their mean is not the noise: a few
    // carriers (the edges of the band, the ones next to the hole, a deep fade) are divided by a channel
    // estimate that is almost nothing and come out far off, and one of them outweighs a thousand good
    // ones. The median does not care, and for noise the median of the squared error is ln 2 of its mean.
    static thread_local std::vector<float> errs;
    errs.clear();
    const DataCarriers& data = dataCarriers();
    for (int p = 0; p < g.payloadCarriers; p += 16) {
        const cf32 v = carriers[data.at(p)];
        float best = 1e30f;
        for (int k = 0; k < npts; k++) {
            const float dr = v.real() - pts[k].re, di = v.imag() - pts[k].im;
            const float d = dr * dr + di * di;
            if (d < best) best = d;
        }
        errs.push_back(best);
    }
    if (errs.empty()) return 0;
    std::nth_element(errs.begin(), errs.begin() + (long)(errs.size() / 2), errs.end());
    const double mean = (double)errs[errs.size() / 2] / 0.6931471805599453;
    return 10.0 * std::log10(1.0 / std::max(mean, 1e-12));
}


// Equalised data carriers for the constellation display: already unit-power from the front end.
void fillCells(const cf32* carriers, std::vector<cf32>& cells) {
    cells.clear();
    const Geometry& g = geometry();
    constexpr size_t kMax = 2048;
    const int stride = std::max(1, g.payloadCarriers / (int)kMax);
    cells.reserve(kMax);
    const DataCarriers& data = dataCarriers();
    for (int p = 0; p < g.payloadCarriers && cells.size() < kMax; p += stride) cells.push_back(carriers[data.at(p)]);
}

// The net bit rate of the configuration (Annex E): the payload of one slot times the slots of a frame.
double netMbps(const TxConfig& cfg) {
    for (const Payload& p : payloadTable())
        if (p.mod == cfg.mod && p.rate == cfg.rate && p.rs == cfg.rs)
            return p.kbpsPerSlot * (double)geometry().frameSlots / 1000.0;
    return 0;
}

// The name of a configuration, for the log and the telemetry.
const char* cmmbConfigName(const TxConfig& cfg) {
    static thread_local char buf[64];
    const char* mod = cfg.mod == Modulation::Bpsk ? "BPSK" : cfg.mod == Modulation::Qpsk ? "QPSK" : "16QAM";
    const char* rate = cfg.rate == LdpcRate::Half ? "1/2" : "3/4";
    const int info = rsInfoBytes(cfg.rs);
    snprintf(buf, sizeof buf, "%s %s RS(240,%d) scrambler %d", mod, rate, info, cfg.scramblerOption);
    return buf;
}

} // namespace

// The state of the receiver: the front end, the chain, the callbacks and the telemetry.
struct ReceiverState {
    FrontEnd front;
    TxConfig cfg;                       // the configuration the chain runs in
    std::shared_ptr<Chain> chain;
    std::atomic<bool> lossless{false};  // offline source: the chain waits instead of dropping slots
    int chainThreads = -1;              // the number of worker threads the chain was built with
    std::atomic<int> decThreads{std::max(1, std::min(4, (int)std::thread::hardware_concurrency() / 2))};

    double inRate = 0;
    double bwMhz = 8;
    bool rateOk = false;

    std::mutex mu;
    std::mutex telMu;
    std::function<void(const uint8_t*, size_t, double)> pktCb;
    std::function<void(const uint8_t*, size_t, double)> rawMfsCb;
    std::function<void(const std::string&)> logCb;

    // the front end output
    std::vector<cf32> symbols;
    std::vector<uint8_t> pilotBits;
    // the samples waiting to be handed over to the front end
    std::vector<cf32> inBuf;
    size_t inHead = 0;
    std::vector<cf32> cellScratch;

    // the telemetry
    Telemetry tel;
    uint64_t seq = 0;
    int slotNumber = -1;
    bool locked = false;
    double cfoHz = 0, snrDb = 0, merDb = 0;
    TxConfig activeCfg;
    double activeNetMbps = -1.0;
    uint64_t slots = 0;
    uint64_t goodSeen = 0;              // the good codewords of the chain so far
    double sinceGood = 0;               // the input samples since the last of them

    void rebuildChain();
    void clearSignal();
    void clearReport();
    void watchLock(const Chain::Stats& st, size_t n);
    void report(const Chain::Stats& st);
    void log(const std::string& s) { if (logCb) logCb(s); }
};

void ReceiverState::rebuildChain() {
    const int n = std::max(0, std::min(16, decThreads.load()));
    chain = std::make_shared<Chain>(cfg, n);
    chain->setBlocking(lossless.load());
    if (rawMfsCb) chain->setRawMfsCallback(rawMfsCb);
    chainThreads = n;
    goodSeen = 0;                       // (the counters of the new chain begin at zero)
    sinceGood = 0;
}

// Nothing is known of a signal any more.
void ReceiverState::clearSignal() {
    locked = false;
    slotNumber = -1;
    cfoHz = snrDb = merDb = 0;
    cellScratch.clear();
    std::lock_guard<std::mutex> lk(telMu);
    tel.cells.clear();
}

// After a new start, a retune or another configuration: the telemetry says so at once and does not keep the values of before.
void ReceiverState::clearReport() {
    clearSignal();
    activeCfg = cfg;
    activeNetMbps = -1.0;
    report(chain->stats());
}

// The lock is the decoding, not the beacon: a slot of noise is not a signal. It comes with a good codeword and goes when kLockHoldSeconds of
// input, `n` samples more with every call, brought no other one: longer than a short fade and the search for the beacon behind it.
void ReceiverState::watchLock(const Chain::Stats& st, size_t n) {
    constexpr double kLockHoldSeconds = 2.0;
    sinceGood += (double)n;
    if (st.codewordsOk > goodSeen) {
        goodSeen = st.codewordsOk;
        sinceGood = 0;
        if (!locked) {
            char b[128];
            snprintf(b, sizeof b, "CMMB: locked, slot %d", slotNumber);
            log(b);
            locked = true;
        }
    } else if (locked && sinceGood > kLockHoldSeconds * inRate) {
        log("CMMB: no signal any more");
        clearSignal();
        report(st);
    }
}

void ReceiverState::report(const Chain::Stats& st) {
    std::lock_guard<std::mutex> lk(telMu);
    if (!cellScratch.empty()) tel.cells.swap(cellScratch);
    tel.seq = ++seq;
    tel.state = locked ? (st.packets > 0 ? 2 : 1) : 0;
    tel.cfoHz = cfoHz;
    tel.snrDb = snrDb;
    tel.dataValid = locked && st.packets > 0;
    tel.blocksOk = st.codewordsOk;
    tel.blocksBad = st.codewordsBad;
    tel.blocksDropped = st.codewordsDropped;
    tel.locked = locked;
    tel.slotNumber = slotNumber;
    tel.modulation = (int)activeCfg.mod;
    tel.rate = (int)activeCfg.rate;
    tel.rsCode = (int)activeCfg.rs;
    tel.merDb = merDb;
    tel.ldpcIterations = st.iterations;
    tel.packets = st.packets;
    tel.rsErrors = st.rsBlocksBad;
    tel.netMbps = activeNetMbps >= 0.0 ? activeNetMbps : netMbps(activeCfg);
    tel.scramblerOption = activeCfg.scramblerOption;
}

// The receiver.
CmmbReceiver::CmmbReceiver() : state_(std::make_shared<ReceiverState>()) {}

CmmbReceiver::~CmmbReceiver() = default;

void CmmbReceiver::configure(double inputRateHz, double bwMhz) {
    ReceiverState& s = *state_;
    std::lock_guard<std::mutex> lk(s.mu);
    s.inRate = inputRateHz;
    s.bwMhz = bwMhz;
    // the 8 MHz channel is sampled at 10 MHz; below 8 Msps the front end cannot work
    s.rateOk = inputRateHz >= 8e6;
    s.front.configure(inputRateHz);
    s.rebuildChain();
    s.clearReport();
    s.slots = 0;
    s.symbols.clear();
    s.inBuf.clear();
    s.inHead = 0;
    if (s.rateOk) {
        char b[160];
        snprintf(b, sizeof b, "CMMB: %.0f Msps, %d decoder threads, %s", inputRateHz / 1e6, s.chainThreads,
                 cmmbConfigName(s.cfg));
        s.log(b);
    } else {
        char b[160];
        snprintf(b, sizeof b, "CMMB: %.2f Msps is too low, the 8 MHz channel needs 8 Msps", inputRateHz / 1e6);
        s.log(b);
    }
}

bool CmmbReceiver::ready() const {
    std::lock_guard<std::mutex> lk(state_->mu);
    return state_->rateOk;
}

void CmmbReceiver::setConfig(const TxConfig& cfg) {
    ReceiverState& s = *state_;
    std::lock_guard<std::mutex> lk(s.mu);
    s.cfg = cfg;
    // the front end divides out the scrambler of 5.6, so it needs the option of the configuration
    s.front.setScramblerOption(cfg.scramblerOption);
    s.rebuildChain();
    s.clearReport();
}

TxConfig CmmbReceiver::config() const {
    std::lock_guard<std::mutex> lk(state_->mu);
    return state_->cfg;
}

void CmmbReceiver::reset() {
    ReceiverState& s = *state_;
    std::lock_guard<std::mutex> lk(s.mu);
    s.front.reset();
    s.rebuildChain();
    s.clearReport();
    s.slots = 0;
    s.symbols.clear();
    s.inBuf.clear();
    s.inHead = 0;
}

void CmmbReceiver::feed(const cf32* x, size_t n) {
    DECT2_STAGE("cmmb.front+ofdm+rx");
    ReceiverState& s = *state_;
    std::shared_ptr<Chain> chain;
    std::function<void(const uint8_t*, size_t, double)> pktCb;
    {
        std::lock_guard<std::mutex> lk(s.mu);
        if (!s.rateOk || !s.chain) return;
        chain = s.chain;
        pktCb = s.pktCb;
        // the number of worker threads may have changed since the chain was built
        if (s.chainThreads != std::max(0, std::min(16, s.decThreads.load()))) {
            s.rebuildChain();
            chain = s.chain;
        }

        const Geometry& g = geometry();
        const size_t slotCarriers = (size_t)g.symbols * (size_t)g.validCarriers;
        // The beacon search of the front end looks for the sync in the samples it holds and wants
        // the window of a whole slot, so the samples are kept here and handed over a slot at a time.
        if (s.inHead == s.inBuf.size()) {
            s.inBuf.clear();
            s.inHead = 0;
        }
        s.inBuf.insert(s.inBuf.end(), x, x + n);
        zeroNonFinite(s.inBuf.data() + (s.inBuf.size() - n), n);
        const size_t slotLen = (size_t)g.slotSamples;
        while (s.inBuf.size() - s.inHead >= slotLen) {
            s.front.process(s.inBuf.data() + s.inHead, slotLen, s.symbols, s.pilotBits);
            s.inHead += slotLen;
            if (s.inHead == s.inBuf.size()) {
                s.inBuf.clear();
                s.inHead = 0;
            } else if (s.inHead >= 2 * slotLen) {
                s.inBuf.erase(s.inBuf.begin(), s.inBuf.begin() + (long)s.inHead);
                s.inHead = 0;
            }
            while (s.symbols.size() >= slotCarriers) {
                const cf32* carriers = s.symbols.data();
                // the telemetry of the slot: the indication information and the signal quality
                TxInfo info;
                const bool haveInfo = slotTxInfo(carriers, info);
                if (haveInfo) s.slotNumber = info.slotNumber;
                s.cfoHz = s.front.carrierOffset();
                // C/N and MER from equalised data (same decision error). Pilot slotNoiseVariance is
                // channel spread across the band — the chain refuses it for soft bits for that reason.
                TxConfig slotCfg = s.cfg;
                double muxMbps = -1.0;
                const bool haveSlotCfg = (haveInfo && info.slotNumber >= 0)
                                             ? chain->slotConfig(info.slotNumber, slotCfg, &muxMbps)
                                             : true;
                if (haveSlotCfg) {
                    { DECT2_STAGE("cmmb.mer"); s.merDb = slotMer(carriers, slotCfg.mod); }
                    s.snrDb = s.merDb;
                    if (muxMbps < 0.0 || info.slotNumber != 0) s.activeCfg = slotCfg;
                    s.activeNetMbps = muxMbps;
                }
                { DECT2_STAGE("cmmb.cells"); fillCells(carriers, s.cellScratch); }
                s.slots++;
                chain->pushSlot(carriers, slotCarriers);
                s.front.process(nullptr, 0, s.symbols, s.pilotBits);   // another whole slot may be waiting
                const Chain::Stats st = chain->stats();
                s.watchLock(st, 0);
                s.report(st);
            }
        }
    }
    chain->poll([&](const uint8_t* p, size_t c, double secs) {
        if (pktCb) pktCb(p, c, secs);
    });
    // Here and not at the slots: without a signal there are none, and the codewords of this call are counted by now, however many samples it had.
    std::lock_guard<std::mutex> lk(s.mu);
    if (chain == s.chain) s.watchLock(chain->stats(), n);
}

bool CmmbReceiver::telemetry(Telemetry& out, uint64_t lastSeq) {
    ReceiverState& s = *state_;
    std::lock_guard<std::mutex> lk(s.telMu);
    if (s.seq <= lastSeq) return false;
    out = s.tel;
    return true;
}

void CmmbReceiver::setLogCallback(std::function<void(const std::string&)> cb) {
    std::lock_guard<std::mutex> lk(state_->mu);
    state_->logCb = std::move(cb);
}

void CmmbReceiver::setPacketCallback(std::function<void(const uint8_t*, size_t, double)> cb) {
    std::lock_guard<std::mutex> lk(state_->mu);
    state_->pktCb = std::move(cb);
}

void CmmbReceiver::setRawMfsCallback(std::function<void(const uint8_t*, size_t, double)> cb) {
    std::lock_guard<std::mutex> lk(state_->mu);
    state_->rawMfsCb = std::move(cb);
    if (state_->chain) state_->chain->setRawMfsCallback(state_->rawMfsCb);
}

void CmmbReceiver::flush() {
    ReceiverState& s = *state_;
    std::shared_ptr<Chain> chain;
    std::function<void(const uint8_t*, size_t, double)> pktCb;
    {
        std::lock_guard<std::mutex> lk(s.mu);
        chain = s.chain;
        pktCb = s.pktCb;
    }
    if (!chain) return;
    chain->flush([&](const uint8_t* p, size_t c, double secs) {
        if (pktCb) pktCb(p, c, secs);
    });
    std::lock_guard<std::mutex> lk(s.mu);
    s.report(chain->stats());
}

void CmmbReceiver::setLossless(bool on) {
    ReceiverState& s = *state_;
    std::lock_guard<std::mutex> lk(s.mu);
    s.lossless = on;
    if (s.chain) s.chain->setBlocking(on);
}

void CmmbReceiver::setDecoderThreads(int n) {
    ReceiverState& s = *state_;
    std::lock_guard<std::mutex> lk(s.mu);
    s.decThreads = std::max(0, std::min(16, n));
}

// The mode: the band, the rate and the width of the channel.
ModeTuning cmmbTuning() {
    ModeTuning t;
    t.stdMode = 903;                // the engine standard of the CMMB mode (family 901)
    t.id = "cmmb";
    t.name = "CMMB";
    // GY/T 220.1-2006 fixes the channel (8 MHz and 2 MHz) and the physical layer, not the
    // frequencies: the plan comes from the regulator and the operator, so the band is wide and the
    // default is only a starting point. 530 MHz is where CMMB IQ data has been captured.
    t.minMhz = 30;
    t.maxMhz = 3000;
    t.defMhz = 530;                 // the CMMB channel that was captured at 530 MHz
    t.sampleRate = 10e6;             // the radio's rate: the 8 MHz channel is sampled at 10 MHz
    t.basebandHz = 8000000.0;
    t.bandwidthMhz = 8;
    t.minSampleRate = 8e6;           // the receiver needs at least 8 Msps for the 8 MHz channel
    t.tuneOffsetHz = 0;
    t.carrierAtCentre = true;        // the wanted signal has carriers on the centre of the band
    t.notCircular = false;
    return t;
}

} // namespace dect2::cmmb
