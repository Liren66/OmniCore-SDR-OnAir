// DVB-S2 receiver: the short way for a strong signal. The symbols of a frame are decided at once, into packed bits; when these are a code word there is
// nothing to correct, and the phase refinement, the soft demapper and the LDPC decoder are not needed. Also the BCH check and the BB descrambling
// on packed bits, which every frame uses. Bit i of a word: word i / 64, bit i % 64, in the order of transmission. Internal.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/ldpc.h"
#include <atomic>
#include <cstdint>
#include <vector>

namespace dect2 {
namespace dvbs {

// Raw symbol errors to expect in a frame of `n` symbols with the noise variance `sigma2` per real dimension
double s2RawSymbolErrors(int mod, int rate, int n, float sigma2);
// Below this many the short way is worth a try: it works for more than half of the frames
constexpr double kS2StrongErrors = 0.5;
// How often receivers tried the short way and how often it was enough (process wide, for the tests)
extern std::atomic<uint64_t> s2StrongTries, s2StrongPasses;

class S2HardFrame {
public:
    // Decides the symbols of a frame (each times `gain`) and puts the bits into the order of the code word
    void slice(const cf32* x, int mod, int rate, bool shortFrame, float gain);
    // the packed bits of a decoded word (one byte a bit), only as many as the BCH code covers
    void pack(const uint8_t* bits, int n);
    // whether the word satisfies every parity check of the LDPC code
    bool isCodeWord(const LdpcCode& code);
    // whether the information part is a word of the BCH code (remainder zero)
    bool bchClean(int rate, bool shortFrame) const;
    // The short way for the sliced word: true and the descrambled BBFRAME when it is a word of both codes as it stands, false when anything is wrong with it
    bool decode(int rate, bool shortFrame, std::vector<uint8_t>& bb);
    // The word that the LDPC decoder found (one byte a bit) to the descrambled BBFRAME: number of bits that the BCH code corrected, or -1
    int finish(const uint8_t* hard, int rate, bool shortFrame, std::vector<uint8_t>& bb);
    // the first n bits descrambled (BBFRAME, clause 5.2.2), one byte a bit
    void descramble(int n, std::vector<uint8_t>& bb) const;
    std::vector<uint64_t>& words() { return cw_; }
private:
    std::vector<uint64_t> cw_, plane_, inf_, par_;
    std::vector<uint8_t> label_;
};

} // namespace dvbs
} // namespace dect2
