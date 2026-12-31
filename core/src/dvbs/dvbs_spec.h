// DVB-S/S2 receiver: power spectrum of the input, and what it says about the carrier (centre, symbol rate, roll-off). Internal.
#pragma once
#include "dect2/common/ring.h"
#include <cstdint>
#include <utility>
#include <vector>

namespace dect2 {
namespace dvbs {

struct SpectrumResult {
    bool valid = false;
    double centerHz = 0;        // centre of the carrier, relative to the centre of the input
    double rateHz = 0;          // symbol rate: the -3 dB width of a root raised cosine pair is exactly Rs for any roll-off
    double edgeLoHz = 0, edgeHiHz = 0;   // the two -3 dB edges
    double bw20Hz = 0;          // width at -20 dB, 0 when the signal is too weak to measure it
    double rollOff = 0;         // from bw20 and the rate, 0 when unknown
    float plateauDb = -200, floorDb = -200;   // levels in dB (arbitrary reference), plateau of the carrier and noise floor
    float snrDb = 0;            // plateau over floor
    float levelDb = -200;       // power over the noise floor as measured, not from the fitted model, which can end up far from a faint hump of the noise
    float flatnessDb = 0;       // ripple of the plateau (rms)
    float zscore = 0;           // how far the carrier stands out of the noise, in standard deviations of the averaged spectrum
    float fitRms = 0;           // misfit of the raised cosine model, relative (about 0.1 for a good 64-segment average; 1 or more: not a carrier of this kind)
};

// The carrier the user chose, and what was seen of it and beside it
struct CarrierChoice {
    bool on = false;
    double centerHz = 0;        // where it was received last: it may drift
    double rateHz = 0;          // its symbol rate, 0: not seen yet
    struct Seen { double centerHz, rateHz; };
    std::vector<Seen> others;   // the carriers beside it when it was seen last: none of them is the chosen one
    // Whether a carrier may be the chosen one: the chosen place lies between its edges, or a little outside
    bool at(double centerHz, double rateHz, double fs) const;
    // The one of `list` that is chosen, -1: none of them
    int find(const std::vector<Seen>& list, double fs) const;
    // The same, and when the list has one carrier only, a little beside the chosen place: that one, taken for the chosen one that moved
    int findMoved(const std::vector<Seen>& list, double fs) const;
    bool isOther(const Seen& c) const;
    bool likeRate(double hz) const;
};

class SpectrumEstimator {
public:
    void configure(double fs, int fftSize = 4096);
    void reset();
    // Takes one segment of fftSize samples out of every `stride` samples (0: every segment, none skipped)
    void push(const cf32* x, size_t n);
    void setStride(size_t stride) { stride_ = stride; }
    int segments() const { return segs_; }
    // input samples until there are `segments` segments
    size_t samplesTo(int segments) const {
        if (segments <= segs_) return 0;
        const size_t n = (size_t)n_, period = stride_ > n ? stride_ : n;
        return skip_ + (n - part_.size()) + (size_t)(segments - segs_ - 1) * period;
    }
    SpectrumResult analyse(std::vector<SpectrumResult>* all = nullptr) const;   // all: also what analyseAll(16) gives, for little more than one of the two
    std::vector<SpectrumResult> analyseAll(int maxCarriers = 16) const;   // every carrier found, by frequency
    void setChoice(const CarrierChoice& c) { choice_ = c; }              // when on, analyse() returns the chosen carrier or none instead of the one nearest the centre
    // Averaged spectrum in dB, `points` bins over the whole input rate, fft shifted (index points/2 = 0 Hz), peak held at 0 dB at the maximum
    void display(std::vector<float>& db, int points) const;
    double fs() const { return fs_; }
    int fftSize() const { return n_; }
    std::vector<double> averaged() const;       // linear power per bin, fft shifted
    // A spectrum known already (a radio's noise is not flat, and what stands out of it was looked at and is no carrier): analyseChange() looks at the
    // spectrum divided by it, in which only what changed stands out.
    void setReference(std::vector<double> psd, int segments);
    bool hasReference() const { return refSegs_ > 0; }
    int referenceSegments() const { return refSegs_; }
    SpectrumResult analyseChange() const;
    // After a look without a change: the reference is averaged with it, or is replaced by it when the band loHz to hiHz fell (a signal that went)
    void updateReference(double loHz, double hiHz);
    // The band loHz to hiHz against the rest of the spectrum, compared with what setReference() was given: the averaged reference follows a slow rise,
    // this one does not. True from kRiseDb on, and only when the noise of the two spectra does not explain it.
    bool risen(double loHz, double hiHz) const;

private:
    double fs_ = 10e6;
    int n_ = 4096, log2n_ = 12;
    const cf32* withoutImpulses(const cf32* seg);   // seg, or a copy of it in part_
    std::vector<double> acc_, ref_, start_;
    int refSegs_ = 0, startSegs_ = 0;
    std::pair<int, int> bins(double loHz, double hiHz) const;   // first and last bin of a band
    double bandChange(double loHz, double hiHz) const;          // this spectrum over start_ in the band, 1: as it was
    std::vector<double> overReference() const;
    std::vector<float> win_, re_, im_;
    std::vector<cf32> part_;      // a segment being collected
    int segs_ = 0;
    CarrierChoice choice_;
    size_t stride_ = 0, skip_ = 0;
};

// The part of analyse() that works on an averaged spectrum (shifted, linear power), exposed for tests
SpectrumResult analysePsd(const std::vector<double>& psd, double fs, int segments = 64, const CarrierChoice& choice = {}, std::vector<SpectrumResult>* all = nullptr);
inline SpectrumResult analysePsd(const std::vector<double>& psd, double fs, int segments, double pickHz, bool pick) {
    CarrierChoice c;
    c.on = pick; c.centerHz = pickHz;
    return analysePsd(psd, fs, segments, c);
}
std::vector<SpectrumResult> analyseAllPsd(const std::vector<double>& psd, double fs, int segments = 64, int maxCarriers = 16);

} // namespace dvbs
} // namespace dect2
