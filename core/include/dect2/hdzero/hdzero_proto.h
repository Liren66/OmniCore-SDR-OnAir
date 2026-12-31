// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HDZero digital FPV video at 5.8 GHz: the constants of the signal. OFDM with 1024 carriers and a prefix of 32 samples, at 27 (wide) or 17 (narrow)
// million samples a second. Carriers -444 .. 444 hold pilots, three carriers of a data link and 16QAM cells; there is no error correction on the
// picture. No official specification exists: everything here was measured by others on a few transmitters and published as a description of the signal.
#pragma once
#include "dect2/common/ring.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2::hdzero {

constexpr int kFft = 1024, kGuard = 32, kSymbol = kFft + kGuard;
constexpr double kWideRate = 27e6, kNarrowRate = 17e6;
constexpr int kEdge = 444, kCarriers = 2 * kEdge + 1;   // an index c = k + kEdge runs over 0 .. kCarriers - 1
constexpr double kOccupiedWide = kCarriers * kWideRate / kFft, kOccupiedNarrow = kCarriers * kNarrowRate / kFft;
constexpr int kMaxCells = 824;                          // of a symbol; 823 in pilot phases 0 to 2
constexpr float kPilotLevel = 4.f / 3.f;                // against the rms level of the cells
constexpr int kHeaderFirst = 3, kHeaderLast = 15;       // symbols of a frame; the first one is the sync symbol, the others are fill
extern const std::array<int, 24> kContinual;            // carriers that are pilots in every symbol
extern const std::array<int, 3> kLinkCarriers;          // in the order of their bits

struct Plan {   // which carrier is what, for the four pilot phases (a phase is one less in each symbol)
    float pilotSign[kCarriers], fill[kCarriers], sync[kCarriers];   // +-1
    std::vector<int> pilots[4];      // c of all pilots
    std::vector<int> cells[4];       // c of the cells in the order in which they are filled: from the highest carrier down
    uint8_t scramble[kMaxCells];     // 4 bits for each cell of a symbol
    std::vector<int> always;         // c of the carriers that are cells in all four phases
};
const Plan& plan();

enum class ModeId : uint8_t { Unknown, P720x60, P960x60, P540x90Crop, P540x90, P540x60, P1080x30 };
struct Mode {
    ModeId id;
    const char* name;
    bool narrow;
    int width, height;        // the coded picture
    int frameSymbols, longEvery;   // about every longEvery-th frame has one symbol more
    int pictureStart;         // the symbol of a frame where its picture begins (where that is known to vary: the earlier one)
    int unitsX, unitsY, cellsPerUnit;
    uint8_t status;           // the first byte of the status packet
    int cells() const { return unitsX * unitsY * cellsPerUnit; }
};
extern const std::array<Mode, 6> kModes;
const Mode* modeOf(ModeId id);          // nullptr: unknown
const Mode* modeOfStatus(uint8_t b);    // nullptr: a format whose frame is not known
std::string formatName(uint8_t statusByte);

// ---- the data link ----
constexpr int kBlockBits = 128, kPlaces = 8;
struct Packet { uint8_t type = 0; std::vector<uint8_t> data; };
std::vector<uint8_t> packetBytes(const Packet& p);                       // with header and both checks
std::array<uint8_t, 16> idleBlock(int place);
std::array<uint8_t, 16> dataBlock(int place, const uint8_t payload[15]); // as sent, before the convolutional code

// Decided bits in, packets out: finds the blocks (also when all bits are inverted), takes the payload apart and checks the packets
class LinkDeframer {
public:
    void reset();
    void push(const uint8_t* bits, size_t n, std::vector<Packet>& out);   // one bit in a byte
    bool locked() const { return place_ >= 0; }
    uint64_t blocks() const { return blocks_; }
    uint64_t badPackets() const { return bad_; }
private:
    void bytes(const uint8_t* p, size_t n, std::vector<Packet>& out);
    std::vector<uint8_t> bits_, stream_;
    int place_ = -1, misses_ = 0;
    bool inverted_ = false;
    uint64_t blocks_ = 0, bad_ = 0;
};

struct Status {
    uint8_t format = 0, counter = 0, temperatureLevel = 0, font = 0, cameraId = 0, controllerLock = 0;
    int aspect = 0;            // 43, 169 or 0
    std::string controller;    // name of the flight controller's firmware
    std::array<uint8_t, 3> version{};
};
bool parseStatus(const Packet& p, Status& s);

struct TextRow {
    int row = 0;
    int gridKind = 0;
    int columns = 0;
    std::vector<int> chars;   // columns values, -1 empty, bit 8: second font page
};
// Which grid (30, 50 or 53 columns) a grid kind means is not known, so it is worked out from the length: only one layout fits most rows
bool parseTextRow(const Packet& p, TextRow& r);
Packet statusPacket(const Status& s);
Packet textPacket(const TextRow& r);

} // namespace dect2::hdzero
