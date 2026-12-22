// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RDS2 groups of type C (IEC 62106-2, the three upper subcarriers): the function header, the applications assigned to the channels, and RFT, the file
// transfer that carries station logos. The layout was checked against two open programs: redsea (Oona Räisänen, MIT) and MiniRDS (Anthony96922, GPL-3.0).
//
// Block A: function header FID (2 bits) and FN (6 bits), then one byte.
//   FID 0 FN 0      a legacy group (blocks B, C, D) tunnelled
//   FID 0 FN 32..47 RFT data of pipe FN & 15: toggle (1 bit), segment address (15 bits), five bytes of the file
//   FID 1           data of channel FN (seven bytes)
//   FID 2 FN 0      channel (the low 6 bits of block A) carries the application in block B; for RFT, blocks C and D hold the file's size or a CRC
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace dect2 {

constexpr int kRds2AidRft = 0xFF7F;
constexpr size_t kRds2MaxFile = 163840;   // 32768 segments of five bytes

struct Rds2File {
    int pipe = 0, id = 0, version = 0;
    size_t size = 0, received = 0;         // bytes
    bool crc = false;                      // the station sends checksums; a file is complete only when they all fit
    uint64_t serial = 0;                   // counts up with every new complete file, 0 while none is complete
    std::shared_ptr<const std::vector<uint8_t>> data;   // the last complete file
};

// Groups of all three subcarriers go into one receiver: a station may spread one file over them.
class Rds2Receiver {
public:
    // A clean type C group (every checkword right, not corrected). False when it is a legacy group for the ordinary decoder.
    bool group(const uint16_t b[4]);
    void reset();
    std::vector<Rds2File> files() const;   // the pipes in use
    const std::vector<std::pair<int, int>>& applications() const { return apps_; }   // (channel, application identifier)
    uint64_t changes() const { return changes_; }   // moves whenever files() or applications() would differ

private:
    struct Pipe {
        Rds2File f;
        uint16_t metaC = 0, metaD = 0;     // the last file description, taken when it came twice
        bool known = false;
        int toggle = -1, crcMode = -1;
        std::vector<uint8_t> bytes, have;  // have: one flag per segment
        size_t nHave = 0;
        std::vector<int> crcs;             // per chunk, -1 unknown
    };
    void finish(Pipe& p);
    void clearPipe(Pipe& p);
    std::array<std::unique_ptr<Pipe>, 16> pipes_;
    std::vector<std::pair<int, int>> apps_;
    uint64_t changes_ = 0, serial_ = 0;
};

// The groups that send one file again and again: its description, its checksums and its data.
class Rds2FileSender {
public:
    explicit Rds2FileSender(std::vector<uint8_t> file, int pipe = 0, int id = 0, int version = 0);
    bool empty() const { return file_.empty(); }
    void next(uint16_t b[4]);

private:
    std::vector<uint8_t> file_;
    int pipe_, id_, version_, mode_ = 1;
    size_t chunk_ = 80, nCrc_ = 0, crcNo_ = 0, seg_ = 0;
    int step_ = 0;
};

} // namespace dect2
