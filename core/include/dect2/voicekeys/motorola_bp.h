// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Motorola Basic Privacy (DMR): the key stream for the 49 vocoder bits of one AMBE+2 frame, for a key number the USER entered for their own
// radios. Receive side only. Nothing here picks, tries or proposes a key.
//
// Where each fact comes from. The scheme is not an ETSI standard and Motorola does not publish it. The code is our own; the facts are those
// of public decoders, read in source form: "FME" is DSD-FME (github.com/lwvmobile/dsd-fme) as carried on by its fork dsd-neo
// (src/core/vocoder/dsd_mbe.c, include/dsd-neo/core/bp.h, ISC, credited in THIRD_PARTY.md), "CC" is DSDcc (dmr.cpp).
//   - A key is a number 1..255 and each number stands for one fixed 16 bit value: FME and CC.
//   - The values: the two lists were compared. They are the same but for the numbers 73, 203 and 216, where CC has a digit dropped or changed
//     (73 and 203 break the rule below, 216 breaks the order of its neighbours); FME's values are used. All 255 are different.
//   - Every value is the exclusive or of eight base values, one per bit of the number: seen in the list, not stated by either source. Only
//     208..223 do not follow it. Both sources agree on those sixteen (but for 216), so they are taken as listed.
//   - The value repeats, most significant bit first, over the first 48 of the 49 bits, in the order the vocoder takes them: FME.
//   - The 49th bit is not covered, nor are the bits 8 to 11 (FME masks the first repetition with 0xFF0F). CC differs: it covers the first 49
//     bits as they are on the air, before the error correction. FME is followed, the one that works on corrected frames.
//   - Every frame starts the value again: no counter, no message indicator, silence frames included: FME.
//   - It is a call with the privacy bit in its service options, manufacturer id 0x10 and no PI header (no key id): FME.
// Checked against these sources and OnAir's own generated calls only, NOT against a recording of a real radio.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace dect2 {
namespace voicekeys {

constexpr int kFidMotorola = 0x10;   // the manufacturer id in the link control of these calls

// The 16 bit value of a key as the store holds it: one byte is the key number (1..255), two bytes are the value itself. False: neither.
bool motorolaBpValue(const std::vector<uint8_t>& key, uint16_t& value);

// The text a user types or a key file holds: the number in decimal (1 to 255), or the value as exactly four hex digits ("0x" may go before
// them). "" and the stored bytes, or what is wrong with it.
std::string motorolaBpParse(const std::string& text, std::vector<uint8_t>& key);
// The way back: "17" for a number, "1F00" for a value.
std::string motorolaBpText(const std::vector<uint8_t>& key);

// Takes the value off (or puts it on) the 49 vocoder bits of one frame, one bit per byte.
void motorolaBpApply(uint16_t value, uint8_t bits49[49]);

} // namespace voicekeys
} // namespace dect2
