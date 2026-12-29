// What the OmniCoreSDR driver (core/src/source/source_omnicore.cpp) reports of a radio while it receives, for the interface.
#pragma once
#include <cstdint>
#include <string>

namespace dect2 {

struct OmniCoreStatus {
    bool receiving = false;    // a receive stream of this program runs on the radio
    bool rssiOn = false;       // the "RX RSSI" radio setting is on
    bool rssiKnown = false;    // a reading came back (OCH 0.4.7 or later, and a firmware that measures)
    int input = 0;             // the RX input in use: 0 = RX1, 1 = RX2
    // the AD9361's symbol RSSI of both receivers, in relative dB (higher is stronger; NOT calibrated input power). valid: the radio
    // measured (it does not while its state machine is not receiving)
    bool valid[2] = {false, false};
    double rssiDb[2] = {0, 0};
    bool overclockCapable = false; // firmware reported overclock_122m=1 (max_sample_rate > 61.44 Msps)
    bool overclockActive = false;  // current sample rate > 61.44 Msps (wideband 56 MHz analog BBF active)
    uint32_t analogBwHz = 0;       // applied RX analog filter bandwidth (Hz; 56 MHz baseline during overclock)
    uint32_t usbIqBits = 12;       // active USB IQ wire width (12 or 8)
    std::string note;          // why there is no reading, in plain words; empty otherwise
};

// The status of the OmniCoreSDR with this serial (DeviceInfo::serial); a default OmniCoreStatus when it is not receiving here.
OmniCoreStatus omnicoreStatus(const std::string& serial);

// Whether a libiio (board == "pluto") URI has been recognized as an OmniCore SDR, and whether it advertises 8-bit iq_mode (Linux v1.6.0+).
bool plutoIsOmni(const std::string& uri);
bool plutoIsOmniIq8(const std::string& uri);

} // namespace dect2
