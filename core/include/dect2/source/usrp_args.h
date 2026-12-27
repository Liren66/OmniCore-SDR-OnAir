// UHD device-argument handling (a damaged USB serial string, #804; the packet size of a B2xx stream): pure functions, no UHD needed
#pragma once
#include <cstdlib>
#include <string>
#include <vector>

namespace dect2 {

// the value up to the first byte that is not printable ASCII, without trailing spaces or '?' (what libusb puts for a non-ASCII byte)
inline std::string usrpCleanSerial(const std::string& s) {
    size_t n = 0;
    while (n < s.size() && (unsigned char)s[n] >= 0x20 && (unsigned char)s[n] < 0x7f) n++;
    while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '?')) n--;
    return s.substr(0, n);
}

inline std::string usrpArgsWithoutSerial(const std::string& args) {
    std::string out;
    for (size_t p = 0; p <= args.size();) {
        size_t e = args.find(',', p);
        if (e == std::string::npos) e = args.size();
        const std::string kv = args.substr(p, e - p);
        if (!kv.empty() && kv.rfind("serial=", 0) != 0) out += (out.empty() ? "" : ",") + kv;
        p = e + 1;
    }
    return out;
}

// What to try, in order. UHD compares the serial byte for byte with the radio's, so a damaged descriptor never matches even when the text looks
// clean: a B2xx is then opened without it. Only when it is the one B2xx attached, so another radio is never opened by mistake.
inline std::vector<std::string> usrpOpenAttempts(const std::string& args, bool onlyOneB200) {
    std::vector<std::string> v{args};
    const std::string bare = usrpArgsWithoutSerial(args);
    if (onlyOneB200 && bare != args && ("," + args + ",").find(",type=b200,") != std::string::npos) v.push_back(bare);
    return v;
}

// UHD stream arguments for receiving from a B2xx opened with dargs: the samples per packet where UHD's own choice loses data, else "".
// sc8 in a frame of more than 8200 bytes: UHD takes 4092 samples, but the FPGA stores a whole packet before it sends it and its FIFO is then
// full, so at full rate (one sample per master clock) every packet overflows. 4090 pass.
// sc16 on Windows: WinUSB does about 20000 reads/s, one at a time, and a packet that fills the 16360-byte frame costs two (the part after the last
// whole 1024 bytes is read separately). 3834 samples are 15352 bytes, which end within the first 15360: one read.
inline std::string usrpRxStreamArgs(const std::string& dargs, const std::string& otw, bool windows) {
    const std::string a = "," + dargs, key = ",recv_frame_size=";
    if ((a + ",").find(",type=b200,") == std::string::npos) return "";
    const size_t p = a.find(key);
    const int frame = p == std::string::npos ? 0 : std::atoi(a.c_str() + p + key.size());
    if (otw == "sc8" && frame > 8200) return "spp=4090";
    if (otw == "sc16" && windows && frame > 15360) return "spp=3834";
    return "";
}

} // namespace dect2
