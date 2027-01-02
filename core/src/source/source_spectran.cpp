// Native driver for the Aaronia SPECTRAN V6 and V6 ECO (receive and transmit) through Aaronia's RTSA API, the C library that comes with
// the RTSA-Suite PRO (AaroniaRTSAAPI.dll on Windows, libAaroniaRTSAAPI.so on Linux). OnAir does not ship it: the user installs the
// RTSA-Suite PRO from aaronia.com/downloads, and the library is loaded at run time (native_common.h). The functions and structures used are
// declared in aartsa_min.h. Written from Aaronia's public documentation without a device: docs/SPECTRAN-V6.md says what is untested.
//
// Receive: the device is opened as "<type>/iqreceiver" (the default: the SDK's own resampler gives any rate; the rate is 1.5 x
// main/spanfreq) or "<type>/raw" (radio setting "Mode": receiver clock / a power-of-two decimation, the exact rates of the converter).
// The gain slider sets the reference level (main/reflevel, the level that fills the converter): 0 dB = +10 dBm, each dB more is 1 dB lower.
// The received samples count 0 dBm as an amplitude of 1 (10 log10 |IQ|^2 is dBm, as Aaronia's samples print it and as RTSA-Suite shows
// it: measured, docs/SPECTRAN-V6.md); they are scaled so that the reference level is 1.0, the full scale the rest of OnAir counts with.
// Transmit: "<type>/iqtransmitter"; the samples go out in timed packets (AARTSAAPI_SendPacket) kept a little ahead of the device's
// stream clock. Full scale 1.0 is sent as an amplitude of sqrt(0.05), Aaronia's 0 dBm of the transmitter, before main/transgain.
// Both at once (V6 ECO): "spectranv6eco/iqtransceiver", one open device for the receiver and the transmitter (TrxRadio below). A V6 ECO
// is listed three times, as the RTSA-Suite PRO has three profiles for it: RX (receives; the TX port is never switched on), TX
// (transmits) and RX+TX (both at once).
#include "native_common.h"
#include "aartsa_min.h"
#include "dect2/source/spectran_sweep.h"
#include "dect2/common/diag.h"
#include <atomic>
#include "native_realddc.h"
#include <cwchar>
#include <map>

namespace dect2 {
namespace native {

namespace aa = dect2::aartsa;

namespace {

std::wstring widen(const std::string& s) {
#ifdef _WIN32
    if (s.empty()) return std::wstring();
    const int n = MultiByteToWideChar(CP_ACP, 0, s.c_str(), (int)s.size(), nullptr, 0);
    std::wstring w((size_t)(n > 0 ? n : 0), L'\0');
    if (n > 0) MultiByteToWideChar(CP_ACP, 0, s.c_str(), (int)s.size(), &w[0], n);
    return w;
#else
    std::wstring w;
    for (unsigned char c : s) w += (wchar_t)c;
    return w;
#endif
}
std::string narrow(const wchar_t* w, size_t max) {
    std::string s;
    for (size_t i = 0; i < max && w[i]; i++) s += (w[i] > 0 && w[i] < 127) ? (char)w[i] : '?';
    return s;
}
std::string hexResult(aa::Result r) {
    switch (r) {
    case aa::kErrorNotInitialized: return "not initialised";
    case aa::kErrorNotFound: return "not found";
    case aa::kErrorBusy: return "busy (in use by another program, such as the RTSA-Suite PRO itself)";
    case aa::kErrorNotOpen: return "not open";
    case aa::kErrorNotConnected: return "not connected (unplugged?)";
    case aa::kErrorInvalidConfig: return "invalid configuration";
    case aa::kErrorMissingPathsFile: return "paths.xml of the RTSA-Suite PRO not found";
    case aa::kErrorValueInvalid: return "value not accepted";
    default: break;
    }
    char b[24];
    snprintf(b, sizeof b, "0x%08x", (unsigned)r);
    return b;
}

// Where the RTSA-Suite PRO puts the library. ONAIR_RTSA_DIR: the install folder when it is somewhere else.
// Windows: <install>\sdk\AaroniaRTSAAPI.dll, the libraries it needs in <install>; Linux: <install>/libAaroniaRTSAAPI.so.
constexpr const char* kLinuxDir = "/opt/aaronia-rtsa-suite/Aaronia-RTSA-Suite-PRO";
std::vector<std::string> rtsaInstallDirs() {
    std::vector<std::string> v;
    if (const char* e = getenv("ONAIR_RTSA_DIR")) if (*e) v.push_back(e);
#ifdef _WIN32
    for (const char* env : {"ProgramW6432", "ProgramFiles"})
        if (const char* pf = getenv(env)) v.push_back(std::string(pf) + "\\Aaronia AG\\Aaronia RTSA-Suite PRO");
    v.push_back("C:\\Program Files\\Aaronia AG\\Aaronia RTSA-Suite PRO");
#else
    v.push_back(kLinuxDir);
#endif
    return v;
}
#ifdef _WIN32
constexpr const char* kLibFile = "AaroniaRTSAAPI.dll";
constexpr char kSep = '\\';
#elif defined(__APPLE__)
constexpr const char* kLibFile = "libAaroniaRTSAAPI.dylib";
constexpr char kSep = '/';
#else
constexpr const char* kLibFile = "libAaroniaRTSAAPI.so";
constexpr char kSep = '/';
#endif
std::vector<std::string> rtsaLibNames() {
    std::vector<std::string> v;
    for (const auto& d : rtsaInstallDirs()) {
        v.push_back(d + kSep + "sdk" + kSep + kLibFile);
        v.push_back(d + kSep + kLibFile);
    }
#ifdef __APPLE__
    v.push_back("libAaroniaRTSAAPI.so");
#endif
    v.push_back(kLibFile);
    return v;
}
// the install folder of a library path: the folder of the file, or its parent when that is "sdk" (where paths.xml is looked for)
std::string installDirOf(const std::string& lib) {
    const size_t cut = lib.find_last_of("/\\");
    if (cut == std::string::npos) return std::string();
    std::string dir = lib.substr(0, cut);
    const size_t c2 = dir.find_last_of("/\\");
    std::string last = c2 == std::string::npos ? dir : dir.substr(c2 + 1);
    for (auto& ch : last) ch = (char)tolower((unsigned char)ch);
    if (last == "sdk" && c2 != std::string::npos) dir.resize(c2);
    return dir;
}

} // namespace

static const char* const kRtsaMissingMsg =
    "Aaronia RTSA-Suite PRO is not installed: the SPECTRAN V6 needs Aaronia's RTSA API library (AaroniaRTSAAPI), which comes with the "
    "RTSA-Suite PRO. Install it from aaronia.com/downloads (Windows or Linux), then restart OnAir SDR. docs/SPECTRAN-V6.md";

struct RtsaApi {
    aa::InitFn Init = nullptr;
    aa::InitWithPathFn InitWithPath = nullptr;
    aa::ShutdownFn Shutdown = nullptr;
    aa::VersionFn Version = nullptr;
    aa::OpenFn Open = nullptr;
    aa::CloseFn Close = nullptr;
    aa::RescanDevicesFn RescanDevices = nullptr;
    aa::OpenFn ResetDevices = nullptr;                      // optional (the same signature as Open): cures a start that delivers nothing
    aa::EnumDeviceFn EnumDevice = nullptr;
    aa::OpenDeviceFn OpenDevice = nullptr;
    aa::CloseDeviceFn CloseDevice = nullptr;
    aa::DeviceFn ConnectDevice = nullptr, DisconnectDevice = nullptr, StartDevice = nullptr, StopDevice = nullptr, GetDeviceState = nullptr;
    aa::GetPacketFn GetPacket = nullptr;
    aa::ConsumePacketsFn ConsumePackets = nullptr;
    aa::SendPacketFn SendPacket = nullptr;                  // transmit only
    aa::GetMasterStreamTimeFn GetMasterStreamTime = nullptr; // transmit only
    aa::ConfigRootFn ConfigRoot = nullptr;
    aa::ConfigFindFn ConfigFind = nullptr;
    aa::ConfigSetFloatFn ConfigSetFloat = nullptr;
    aa::ConfigSetStringFn ConfigSetString = nullptr;
    aa::ConfigGetFloatFn ConfigGetFloat = nullptr;          // optional: reads back a value the device adjusted
    bool ok = false;        // the library is there with every receive function
    bool ready = false;     // initialised and a library handle is open
    std::string why;        // why not ready
    aa::Handle h{nullptr};
    std::mutex mu;          // the library handle: listing, opening and closing take turns
    DynLib lib;

    RtsaApi() {
        if (nativeDisabled()) { why = "native radios are switched off (DECT2_NO_NATIVE)"; return; }
        if (!load()) { why = kRtsaMissingMsg; return; }
        ok = lib.get(Init, "AARTSAAPI_Init") && lib.get(Shutdown, "AARTSAAPI_Shutdown") && lib.get(Open, "AARTSAAPI_Open") &&
             lib.get(Close, "AARTSAAPI_Close") && lib.get(RescanDevices, "AARTSAAPI_RescanDevices") && lib.get(EnumDevice, "AARTSAAPI_EnumDevice") &&
             lib.get(OpenDevice, "AARTSAAPI_OpenDevice") && lib.get(CloseDevice, "AARTSAAPI_CloseDevice") &&
             lib.get(ConnectDevice, "AARTSAAPI_ConnectDevice") && lib.get(DisconnectDevice, "AARTSAAPI_DisconnectDevice") &&
             lib.get(StartDevice, "AARTSAAPI_StartDevice") && lib.get(StopDevice, "AARTSAAPI_StopDevice") &&
             lib.get(GetPacket, "AARTSAAPI_GetPacket") && lib.get(ConsumePackets, "AARTSAAPI_ConsumePackets") &&
             lib.get(ConfigRoot, "AARTSAAPI_ConfigRoot") && lib.get(ConfigFind, "AARTSAAPI_ConfigFind") &&
             lib.get(ConfigSetFloat, "AARTSAAPI_ConfigSetFloat") && lib.get(ConfigSetString, "AARTSAAPI_ConfigSetString");
        lib.opt(InitWithPath, "AARTSAAPI_Init_With_Path");
        lib.opt(Version, "AARTSAAPI_Version");
        lib.opt(ResetDevices, "AARTSAAPI_ResetDevices");
        lib.opt(GetDeviceState, "AARTSAAPI_GetDeviceState");
        lib.opt(ConfigGetFloat, "AARTSAAPI_ConfigGetFloat");
        lib.opt(SendPacket, "AARTSAAPI_SendPacket");
        lib.opt(GetMasterStreamTime, "AARTSAAPI_GetMasterStreamTime");
        if (!ok) { why = "the RTSA API library " + lib.path + " lacks functions OnAir SDR needs: install the current RTSA-Suite PRO from aaronia.com/downloads"; return; }
        // paths.xml (where the SDK finds its firmware and calibration files) is in the install folder; the older libraries without
        // Init_With_Path look for it themselves
        const std::string dir = installDirOf(lib.path);
        aa::Result r;
        if (InitWithPath && !dir.empty()) r = InitWithPath(aa::kMemoryMedium, widen(dir).c_str());
        else r = Init(aa::kMemoryMedium);
        if (aa::failed(r)) {
            why = "the RTSA API did not start (" + hexResult(r) + ")" + (dir.empty() ? std::string() : " with the install folder " + dir) +
                  ": reinstall the RTSA-Suite PRO, or set ONAIR_RTSA_DIR to its folder";
            fprintf(stderr, "SPECTRAN: %s\n", why.c_str());
            fflush(stderr);
            return;
        }
        if (aa::failed(r = Open(&h))) {
            why = "the RTSA API did not open (" + hexResult(r) + ")";
            fprintf(stderr, "SPECTRAN: %s\n", why.c_str());
            fflush(stderr);
            return;
        }
        ready = true;
        fprintf(stderr, "SPECTRAN: RTSA API %s loaded (version %u)%s\n", lib.path.c_str(), Version ? (unsigned)Version() : 0u,
                SendPacket && GetMasterStreamTime ? "" : ", without the transmit functions");
        fflush(stderr);
    }
    // Kept for the life of the program (as the SDRplay API): the library's own teardown at exit is not something to race with.
    ~RtsaApi() = default;

private:
    bool load() {
        if (getenv("DECT2_NATIVE_LIBDIR")) return lib.open(rtsaLibNames());   // tests: the fake library
#ifdef _WIN32
        // AaroniaRTSAAPI.dll is in <install>\sdk and needs the libraries in <install>: that folder is added to the search for them
        // (AddDllDirectory is looked up at run time, and the flags are spelled out: older MinGW headers lack them)
        typedef void* (WINAPI * AddDirFn)(const wchar_t*);
        const AddDirFn addDir = reinterpret_cast<AddDirFn>(reinterpret_cast<void*>(GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "AddDllDirectory")));
        constexpr DWORD kSearchDllLoadDir = 0x00000100, kSearchUserDirs = 0x00000400, kSearchDefaultDirs = 0x00001000;
        for (const auto& n : rtsaLibNames()) {
            if (n.find('\\') == std::string::npos) continue;
            if (GetFileAttributesW(dect2::u8file(n).c_str()) == INVALID_FILE_ATTRIBUTES) continue;
            const std::wstring wdir = widen(installDirOf(n)), wlib = widen(n);
            HMODULE m = nullptr;
            if (addDir) {
                if (!wdir.empty()) addDir(wdir.c_str());
                m = LoadLibraryExW(wlib.c_str(), nullptr, kSearchDefaultDirs | kSearchUserDirs | kSearchDllLoadDir);
            } else {
                SetDllDirectoryW(wdir.c_str());   // (Windows 7 without the update: the older way)
                m = LoadLibraryExW(wlib.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
                SetDllDirectoryW(nullptr);
            }
            if (m) { lib.h = (void*)m; lib.path = n; fprintf(stderr, "radio library: %s\n", n.c_str()); fflush(stderr); return true; }
            fprintf(stderr, "radio library %s is there but does not load (Windows error %lu)\n", n.c_str(), (unsigned long)GetLastError());
            fflush(stderr);
        }
#endif
        return lib.open(rtsaLibNames());
    }
};
static RtsaApi& rtsa() { static RtsaApi a; return a; }

bool spectranApiInstalled() { return rtsa().ok; }

namespace {

// ------------------------------------------------------------------ the models and their settings

struct Clock { const wchar_t* name; double hz; };
// device/receiverclock of the V6 (the RTSA-API-Samples README and SDR++ list them); the V6 ECO has no such item: it runs at 61.44 MHz
const Clock kClocks[] = {{L"46MHz", 46.08e6}, {L"61MHz", 61.44e6}, {L"76MHz", 76.8e6}, {L"92MHz", 92.16e6},
                         {L"122MHz", 122.88e6}, {L"184MHz", 184.32e6}, {L"245MHz", 245.76e6}};
constexpr double kEcoClockHz = 61.44e6;
const wchar_t* const kDecimation[] = {L"Full", L"1 / 2", L"1 / 4", L"1 / 8", L"1 / 16", L"1 / 32", L"1 / 64", L"1 / 128", L"1 / 256", L"1 / 512"};
constexpr int kDecimations = 10;
constexpr double kIqRateOverSpan = 1.5;    // iqreceiver: the packets come at 1.5 x main/spanfreq (RTSA-API-Samples README)
// transmit: with a narrower main/spanfreq the device takes the packets and sends nothing. Measured on a V6 ECO 150XA-6 (RTSA-Suite PRO
// 3.0.3, a 1 Msps tone at 433.92 MHz heard by a second receiver on the TX output): silent at 1 and 10 MHz, there at 20 and 50 MHz.
constexpr double kTxMinSpanHz = 20e6;
constexpr double kEcoTxMinHz = 22e6;       // the lowest frequency of the V6 ECO's transmitter, and of its receiver while it can transmit too
// Below that the RX+TX entry leaves the device at 22 MHz and moves the signal inside the 20 MHz the device carries around it: the
// transmitter by the frequency its packets say (measured: a carrier sent so at 19 MHz is there, at its level), the receiver by running
// wider and shifting and decimating as the RX entry does below its lowest centre (main/demodcenterfreq starts at 22 MHz too).
// This far down, where the band is still flat enough:
constexpr double kEcoTrxReachHz = 8e6;
constexpr double kEcoTrxTopRateHz = 30e6;   // 1.5 x the 20 MHz span both directions share
constexpr double kEcoTrxClearHz = 1e6;     // the receiver's own centre is kept this far outside the band it delivers
double ecoTrxDeviceHz(double f) { return f < kEcoTxMinHz && f >= kEcoTxMinHz - kEcoTrxReachHz ? kEcoTxMinHz : f; }
// receive below the lowest main/centerfreq of the iqreceiver mode (5 MHz on that V6 ECO: a lower value comes back "adjusted" to it and the
// device stays at 5 MHz): the device stays at its lowest centre and runs `decim` times the rate, and the driver shifts the wanted
// frequency to zero, filters and decimates. kEcoIqTopRateHz is where the ECO's iqreceiver rate stops growing (measured: 59.2137 Msps).
constexpr int kLowMaxDecim = 4096;
// A V6 ECO that was started above this and is then tuned below it while it streams often stays set up for where it started: what is
// below about 4 MHz is then gone or weak and other carriers stand in its place (measured: started at 10.1 or 9 MHz and tuned to 5.5 or
// 5 MHz, a broadcast carrier on 3.955 MHz was missing in 11 of 21 tries; started at 8 MHz or lower, or on the frequency itself, in
// none of 19). Small steps afterwards do not cure it. So a retune down across it closes the device and starts it on the new frequency.
constexpr double kEcoLowBandHz = 8e6;
constexpr double kEcoIqTopRateHz = 59.2e6;
constexpr double kRefTopDbm = 10;          // gain 0 dB = this reference level
constexpr double kGainMaxDb = 60;
constexpr double kZeroDbmAmp = 0.22360679774997896;   // sqrt(0.05): 0 dBm of the transmitter, as Aaronia's samples send it
constexpr int64_t kTxBlock = 16384;        // samples per transmit packet (as Aaronia's IQTransmitter sample)

// the amplitude of a received level: 0 dBm is 1 (not the transmitter's sqrt(0.05), which read 13 dB too much)
double ampForDbm(double dbm) { return std::pow(10.0, dbm / 20.0); }

struct Model { bool eco; const char* type; const char* name; double maxRateHz, minHz, maxHz; };
const Model kModels[] = {
    {false, "spectranv6", "Aaronia SPECTRAN V6", 245.76e6, 9e3, 20e9},    // 9 kHz with the option, 6/8 GHz standard, up to 20 GHz (PLUS)
    {true, "spectranv6eco", "Aaronia SPECTRAN V6 ECO", 61.44e6, 9e3, 8e9},
};
const Model* modelOf(const std::string& type) {
    for (const auto& m : kModels) if (type == m.type) return &m;
    return nullptr;
}

RadioSetting numberSetting(const std::string& key, const std::string& label, const std::string& help, double lo, double hi, double step,
                           const std::string& unit, const std::string& def, bool restart) {
    RadioSetting r;
    r.type = RadioSetting::Number;
    r.key = key; r.label = label; r.help = help;
    r.minV = lo; r.maxV = hi; r.step = step; r.unit = unit; r.def = def; r.restart = restart;
    return r;
}

// The entries of one device. A V6 has one for everything (kEntryAll: it receives or transmits, one after the other); a V6 ECO has three.
constexpr double kEcoDcWidthHz = 400e3;   // the width of the ECO's fast DC offset correction as the RTSA API sets it (read on a V6 ECO 150XA-6)
enum Entry { kEntryAll, kEntryRx, kEntryTx, kEntryTrx };

std::vector<RadioSetting> spectranSettings(bool eco, Entry entry) {
    std::vector<RadioSetting> v = {ppmSetting(0.01)};
    if (entry == kEntryTrx)
        v.push_back(choiceSetting("txidle", "TX port between transmissions",
                                  "Off (the default): the transmitter is switched on when a transmission starts and off when it ends, so nothing\n"
                                  "leaves the TX port in between and its light is off; the receiver stops for about 2 s at each of the two.\n"
                                  "Ready: the transmitter stays on (the light too) and the receiver is not interrupted; until the first\n"
                                  "transmission a weak carrier (about -95 dBm) leaves the TX port, so it needs a load or an antenna.",
                                  {"off", "ready"}, {"Off", "Ready"}, "off", true));
    else
    v.push_back(choiceSetting("mode", "Mode",
                              "IQ receiver (the default): any sample rate; the RTSA API filters and resamples (the rate is 1.5 x its span).\n"
                              "Raw: the converter's clock divided by 1 to 512, the exact rates of the hardware and the least work for the computer;\n"
                              "OnAir SDR takes the smallest of those at or above the rate the mode asks for.",
                              {"iq", "raw"}, {"IQ receiver (any rate)", "Raw (clock / decimation)"}, "iq", true));
    if (eco)
        v.push_back(choiceSetting("preamp", "RF amplifier",
                                  "calibration/preamp of the V6 ECO. Keep: what the RTSA API chooses. Off for strong signals, Amp 1 / Amp 2 for weak ones.",
                                  {"keep", "auto", "off", "amp1", "amp2"}, {"Keep", "Auto", "Off", "Amp 1", "Amp 2"}, "keep"));
    else
        v.push_back(choiceSetting("preamp", "RF amplifier",
                                  "calibration/preamp of the V6: the amplifier and the preamplifier in front of the converter. Keep: what the RTSA API chooses.",
                                  {"keep", "Auto", "None", "Amp", "Preamp", "Both"}, {"Keep", "Auto", "None", "Amp", "Preamp", "Both"}, "keep"));
    if (eco && entry != kEntryTx)
        v.push_back(choiceSetting("dcfix", "DC offset correction",
                                  "The device corrects its DC offset fast over a width around the tuned frequency, 400 kHz as the RTSA API sets it.\n"
                                  "That keeps the noise near the centre low, but a carrier nearer the centre than about 0.8 of the width is taken\n"
                                  "for an offset: a line of its own then appears 0.66 of the width from the carrier, towards the centre, about\n"
                                  "76 dB under the reference level. Narrower: carriers further out are left alone, and the noise near the centre\n"
                                  "rises (by about 5 dB at 100 kHz, 10 dB at 20 kHz, 13 dB with Off, within some ten kHz of the centre).\n"
                                  "Keep: as the RTSA API sets it, and back to that after another choice.",
                                  {"keep", "100000", "20000", "off"}, {"Keep (400 kHz)", "100 kHz", "20 kHz", "Off"}, "keep"));
    if (eco && entry == kEntryRx)
        v.push_back(choiceSetting("sweepfast", "Sweep speed (sweep panel)",
                                  "How the device sweeps by itself for the sweep panel (main/fsweep). Ultra fast (the default): the device's\n"
                                  "ultra fast sweep. Normal: its usual one, about a third as fast.",
                                  {"fast", "normal"}, {"Ultra fast", "Normal"}, "fast"));
    if (!eco) {
        v.push_back(choiceSetting("clock", "Receiver clock",
                                  "device/receiverclock: the converter's rate. Auto: the slowest one that carries the sample rate (the least USB load).",
                                  {"auto", "46MHz", "61MHz", "76MHz", "92MHz", "122MHz", "184MHz", "245MHz"},
                                  {"Auto", "46.08 MHz", "61.44 MHz", "76.80 MHz", "92.16 MHz", "122.88 MHz", "184.32 MHz", "245.76 MHz"}, "auto", true));
        v.push_back(choiceSetting("rxchan", "Input", "device/receiverchannel: the RF input the samples come from.", {"Rx1", "Rx2"}, {"RX 1", "RX 2"}, "Rx1", true));
        v.push_back(choiceSetting("agc", "Gain control",
                                  "device/gaincontrol. Manual (default): the reference level follows the gain slider. Peak / Power: the device sets the reference level itself and the gain slider has no effect.",
                                  {"keep", "manual", "peak", "power"}, {"Keep", "Manual", "Peak", "Power"}, "manual"));
    }
    v.push_back(choiceSetting("usbcomp", "USB compression",
                              "device/usbcompression. Compressed: less USB traffic for the high rates; Raw: the samples as the converter makes them.",
                              {"keep", "auto", "compressed", "raw"}, {"Keep", "Auto", "Compressed", "Raw"}, "keep", true));
    v.push_back(choiceSetting("sclk", "Stream clock",
                              "device/sclksource: what the device's time stamps and clock follow. GPS / PPS / 10 MHz need that signal on the device.",
                              {"keep", "Consumer", "Oscillator", "GPS", "PPS", "10MHz"}, {"Keep", "Consumer", "Oscillator", "GPS", "PPS", "10 MHz reference"}, "keep", true));
    if (entry != kEntryRx)
    v.push_back(numberSetting("txlead", "TX lead time",
                              "How far ahead of the device's clock OnAir SDR queues transmit packets. More: no gaps on a busy computer; less: a quicker\n"
                              "key-up. Aaronia's samples use 50 ms for the V6 and 500 ms for the V6 ECO.",
                              0.02, 2.0, 0.01, "s", eco ? "0.5" : "0.05", false));
    return v;
}

// Every radio this program has open (by serial): the API's list does not show those as ready, so a rescan keeps the last entries
std::mutex gKnownMu;
std::vector<DeviceInfo> gKnown;
int gOpenCount = 0;

// Every device this program has open, and as what (by serial, under gKnownMu): a second open of one device is refused in plain words
std::map<std::string, std::string> gOpenAs;

// nativeArgs: "<type>|<serial>", and for the TX and the RX+TX entry of a V6 ECO "<type>|<serial>|tx" and "<type>|<serial>|trx"
bool splitArgs(const std::string& a, std::string& type, std::string& serial, Entry* entry = nullptr) {
    const size_t bar = a.find('|');
    if (bar == std::string::npos) return false;
    type = a.substr(0, bar);
    serial = a.substr(bar + 1);
    Entry e = kEntryAll;
    const size_t bar2 = serial.find('|');
    if (bar2 != std::string::npos) {
        const std::string what = serial.substr(bar2 + 1);
        serial.resize(bar2);
        if (what == "tx") e = kEntryTx;
        else if (what == "trx") e = kEntryTrx;
        else return false;
    }
    const Model* m = modelOf(type);
    if (!m || serial.empty()) return false;
    if (e == kEntryAll && m->eco) e = kEntryRx;
    if (e != kEntryAll && e != kEntryRx && !m->eco) return false;
    if (entry) *entry = e;
    return true;
}

std::string mhz(double hz) { char b[40]; snprintf(b, sizeof b, "%.6g MHz", hz / 1e6); return b; }

// An opened device and its config tree (the receiver and the transmitter both use it)
struct Dev {
    aa::Device d{nullptr};
    aa::Config root{nullptr};
    bool open = false, connected = false, started = false;
    std::string warn;   // values the API adjusted, for the start message
    bool resetFirst = false;   // the next openAs() resets the device first (after a start that did not run)
    std::string openSerial;    // of the open device (gOpenAs)

    bool openAs(const std::string& type, const std::string& mode, const std::string& serial, std::string& err) {
        auto& api = rtsa();
        if (!api.ready) { err = api.why.empty() ? std::string(kRtsaMissingMsg) : "SPECTRAN: " + api.why; return false; }
        {
            std::lock_guard<std::mutex> g(gKnownMu);
            const auto it = gOpenAs.find(serial);
            if (it != gOpenAs.end()) {
                err = "SPECTRAN " + serial + " is already open in OnAir SDR (as " + it->second + "), and it works in one way at a time. To receive and "
                      "transmit at once, choose its RX+TX entry for the receiver and for the transmitter (V6 ECO); else stop the other use first.";
                return false;
            }
        }
        std::lock_guard<std::mutex> lk(api.mu);
        const std::wstring wtype = widen(type + "/" + mode), wserial = widen(serial);
        // The library looks for the devices again before every open (measured on a V6 ECO: a second open without it either fails with
        // "not found" or connects and never streams). Not while this program has another device open: its stream would be disturbed.
        bool othersOpen;
        { std::lock_guard<std::mutex> g(gKnownMu); othersOpen = gOpenCount > 0; }
        // A V6 ECO that was last opened as a transmitter starts as a receiver and delivers nothing, and one that was last a receiver
        // does not reach the running state as a transmitter at about every second start (both measured); AARTSAAPI_ResetDevices
        // before the open in the other of the two cures it. The device is ready again about 3 s later.
        static std::map<std::string, bool> lastWasTx;   // (api.mu) by serial
        const bool tx = mode == "iqtransmitter";
        const auto last = lastWasTx.find(serial);
        const bool changed = last != lastWasTx.end() && last->second != tx;
        lastWasTx[serial] = tx;
        if ((changed || resetFirst) && !othersOpen && api.ResetDevices) {
            fprintf(stderr, "SPECTRAN: %s is reset before it is opened as a %s\n", serial.c_str(), tx ? "transmitter" : "receiver");
            fflush(stderr);
            api.ResetDevices(&api.h);
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }
        resetFirst = false;
        // The library looks for the devices again, and the device has to be in its list and ready, before every open. Measured on a V6
        // ECO: an open while the library is still looking (kRetry), or while the device is not ready yet (right after it was closed,
        // reset or plugged in), fails with "not found" or connects and delivers nothing. Ready comes 2.7 s after a reset.
        if (!othersOpen) {
            const std::wstring wfamily = widen(type);
            const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(8000);
            for (;;) {
                const bool done = api.RescanDevices(&api.h, 500) != aa::kRetry;
                bool ready = false;
                for (int32_t i = 0; i < 8 && !ready; i++) {
                    aa::DeviceInfo di;
                    memset(&di, 0, sizeof di);
                    di.cbsize = sizeof di;
                    if (api.EnumDevice(&api.h, wfamily.c_str(), i, &di) != aa::kOk) break;
                    if (wserial == di.serialNumber) ready = di.ready;
                }
                if ((done && ready) || std::chrono::steady_clock::now() > end) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
            }
        }
        aa::Result r = api.OpenDevice(&api.h, &d, wtype.c_str(), wserial.c_str());
        if (aa::failed(r)) { err = "SPECTRAN " + serial + ": cannot open it as " + type + "/" + mode + " (" + hexResult(r) + ")"; return false; }
        open = true;
        openSerial = serial;
        { std::lock_guard<std::mutex> g(gKnownMu); gOpenCount++; gOpenAs[serial] = mode; }
        if (aa::failed(r = api.ConfigRoot(&d, &root))) { err = "SPECTRAN " + serial + ": no configuration tree (" + hexResult(r) + ")"; return false; }
        return true;
    }
    // false only when the item exists and refused the value
    bool setStr(const wchar_t* path, const std::wstring& value, std::string* err = nullptr) {
        auto& api = rtsa();
        aa::Config c{nullptr};
        if (aa::failed(api.ConfigFind(&d, &root, &c, path))) return true;   // this model has no such item
        const aa::Result r = api.ConfigSetString(&d, &c, value.c_str());
        if (r == aa::kWarningValueAdjusted || r == aa::kWarningValueDisabled) addNote(warn, narrow(path, 64) + " adjusted by the device");
        if (aa::failed(r)) { if (err) *err = narrow(path, 64) + " = " + narrow(value.c_str(), 64) + " refused (" + hexResult(r) + ")"; return false; }
        return true;
    }
    bool has(const wchar_t* path) {
        aa::Config c{nullptr};
        return !aa::failed(rtsa().ConfigFind(&d, &root, &c, path));
    }
    // the value an item has now; false when the item or the library's getter is missing
    bool getNum(const wchar_t* path, double& v) {
        auto& api = rtsa();
        aa::Config c{nullptr};
        if (!api.ConfigGetFloat || aa::failed(api.ConfigFind(&d, &root, &c, path))) return false;
        return !aa::failed(api.ConfigGetFloat(&d, &c, &v));
    }
    // got: the value the device took (read back when it says it adjusted it and the library can tell)
    aa::Result setNum(const wchar_t* path, double value, double* got = nullptr) {
        auto& api = rtsa();
        aa::Config c{nullptr};
        if (got) *got = value;
        aa::Result r = api.ConfigFind(&d, &root, &c, path);
        if (aa::failed(r)) return r;
        r = api.ConfigSetFloat(&d, &c, value);
        if (got && !aa::failed(r) && api.ConfigGetFloat) {   // what the device took, also when it says nothing (a device-side gain control or a quantised step)
            double v = value;
            if (!aa::failed(api.ConfigGetFloat(&d, &c, &v))) *got = v;
        }
        if (r == aa::kWarningValueAdjusted || r == aa::kWarningValueDisabled) {
            double v = value;
            if (got && api.ConfigGetFloat && !aa::failed(api.ConfigGetFloat(&d, &c, &v))) *got = v;
            char b[160];
            if (got && v != value) snprintf(b, sizeof b, "%s %.6g adjusted by the device to %.6g", narrow(path, 64).c_str(), value, v);
            else snprintf(b, sizeof b, "%s %.6g adjusted by the device", narrow(path, 64).c_str(), value);
            addNote(warn, b);
        }
        return r;
    }
    bool connectStart(std::string& err) {
        auto& api = rtsa();
        aa::Result r = api.ConnectDevice(&d);
        if (aa::failed(r)) { err = "SPECTRAN: the device did not connect (" + hexResult(r) + "): is it on a USB 3 port, and not in use by the RTSA-Suite PRO?"; return false; }
        connected = true;
        if (aa::failed(r = api.StartDevice(&d))) { err = "SPECTRAN: the device did not start (" + hexResult(r) + ")"; return false; }
        started = true;
        return true;
    }
    void stopDisconnect() {
        auto& api = rtsa();
        if (started) api.StopDevice(&d);
        if (connected) api.DisconnectDevice(&d);
        started = connected = false;
    }
    void close() {
        if (!open) return;
        stopDisconnect();
        auto& api = rtsa();
        { std::lock_guard<std::mutex> lk(api.mu); api.CloseDevice(&api.h, &d); }
        open = false;
        d.d = nullptr; root.d = nullptr;
        std::lock_guard<std::mutex> g(gKnownMu);
        if (gOpenCount > 0) gOpenCount--;
        gOpenAs.erase(openSerial);
    }
};

// The V6 ECO opened as "spectranv6eco/iqtransceiver": one open device that receives and transmits. The receiver (SpectranSource) and
// the transmitter (SpectranTx) of the RX+TX entry share one of these by serial (trxRadioFor): the first of the two that starts opens the
// device, the other one joins it, in either order, and the last one that stops closes it. Every other receiver has one of its own.
// Measured on a V6 ECO 150XA-6 on a USB 3 port of the computer (RTSA-Suite PRO 3.0.3), the TX port on the RX port through a cable and a
// limiter, the transmit gain at -30 dB and below:
//  - the receiver is at main/centerfreqrx (22 MHz to 8 GHz) and delivers 1.5 x main/demodspanfreq around main/demodcenterfreq;
//  - device/transmittermode Off: nothing leaves the TX port and its light is off. Stream: the light is on, and an idle transmitter
//    leaves a carrier of about -95 dBm on the cable. Changed while it streams, either way, it is taken, and the receiver delivers
//    nothing for 2.0 s;
//  - device/transmitterautomute set before the start: what is sent goes out as without it, and after the first transmission the idle
//    carrier is gone (below -99 dBm); set while it streams it changes nothing;
//  - main/transgain, main/centerfreqrx (5 ms without samples), main/demodcenterfreq (0.1 ms) and main/reflevel are taken while it streams;
//  - the transmit frequency is the one the packets say (main/centerfreqtx changed while it streams moves nothing), and with a
//    main/spanfreq below 20 MHz nothing is sent.
struct TrxRadio {
    std::mutex mu;                       // every call on the device: the stream thread's GetPacket, a retune, the transmitter
    Dev dev;
    std::atomic<int> waiting{0};         // calls waiting for mu: the stream thread steps aside for them (a std::mutex is not fair)
    std::atomic<int64_t> packets{0};     // received packets: the transmitter waits for them to come again after it switched itself on
    uint64_t opens = 0;                  // (mu) counts the opens: a transmitter attached to an earlier one finds out that it is gone
    std::atomic<bool> rxAttached{false}; // (written under mu) a receiver has it: it reads the packets
    bool txAttached = false;             // (mu) a transmitter is sending through it
    bool txReady = false;                // (mu) device/transmittermode stays Stream (radio setting "txidle")
    bool txOn = false;                   // (mu) device/transmittermode is Stream now
    double spanHz = 0;                   // (mu) main/spanfreq: the widest signal the transmitter can send through it
};
std::mutex gTrxMu;
std::map<std::string, std::weak_ptr<TrxRadio>> gTrx;   // (gTrxMu) by serial: the RX+TX entries in use
// the one TrxRadio of a device's RX+TX entry, for its receiver and its transmitter
std::shared_ptr<TrxRadio> trxRadioFor(const std::string& serial) {
    std::lock_guard<std::mutex> g(gTrxMu);
    for (auto it = gTrx.begin(); it != gTrx.end();) it = it->second.expired() ? gTrx.erase(it) : std::next(it);
    std::shared_ptr<TrxRadio> r = gTrx[serial].lock();
    if (!r) gTrx[serial] = r = std::make_shared<TrxRadio>();
    return r;
}

// the raw mode's clock and decimation for a rate: the smallest rate at or above it (the slowest clock among equals); the fastest there is
// when none reaches it
struct RawPlan { int clock = -1; int decim = 0; double rate = 0; };
RawPlan rawPlan(double want, bool eco, int fixedClock) {
    RawPlan best, fastest;
    const int n = eco ? 1 : (int)(sizeof kClocks / sizeof kClocks[0]);
    for (int c = 0; c < n; c++) {
        if (fixedClock >= 0 && c != fixedClock) continue;
        const double hz = eco ? kEcoClockHz : kClocks[c].hz;
        for (int k = 0; k < kDecimations; k++) {
            const double r = hz / double(1 << k);
            if (r > fastest.rate) fastest = {eco ? -1 : c, k, r};
            if (r >= want * 0.999 && (best.rate == 0 || r < best.rate - 0.5)) best = {eco ? -1 : c, k, r};
        }
    }
    return best.rate > 0 ? best : fastest;
}
int clockIndex(const std::string& name) {
    for (int c = 0; c < (int)(sizeof kClocks / sizeof kClocks[0]); c++) if (widen(name) == kClocks[c].name) return c;
    return -1;
}

} // namespace

// Tests (tests/source/test_spectran.cpp): the raw mode's clock and decimation for a rate
double spectranRawRateForTest(double want, bool eco, int* clockIdx, int* decimLog2) {
    const RawPlan p = rawPlan(want, eco, -1);
    if (clockIdx) *clockIdx = p.clock;
    if (decimLog2) *decimLog2 = p.decim;
    return p.rate;
}

// ------------------------------------------------------------------ receive

class SpectranSource : public NativeSource {
public:
    SpectranSource(std::string type, std::string serial, bool trx = false)
        : type_(std::move(type)), serial_(std::move(serial)), trx_(trx), radio_(trx ? trxRadioFor(serial_) : std::make_shared<TrxRadio>()) {
        const Model* m = modelOf(type_);
        eco_ = m && m->eco;
    }
    ~SpectranSource() override { stop(); }

protected:
    bool openDevice(const TuneSettings& s, std::string& err) override {
        if (!rtsa().ok) { err = kRtsaMissingMsg; openFailure_ = OpenFailure::Final; return false; }
        if (!rtsa().ready) { err = "SPECTRAN: " + rtsa().why; openFailure_ = OpenFailure::Final; return false; }
        if (trx_ && (!rtsa().SendPacket || !rtsa().GetMasterStreamTime)) {
            err = "SPECTRAN: this RTSA API library has no transmit functions (AARTSAAPI_SendPacket): install the current RTSA-Suite PRO, or choose the RX entry";
            openFailure_ = OpenFailure::Final;
            return false;
        }
        std::lock_guard<std::mutex> lk(api_);
        lastSet_ = s;
        mode_ = trx_ ? "trx" : radioOption(s, "mode", "iq") == "raw" ? "raw" : "iq";
        if (trx_ && dev_.started) {
            // the transmitter of this entry started first and has the device open and running: the receiver joins it
            centreMin_ = 0;
            decim_ = 1;
            if (!apply(s, err, false)) return false;
            radio_->rxAttached = true;
            fprintf(stderr, "SPECTRAN: the receiver joins %s %s, which its transmitter has open\n", type_.c_str(), serial_.c_str());
            fflush(stderr);
            return true;
        }
        if (!dev_.openAs(type_, mode_ == "raw" ? "raw" : trx_ ? "iqtransceiver" : "iqreceiver", serial_, err)) {
            if (err.find("already open in OnAir SDR") != std::string::npos) openFailure_ = OpenFailure::Final;   // (trying again does not help)
            return false;
        }
        radio_->opens++;
        radio_->txAttached = false;
        fprintf(stderr, "SPECTRAN: opened %s %s (%s mode)\n", type_.c_str(), serial_.c_str(), mode_.c_str());
        fflush(stderr);
        // the lowest centre the device takes in this mode: asked for 0 Hz, it answers with the value it adjusted that to
        centreMin_ = 0;
        decim_ = 1;
        if (mode_ == "iq") {
            double low = 0;
            const aa::Result r = dev_.setNum(L"main/centerfreq", 0, &low);
            if (!aa::failed(r) && low > 0 && low < 100e6) centreMin_ = low;
        }
        if (!apply(s, err, false) || !dev_.connectStart(err)) return false;
        radio_->rxAttached = true;   // (from now on the transmitter of an RX+TX entry sends through it)
        return true;
    }
    bool configure(const TuneSettings& s, std::string& err, bool live) override {
        // the stream thread steps aside while a retune waits (a std::mutex is not fair: it would take api_ again at once); released on every return
        struct CfgWait { std::atomic<int>& c; explicit CfgWait(std::atomic<int>& x) : c(x) { c++; } ~CfgWait() { c--; } } cfgWait(cfgWaiting_);
        { std::lock_guard<std::mutex> lk(api_); lastSet_ = s; }
        if (live) {
            bool startAgain = false;
            {
                std::lock_guard<std::mutex> lk(api_);
                if (!dev_.open) return false;
                const Plan p = plan(s);
                startAgain = eco_ && mode_ == "iq" && startedHz_ > kEcoLowBandHz && p.centre < kEcoLowBandHz;
                if (!startAgain && p.decim == decim_) return apply(s, err, true);
            }
            if (startAgain) {
                // (see kEcoLowBandHz; the stream thread itself calls this after it reopened a lost device: then it was just started there)
                const bool self = std::this_thread::get_id() == th_.get_id();
                if (self) { std::lock_guard<std::mutex> lk(api_); return apply(s, err, true); }
                fprintf(stderr, "SPECTRAN: tuned from above %s to below it: the device is started again on the new frequency\n", mhz(kEcoLowBandHz).c_str());
                fflush(stderr);
                stopStream();
                closeDevice();
                // (an open right after the close mostly delivers nothing, which is found out only 6 s later: the reset comes first)
                { std::lock_guard<std::mutex> lk(api_); dev_.resetFirst = true; }
                bool ok = false;
                for (int i = 0; i < 3 && !ok; i++) {
                    err.clear();
                    ok = openDevice(s, err);
                    if (!ok) { closeDevice(); std::this_thread::sleep_for(std::chrono::milliseconds(500)); }
                }
                if (!ok) return false;
                startStream();
                return waitForStreamStart(err);
            }
            // across the device's lowest centre, or far enough below it for another span: the stream is stopped for it, as for a new rate
            // (the stream thread itself calls this after it reopened a lost device: nothing to stop then)
            const bool self = std::this_thread::get_id() == th_.get_id();
            if (!self) stopStream();
            bool ok;
            {
                std::lock_guard<std::mutex> lk(api_);
                ok = setUpAgain(s, err);
            }
            if (!self) startStream();
            return ok;
        }
        std::lock_guard<std::mutex> lk(api_);
        if (!dev_.open) return false;
        return setUpAgain(s, err);   // a new rate (the stream thread is stopped)
    }
    // (under api_, the stream thread stopped) A new rate or span. The V6 ECO takes main/spanfreq and main/centerfreq while it streams (the
    // new rate arrives within 0.1 s, behind a few packets still at the old one), and a disconnect and connect of the open device leaves
    // it without samples (both measured on a V6 ECO 150XA-6): it is left running. The V6 is stopped, set up and started, as documented.
    bool setUpAgain(const TuneSettings& s, std::string& err) {
        if (eco_ && mode_ != "raw" && dev_.started) return apply(s, err, false);   // (the raw mode was not measured)
        dev_.stopDisconnect();
        return apply(s, err, false) && dev_.connectStart(err);
    }
    void closeDevice() override {
        std::lock_guard<std::mutex> lk(api_);
        radio_->rxAttached = false;
        if (radio_->txAttached) return;   // (the transmitter of the RX+TX entry goes on sending through it, and closes it when it ends)
        dev_.close();
    }
    bool txBusy() {
        std::lock_guard<std::mutex> lk(api_);
        return radio_->txAttached;
    }
    bool waitForStreamStart(std::string& err) override {
        // the API says the real rate in every packet (stepFrequency): the first one is waited for, up to 6 s (a V6 ECO: 1.5 to 3.7 s after the start, measured)
        waitFirstPacket();
        // A V6 ECO now and then starts, says it runs and delivers nothing (measured: about one start in ten, more after it was used in
        // another mode); closing it, AARTSAAPI_ResetDevices and opening it again cures that, at times only the second time. Done twice at
        // most, and only when this program has no other SPECTRAN open (the reset is for all of them).
        // (not under a transmitter that sends through the device)
        for (int attempt = 0; attempt < 2 && firstRate_.load() <= 0 && run_ && rtsa().ResetDevices && !txBusy(); attempt++) {
            fprintf(stderr, "SPECTRAN: no samples within %d s of the start: the device is reset and opened again\n", kFirstPacketS);
            fflush(stderr);
            stopStream();
            TuneSettings again;
            bool alone;
            {
                std::lock_guard<std::mutex> lk(api_);
                again = lastSet_;
                dev_.close();
                { std::lock_guard<std::mutex> g(gKnownMu); alone = gOpenCount == 0; }
                if (alone) { std::lock_guard<std::mutex> g(rtsa().mu); rtsa().ResetDevices(&rtsa().h); }
            }
            bool ok = false;
            std::string e;
            if (alone) {
                // the device is back on the bus about 3 s after the reset
                std::this_thread::sleep_for(std::chrono::milliseconds(2500));
                for (int i = 0; i < 12 && !ok; i++) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    e.clear();
                    ok = openDevice(again, e);
                    if (!ok) closeDevice();
                }
            } else {
                ok = openDevice(again, e);
            }
            if (!ok) { err = e.empty() ? std::string("SPECTRAN: the device did not open again after its reset") : e; return false; }
            startStream();
            waitFirstPacket();
        }
        const double got = firstRate_.load();
        if (got > 0) {
            if (std::fabs(got / decim_ - rate_) > 1.0) {
                fprintf(stderr, "SPECTRAN: the device delivers %.6g Msps (%.6g were planned)\n", got / decim_ / 1e6, rate_ / 1e6);
                fflush(stderr);
            }
            rate_ = got / decim_;
        } else if (run_) {
            addNote(err, "the SPECTRAN sent no samples within 6 s of its start");
        }
        return true;
    }
    // the API says the real rate in every packet (stepFrequency): the first one is waited for (a V6 ECO: 1.5 to 3.7 s after the start)
    static constexpr int kFirstPacketS = 6;
    void waitFirstPacket() {
        const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(kFirstPacketS);
        while (std::chrono::steady_clock::now() < end && firstRate_.load() <= 0 && run_)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    void streamLoop() override {
        aa::Packet pk;
        while (run_) {
            aa::Result r;
            {
                std::lock_guard<std::mutex> lk(api_);
                if (!dev_.started) return;
                memset(&pk, 0, sizeof pk);
                pk.cbsize = sizeof pk;
                r = rtsa().GetPacket(&dev_.d, 0, 0, &pk);
                if (r == aa::kOk) {
                    convert(pk);
                    rtsa().ConsumePackets(&dev_.d, 0, 1);
                }
            }
            if (r == aa::kOk) {
                if (cfgWaiting_.load() > 0) {
                    if (!trx_) std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    else {   // the transmitter asks for the device many times a second: it is let in at once, and nothing is slept away
                        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(5);
                        while (cfgWaiting_.load() > 0 && std::chrono::steady_clock::now() < end) std::this_thread::yield();
                    }
                }
                continue;
            }
            if (r == aa::kEmpty || r == aa::kRetry) { std::this_thread::sleep_for(std::chrono::milliseconds(1)); continue; }
            if (run_) { fprintf(stderr, "SPECTRAN: the stream ended (%s)\n", hexResult(r).c_str()); fflush(stderr); }
            return;   // (NativeSource opens it again every second until it is back)
        }
    }

private:
    // (under api_) live: the stream runs, only the frequency, the reference level and the amplifier change
    bool apply(const TuneSettings& s, std::string& err, bool live) {
        dev_.warn.clear();
        const Plan lowPlan = plan(s);
        const double f = lowPlan.centre;
        if (!live) {
            if (radioOption(s, "rxchan", "Rx1") == "Rx2") dev_.setStr(L"device/receiverchannel", L"Rx2");
            else dev_.setStr(L"device/receiverchannel", L"Rx1");
            dev_.setStr(L"device/outputformat", L"iq");
            for (const char* key : {"usbcomp", "sclk"}) {
                const std::string v = radioOption(s, key, "keep");
                if (v != "keep") dev_.setStr(std::string(key) == "usbcomp" ? L"device/usbcompression" : L"device/sclksource", widen(v));
            }
            const double want = s.sampleRate > 0 ? s.sampleRate : 2e6;
            const int fixed = eco_ ? -1 : clockIndex(radioOption(s, "clock", "auto"));
            double planned = want;
            if (mode_ == "raw") {
                const RawPlan p = rawPlan(want, eco_, fixed);
                if (!setClock(p.clock, err)) return false;
                if (!dev_.setStr(L"main/decimation", kDecimation[p.decim], &err)) { err = "SPECTRAN: " + err; return false; }
                planned = p.rate;
            } else if (mode_ == "trx") {
                // main/spanfreq is the band of both directions (the transmitter sends nothing below kTxMinSpanHz); the receiver's rate
                // is 1.5 x main/demodspanfreq. The transmitter is set up before the start, and left alone when the rate changes later.
                radio_->txReady = radioOption(s, "txidle", "off") == "ready";
                if (!dev_.started) {
                    std::string e;
                    if (!dev_.setStr(L"device/transmitterautomute", L"true", &e) ||
                        !dev_.setStr(L"device/transmittermode", radio_->txReady ? L"Stream" : L"Off", &e)) {
                        err = "SPECTRAN: " + e;
                        return false;
                    }
                    radio_->txOn = radio_->txReady;
                }
                const double span = std::max(kTxMinSpanHz, lowPlan.hwRate / kIqRateOverSpan);
                if (dev_.started && radio_->txAttached && span > radio_->spanHz + 1.0) {
                    err = "SPECTRAN: while it transmits, the RX+TX entry receives at up to " + std::to_string((int)(radio_->spanHz * kIqRateOverSpan / 1e6)) +
                          " Msps (its span is " + mhz(radio_->spanHz) + "): stop the transmitter for a higher rate";
                    return false;
                }
                if (!dev_.started || span > radio_->spanHz + 1.0) {
                    double took = span;
                    const aa::Result r = dev_.setNum(L"main/spanfreq", span, &took);
                    if (aa::failed(r)) { err = "SPECTRAN: a span of " + mhz(span) + " was refused (" + hexResult(r) + ")"; return false; }
                    radio_->spanHz = took;
                }
                const aa::Result r = dev_.setNum(L"main/demodspanfreq", lowPlan.hwRate / kIqRateOverSpan);
                if (aa::failed(r)) { err = "SPECTRAN: a receive span of " + mhz(lowPlan.hwRate / kIqRateOverSpan) + " was refused (" + hexResult(r) + ")"; return false; }
                if (lowPlan.decim != decim_) {
                    decim_ = lowPlan.decim;
                    if (decim_ > 1) { ddcI_.design(decim_); ddcQ_.design(decim_); }
                }
                if (decim_ > 1) {
                    fprintf(stderr, "SPECTRAN: %s is below the RX+TX entry's lowest centre (%s): the device stays there at %.6g Msps, shifted and decimated by %d\n",
                            mhz(lowPlan.centre + lowPlan.shift).c_str(), mhz(kEcoTxMinHz).c_str(), lowPlan.hwRate / 1e6, decim_);
                    fflush(stderr);
                }
            } else {
                // iqreceiver: the span is the rate / 1.5, and must stay within the receiver clock / 1.5 (V6: the slowest clock that does)
                if (!eco_) {
                    int c = fixed;
                    if (c < 0) {
                        const int n = (int)(sizeof kClocks / sizeof kClocks[0]);
                        c = n - 1;
                        for (int i = 0; i < n; i++) if (kClocks[i].hz >= lowPlan.hwRate * 0.999) { c = i; break; }
                    }
                    if (!setClock(c, err)) return false;
                }
                const aa::Result r = dev_.setNum(L"main/spanfreq", lowPlan.hwRate / kIqRateOverSpan);
                if (aa::failed(r)) { err = "SPECTRAN: a span of " + mhz(lowPlan.hwRate / kIqRateOverSpan) + " was refused (" + hexResult(r) + ")"; return false; }
                if (lowPlan.decim != decim_) {
                    decim_ = lowPlan.decim;
                    if (decim_ > 1) { ddcI_.design(decim_); ddcQ_.design(decim_); }
                }
                if (decim_ > 1) {
                    fprintf(stderr, "SPECTRAN: %s is below the device's lowest centre (%s): the device stays there at %.6g Msps, shifted and decimated by %d\n",
                            mhz(lowPlan.centre + lowPlan.shift).c_str(), mhz(centreMin_).c_str(), lowPlan.hwRate / 1e6, decim_);
                    fflush(stderr);
                }
            }
            rate_ = planned;
            requested_ = s.sampleRate;
            firstRate_ = 0;
            // (packets still at the rate of before a change are not taken for the new rate: for half a second only the planned one counts)
            expectRate_ = mode_ == "raw" ? 0 : lowPlan.hwRate;
            expectUntil_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
            checkRate(s.sampleRate, err);
        }
        aa::Result r;
        if (mode_ == "trx") {
            // (the receiver of the V6 ECO's transceiver starts at 22 MHz: a lower frequency comes back adjusted to that)
            // With the 20 MHz the transmitter needs, the noise rises around the receiver's own centre (measured on a V6 ECO at 146.55 MHz,
            // 4 Msps: 2.7 dB over 400 kHz, 11 dB with the DC offset correction off, against a flat floor in the RX entry). So the receiver
            // is tuned beside what it delivers, wherever that still lies in the flat part of the span: its centre a megahertz outside.
            const Model* const mdl = modelOf(type_);
            const double off = lowPlan.hwRate / 2 + kEcoTrxClearHz;
            double rxHz = f;
            if (off + lowPlan.hwRate / 3 <= radio_->spanHz / 2) rxHz = mdl && f + off > mdl->maxHz ? f - off : f + off;
            double took = rxHz;
            r = dev_.setNum(L"main/centerfreqrx", rxHz, &took);
            if (!aa::failed(r) && std::fabs(took - rxHz) > 1.0) {
                err = "SPECTRAN: the RX+TX entry cannot receive on " + mhz(f) + " (the nearest frequency it takes is " + mhz(took) +
                      "): choose the RX entry of this device for that";
                openFailure_ = OpenFailure::Final;
                return false;
            }
            if (!aa::failed(r)) r = dev_.setNum(L"main/demodcenterfreq", f);
        } else {
            r = dev_.setNum(L"main/centerfreq", f);
        }
        if (aa::failed(r)) { err = "SPECTRAN: the device refused " + mhz(f) + " (" + hexResult(r) + ")"; return false; }
        if (!live && !dev_.started) startedHz_ = f;   // (a set-up before the start: where the device will be started)
        shift_ = lowPlan.shift;
        wantedHz_ = lowPlan.centre + lowPlan.shift;
        deviceHz_ = f;
        ddcRate_ = 0;   // (the next packet tunes the shift)
        saidOff_ = false;
        if (live) expectUntil_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
        if (const Model* m = modelOf(type_)) addNote(err, freqSpecNote(eco_ ? "SPECTRAN V6 ECO" : "SPECTRAN V6", s.centerHz, m->minHz, m->maxHz));
        const std::string agc = radioOption(s, "agc", eco_ ? "keep" : "manual");   // the gain slider needs the device's manual gain control
        if (agc != "keep") dev_.setStr(L"device/gaincontrol", widen(agc));
        const std::string pre = radioOption(s, "preamp", "keep");
        if (pre != "keep") dev_.setStr(L"calibration/preamp", widen(pre));
        // the ECO's fast DC offset correction takes a carrier nearer the centre than about 0.8 of its width (400 kHz as delivered) for an offset
        // and answers with a line of its own, 0.66 of the width from the carrier; narrower or off, the noise near the centre rises instead
        const std::string dc = eco_ ? radioOption(s, "dcfix", "keep") : "keep";
        const wchar_t* const dcBypass = L"calibration/SpectranV6EcoDCFastOffset1/bypass";
        const wchar_t* const dcWidth = L"calibration/SpectranV6EcoDCFastOffset1/frequency";
        const double dcHz = atof(dc.c_str());   // a number: that width in Hz
        if (dcHz >= 1000 || dc == "off") {
            if (!dcChanged_) {   // what the device had, for Keep to put back (the device keeps a change until it is opened anew)
                double w = 0;
                dcWidth0_ = dev_.getNum(dcWidth, w) && w >= 1000 ? w : kEcoDcWidthHz;
                dcChanged_ = true;
            }
            if (dcHz >= 1000) { dev_.setStr(dcBypass, L"false"); dev_.setNum(dcWidth, dcHz); }
            else dev_.setStr(dcBypass, L"true");
        } else if (dcChanged_) {
            dev_.setStr(dcBypass, L"false");
            dev_.setNum(dcWidth, dcWidth0_);
            dcChanged_ = false;
        }
        // the gain slider is the reference level; it can be set while streaming (as SDR++ does)
        const double ref = kRefTopDbm - std::clamp(s.gainDb, 0.0, kGainMaxDb);
        double took = ref;
        r = dev_.setNum(L"main/reflevel", ref, &took);
        if (!aa::failed(r)) {
            std::lock_guard<std::mutex> g(scaleMu_);
            scale_ = float(1.0 / ampForDbm(took));
            if (std::fabs(took - ref) > 0.5) {
                char b[200];
                if (agc == "peak" || agc == "power")
                    snprintf(b, sizeof b, "SPECTRAN: the gain control is %s, so the device keeps its own reference level (%.3g dBm) and the gain slider has no effect; choose Manual in the radio settings", agc.c_str(), took);
                else
                    snprintf(b, sizeof b, "SPECTRAN: the reference level is %.3g dBm, not the %.3g dBm the gain slider asked for (the device's range or steps)", took, ref);
                addNote(err, b);
            }
        } else if (r != aa::kErrorNotFound) {
            fprintf(stderr, "SPECTRAN: main/reflevel %.3g dBm was refused (%s)\n", ref, hexResult(r).c_str());
            fflush(stderr);
            DIAG(284064, "The SPECTRAN refused the reference level of %.3g dBm with code %s, so the gain slider has no effect.", ref, hexResult(r).c_str());
            addNote(err, "SPECTRAN: the device refused the reference level (" + hexResult(r) + "): the gain slider has no effect");
        }
        if (!dev_.warn.empty() && !live) addNote(err, "SPECTRAN: " + dev_.warn);
        return true;
    }
    // What the device is asked for. From its lowest centre up: the frequency itself and the rate. Below it (iqreceiver mode): the device
    // stays at its lowest centre and runs `decim` times the rate, wide enough for the flat part of what it delivers (a third of its rate to
    // each side) to reach the wanted frequency and half the output rate beyond it; convert() shifts and decimates.
    struct Plan {
        double centre = 0;   // of the device
        double shift = 0;    // the wanted frequency against it (negative), 0 when the device is on it
        int decim = 1;
        double hwRate = 0;   // the rate asked of the device
    };
    Plan plan(const TuneSettings& s) const {
        Plan p;
        p.centre = ppmCorrectedHz(std::max(s.centerHz, 0.0), radioPpm(s));
        const double want = s.sampleRate > 0 ? s.sampleRate : 2e6;
        p.hwRate = want;
        const bool trxLow = mode_ == "trx" && p.centre < kEcoTxMinHz && p.centre >= kEcoTxMinHz - kEcoTrxReachHz;
        const double cmin = trxLow ? kEcoTxMinHz : centreMin_;
        if ((mode_ != "iq" && !trxLow) || !(cmin > 0) || p.centre >= cmin) return p;
        p.shift = p.centre - cmin;
        p.centre = cmin;
        const Model* m = modelOf(type_);
        const double top = trxLow ? kEcoTrxTopRateHz : eco_ ? kEcoIqTopRateHz : (m ? m->maxRateHz : 245.76e6);
        const int most = std::clamp((int)std::floor(top / want), 2, kLowMaxDecim);
        const int least = std::clamp((int)std::ceil(3 * -p.shift / want + 1.5), 2, most);
        // from 2, 3, 4, 6, 8, 12 ... and the one in use kept while it is wide enough and not more than four times too wide: tuning around
        // on short wave then seldom asks for another span
        p.decim = decim_;
        if (p.decim < least || p.decim > most || p.decim > 4 * least) {
            p.decim = 2;
            while (p.decim < least) p.decim = (p.decim & (p.decim - 1)) ? p.decim / 3 * 4 : p.decim / 2 * 3;
            p.decim = std::min(p.decim, most);
        }
        p.hwRate = want * p.decim;
        return p;
    }
    bool setClock(int c, std::string& err) {
        if (c < 0 || !dev_.has(L"device/receiverclock")) return true;
        std::string e;
        if (dev_.setStr(L"device/receiverclock", kClocks[c].name, &e)) return true;
        err = "SPECTRAN: " + e;
        return false;
    }
    // (under api_) one packet into the ring: I/Q in volts, scaled so that the reference level is 1.0
    void convert(const aa::Packet& pk) {
        if (!pk.fp32 || pk.num <= 0) return;
        radio_->packets++;
        if (pk.stepFrequency > 0 && firstRate_.load() <= 0 &&
            (!(expectRate_ > 0) || std::fabs(pk.stepFrequency - expectRate_) < 1.0 || std::chrono::steady_clock::now() > expectUntil_))
            firstRate_ = pk.stepFrequency;
        const int64_t stride = pk.stride >= 2 ? pk.stride : 2;
        float sc;
        { std::lock_guard<std::mutex> g(scaleMu_); sc = scale_; }
        // where the device is, by its own word: the centre and the rate of this packet. Half a second after a set-up or a retune they
        // have to be what was asked for; when they are not, the log says so once (the picture is then on another frequency or scale).
        const double at = pk.spanFrequency > 0 && pk.startFrequency > 0 ? pk.startFrequency + pk.spanFrequency / 2 : 0;
        if (!saidOff_ && mode_ != "raw" && std::chrono::steady_clock::now() > expectUntil_) {
            const bool rateOff = expectRate_ > 0 && pk.stepFrequency > 0 && std::fabs(pk.stepFrequency - expectRate_) > 1.0;
            const bool centreOff = at > 0 && deviceHz_ > 0 && std::fabs(at - deviceHz_) > 1000.0;
            if (rateOff || centreOff) {
                saidOff_ = true;
                fprintf(stderr, "SPECTRAN: the device is at %s and %.6g Msps, where %s and %.6g Msps were asked for\n", mhz(at).c_str(), pk.stepFrequency / 1e6,
                        mhz(deviceHz_).c_str(), expectRate_ / 1e6);
                fflush(stderr);
            }
        }
        if (decim_ > 1) {
            // below the device's lowest centre: shifted to zero and decimated. The filter takes real samples, so I and Q go through it one
            // after the other, each at half the gain: out = F(I) + j F(Q)
            // (the shift is the wanted frequency against the centre this packet says it has, which is the device's lowest one unless
            // the packet is still from before a change)
            const double shift = at > 0 ? wantedHz_ - at : shift_;
            if (pk.stepFrequency > 0 && (pk.stepFrequency != ddcRate_ || std::fabs(shift - ddcShift_) > 0.5)) {
                ddcRate_ = pk.stepFrequency;
                ddcShift_ = shift;
                ddcI_.tune(ddcRate_, shift, 0.5);
                ddcQ_.tune(ddcRate_, shift, 0.5);
            }
            if (!(ddcRate_ > 0)) return;
            ddcI_.process(pk.fp32, (size_t)pk.num, (size_t)stride, partI_);
            ddcQ_.process(pk.fp32 + 1, (size_t)pk.num, (size_t)stride, partQ_);
            const size_t n = std::min(partI_.size(), partQ_.size());
            conv_.resize(n);
            for (size_t i = 0; i < n; i++) conv_[i] = cf32((partI_[i].real() - partQ_[i].imag()) * sc, (partI_[i].imag() + partQ_[i].real()) * sc);
            partI_.clear();
            partQ_.clear();
            if (n) push(conv_.data(), n);
            return;
        }
        conv_.resize((size_t)pk.num);
        for (int64_t k = 0; k < pk.num; k++) conv_[(size_t)k] = cf32(pk.fp32[k * stride] * sc, pk.fp32[k * stride + 1] * sc);
        push(conv_.data(), conv_.size());
    }

    std::string type_, serial_, mode_ = "iq";   // mode_: iq, raw, or trx (the RX+TX entry)
    bool eco_ = false, trx_ = false;
    std::shared_ptr<TrxRadio> radio_;   // the device; the RX+TX entry shares it with its transmitter (trxRadioFor)
    Dev& dev_ = radio_->dev;
    std::mutex& api_ = radio_->mu;  // the device's calls: the stream thread's GetPacket against a retune (and the transmitter)
    std::atomic<double> firstRate_{0};
    std::mutex scaleMu_;
    float scale_ = 1;
    std::atomic<int>& cfgWaiting_ = radio_->waiting;
    // below the device's lowest centre (api_): that centre (0: not known, nothing is shifted), the wanted frequency against it, the
    // decimation (1: the device is on the frequency) and the packet rate the shift was last tuned for
    double centreMin_ = 0, shift_ = 0, ddcRate_ = 0;
    double startedHz_ = 0;                                   // the device's centre when it was last started (kEcoLowBandHz)
    double wantedHz_ = 0, deviceHz_ = 0, ddcShift_ = 0;     // the frequency asked for, the device's centre for it, the shift last tuned
    bool dcChanged_ = false;                                 // the fast DC offset correction was narrowed or switched off by the radio setting
    double dcWidth0_ = 0;                                    // its width before that
    bool saidOff_ = false;                                   // the log already says that the device is not where it was asked to be
    TuneSettings lastSet_;                                   // (api_) what was last asked for: for the open after a reset
    double expectRate_ = 0;                                  // the packet rate planned at the last set-up (0: any)
    std::chrono::steady_clock::time_point expectUntil_{};
    int decim_ = 1;
    RealDdc ddcI_, ddcQ_;
    std::vector<cf32> partI_, partQ_;
};

// ------------------------------------------------------------------ transmit

class SpectranTx : public TxSink {
public:
    SpectranTx(std::string type, std::string serial, bool trx = false) : type_(std::move(type)), serial_(std::move(serial)), trx_(trx) {
        const Model* m = modelOf(type_);
        eco_ = m && m->eco;
    }
    ~SpectranTx() override { close(); }

    bool open(const TxTune& t, std::string& err) override {
        stuck_ = false;
        if (trx_) {
            // the RX+TX entry: through the device its receiver has open; with no receiver the transmitter opens it, and a receiver may join
            int a = attach(t, err);
            if (a < 0 && stuck_ && rtsa().ResetDevices) {
                fprintf(stderr, "SPECTRAN: the device did not start running: once more after a reset\n");
                fflush(stderr);
                err.clear();
                a = attach(t, err, true);
            }
            if (a < 0 && err.empty()) err = "SPECTRAN: the device did not open";
            return a == 1;
        }
        if (openOnce(t, err)) return true;
        if (!stuck_ || !rtsa().ResetDevices) return false;
        // (the same as for the receiver: a start that stays in its starting state is cured by a reset)
        fprintf(stderr, "SPECTRAN: the transmitter did not start running: once more after a reset\n");
        fflush(stderr);
        err.clear();
        dev_.resetFirst = true;
        return openOnce(t, err);
    }
    bool openOnce(const TxTune& t, std::string& err) {
        close();
        if (!rtsa().ok) { err = kRtsaMissingMsg; return false; }
        if (!rtsa().SendPacket || !rtsa().GetMasterStreamTime) { err = "SPECTRAN: this RTSA API library has no transmit functions (AARTSAAPI_SendPacket): install the current RTSA-Suite PRO"; return false; }
        if (!dev_.openAs(type_, "iqtransmitter", serial_, err)) { dev_.close(); return false; }
        rate_ = t.sampleRate > 0 ? t.sampleRate : 1e6;
        const double f = ppmCorrectedHz(txRadioHz(t), ppmOf(t));
        double tookHz = f;
        aa::Result r = dev_.setNum(L"main/centerfreq", f, &tookHz);
        if (aa::failed(r)) { err = "SPECTRAN: the transmitter refused " + mhz(f) + " (" + hexResult(r) + ")"; dev_.close(); return false; }
        // (a V6 ECO's transmitter starts at 22 MHz: a lower frequency comes back adjusted to that, and the signal would go out there)
        if (std::fabs(tookHz - f) > 1.0) {
            err = "SPECTRAN: the transmitter cannot send on " + mhz(f) + ": the nearest frequency it takes is " + mhz(tookHz);
            dev_.close();
            return false;
        }
        // the span is the band the SDK's modulator covers: the signal's rate (or the radio setting), and never less than kTxMinSpanHz
        double span = std::max(rate_, kTxMinSpanHz);
        {
            const auto it = t.radio.find("txspan");
            if (it != t.radio.end()) { const double v = atof(it->second.c_str()); if (v > 0) span = v; }
        }
        if (aa::failed(r = dev_.setNum(L"main/spanfreq", span))) { err = "SPECTRAN: a transmit span of " + mhz(span) + " was refused (" + hexResult(r) + ")"; dev_.close(); return false; }
        if (aa::failed(r = dev_.setNum(L"main/transgain", t.gainDb))) { err = "SPECTRAN: the transmit gain was refused (" + hexResult(r) + ")"; dev_.close(); return false; }
        {
            const auto it = t.radio.find("txlead");
            lead_ = it != t.radio.end() && atof(it->second.c_str()) > 0 ? atof(it->second.c_str()) : (eco_ ? 0.5 : 0.05);
        }
        centerHz_ = f;
        if (!dev_.connectStart(err)) { dev_.close(); return false; }
        // the transmitter takes a moment to run (Aaronia's sample waits for the state)
        if (rtsa().GetDeviceState) {
            const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (rtsa().GetDeviceState(&dev_.d) != aa::kRunning) {
                if (std::chrono::steady_clock::now() > end) { err = "SPECTRAN: the transmitter did not start running within 5 s (is the TX option enabled on this device?)"; stuck_ = true; dev_.close(); return false; }
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        }
        if (!dev_.warn.empty()) addNote(err, "SPECTRAN: " + dev_.warn);
        first_ = true;
        return true;
    }
    // (under r.mu) The transmitter of an RX+TX entry with no receiver running: it opens the device as a transceiver itself, with the
    // transmitter on. A receiver that starts later joins it (SpectranSource::openDevice). False: err says why (stuck_: it did not run).
    bool openTrx(TrxRadio& r, const TxTune& t, bool resetFirst, std::string& err) {
        if (!rtsa().ok) { err = kRtsaMissingMsg; return false; }
        if (!rtsa().SendPacket || !rtsa().GetMasterStreamTime) { err = "SPECTRAN: this RTSA API library has no transmit functions (AARTSAAPI_SendPacket): install the current RTSA-Suite PRO"; return false; }
        r.dev.close();
        r.dev.resetFirst = resetFirst;
        r.dev.warn.clear();
        if (!r.dev.openAs(type_, "iqtransceiver", serial_, err)) { r.dev.close(); return false; }
        r.opens++;
        r.txAttached = false;
        {
            const auto it = t.radio.find("txidle");
            r.txReady = it != t.radio.end() && it->second == "ready";
        }
        std::string e;
        double span = std::max(t.sampleRate > 0 ? t.sampleRate : 1e6, kTxMinSpanHz), took = 0;
        aa::Result res = aa::kOk;
        r.dev.setStr(L"device/outputformat", L"iq");   // (as the receiver does: the transceiver has the item and refuses it)
        if (!r.dev.setStr(L"device/transmitterautomute", L"true", &e) ||
            !r.dev.setStr(L"device/transmittermode", L"Stream", &e)) {
            err = "SPECTRAN: " + e;
        } else if (aa::failed(res = r.dev.setNum(L"main/spanfreq", span, &took))) {
            err = "SPECTRAN: a span of " + mhz(span) + " was refused (" + hexResult(res) + ")";
        } else {
            r.spanHz = took;
            r.txOn = true;
            r.dev.setNum(L"main/demodspanfreq", 1e6);   // (the receive side, until a receiver joins: little to carry and to throw away)
            r.dev.setNum(L"main/transgain", t.gainDb);  // (before the transmitter is live; attach() checks the answer)
            if (r.dev.connectStart(err) && rtsa().GetDeviceState) {
                const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(8);
                while (rtsa().GetDeviceState(&r.dev.d) != aa::kRunning) {
                    if (std::chrono::steady_clock::now() > end) { err = "SPECTRAN: the device did not start running within 8 s (is the TX option enabled on it?)"; stuck_ = true; break; }
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }
            }
        }
        if (!err.empty()) { r.dev.close(); return false; }
        fprintf(stderr, "SPECTRAN: opened %s %s (trx mode, by its transmitter)\n", type_.c_str(), serial_.c_str());
        fflush(stderr);
        return true;
    }
    // (under r.mu) the packets nobody receives are taken off the device while the transmitter has it alone
    static void drain(TrxRadio& r) {
        if (r.rxAttached.load() || !r.dev.started) return;
        aa::Packet pk;
        for (int i = 0; i < 64; i++) {
            memset(&pk, 0, sizeof pk);
            pk.cbsize = sizeof pk;
            if (rtsa().GetPacket(&r.dev.d, 0, 0, &pk) != aa::kOk) break;
            rtsa().ConsumePackets(&r.dev.d, 0, 1);
        }
    }
    // The transmitter of an RX+TX entry: through the one device of that entry, which its receiver has open or which it opens itself.
    // 1: it sends through it; 0: refused, err says why; -1: the device did not open (err, stuck_)
    int attach(const TxTune& t, std::string& err, bool resetFirst = false) {
        close();
        const std::shared_ptr<TrxRadio> r = trxRadioFor(serial_);
        Waiting w(*r);
        std::unique_lock<std::mutex> lk(r->mu);
        if (r->dev.started && r->txAttached) { err = "SPECTRAN: this device is already transmitting"; return 0; }
        const bool own = !r->dev.started;
        if (own && !openTrx(*r, t, resetFirst, err)) return -1;
        // (from here on a refusal leaves a device this transmitter opened closed again)
        struct Undo { TrxRadio& r; bool own; ~Undo() { if (own) r.dev.close(); } } undo{*r, own};
        rate_ = t.sampleRate > 0 ? t.sampleRate : 1e6;
        if (rate_ > r->spanHz + 1.0) {
            err = "SPECTRAN: while it receives, the RX+TX entry sends signals up to " + mhz(r->spanHz) + " wide, and this one needs " + mhz(rate_) +
                  ": stop the receiver, or choose the TX entry of this device";
            return 0;
        }
        const double f = ppmCorrectedHz(txRadioHz(t), ppmOf(t));
        const double devHz = ecoTrxDeviceHz(f);
        double tookHz = devHz;
        aa::Result res = r->dev.setNum(L"main/centerfreqtx", devHz, &tookHz);
        if (aa::failed(res)) { err = "SPECTRAN: the transmitter refused " + mhz(f) + " (" + hexResult(res) + ")"; return 0; }
        if (std::fabs(tookHz - devHz) > 1.0) {
            err = "SPECTRAN: the transmitter cannot send on " + mhz(f) + ": the nearest frequency it takes is " + mhz(tookHz);
            return 0;
        }
        if (aa::failed(res = r->dev.setNum(L"main/transgain", t.gainDb))) { err = "SPECTRAN: the transmit gain was refused (" + hexResult(res) + ")"; return 0; }
        {
            const auto it = t.radio.find("txlead");
            lead_ = it != t.radio.end() && atof(it->second.c_str()) > 0 ? atof(it->second.c_str()) : 0.5;
        }
        centerHz_ = f;
        const uint64_t opens = r->opens;
        r->txAttached = true;   // (a receiver that stops from now on leaves the device open)
        undo.own = false;
        if (!r->txOn) {
            // the transmitter is off between transmissions: it is switched on, and the receiver delivers nothing for about 2 s (measured).
            // The packets are sent once the receiver delivers again, or after 1.5 s when it never stopped.
            // Seen once in six such starts on a V6 ECO: the receiver stayed silent until the transmitter was switched off and on again.
            // So when it is not back within 6 s, that is done, once.
            std::string e;
            if (!r->dev.setStr(L"device/transmittermode", L"Stream", &e)) { r->txAttached = false; err = "SPECTRAN: " + e; return 0; }
            r->txOn = true;
            for (int attempt = 0; attempt < 2; attempt++) {
                const int64_t before = r->packets.load();
                lk.unlock();
                const auto t0 = std::chrono::steady_clock::now();
                auto lastNew = t0;
                int64_t last = before;
                bool gap = false, back = false;
                for (;;) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    const auto now = std::chrono::steady_clock::now();
                    const int64_t p = r->packets.load();
                    if (p != last) { if (gap) { back = true; break; } last = p; lastNew = now; }
                    else if (now - lastNew > std::chrono::milliseconds(300)) gap = true;
                    if ((!gap && now - t0 > std::chrono::milliseconds(1500)) || now - t0 > std::chrono::seconds(6)) break;
                    if (!r->rxAttached.load()) break;   // (the receiver stopped meanwhile: nothing to wait for)
                }
                lk.lock();
                if (!r->dev.started || r->opens != opens) break;
                if (back || !gap || !r->rxAttached.load() || attempt == 1) break;
                fprintf(stderr, "SPECTRAN: the receiver delivers nothing 6 s after the transmitter was switched on: the transmitter is switched off and on again\n");
                fflush(stderr);
                r->dev.setStr(L"device/transmittermode", L"Off");
                lk.unlock();
                std::this_thread::sleep_for(std::chrono::milliseconds(2500));
                lk.lock();
                if (!r->dev.started || r->opens != opens) break;
                r->dev.setStr(L"device/transmittermode", L"Stream");
            }
            if (!r->dev.started || r->opens != opens) { err = "SPECTRAN: the device was closed while its transmitter was switched on"; return 0; }
        }
        radio_ = r;
        opens_ = opens;
        first_ = true;
        if (!own) fprintf(stderr, "SPECTRAN: %s transmits through the device its receiver has open (%s, %.6g Msps)\n", serial_.c_str(), mhz(f).c_str(), rate_ / 1e6);
        fflush(stderr);
        if (!r->dev.warn.empty() && own) addNote(err, "SPECTRAN: " + r->dev.warn);
        return 1;
    }
    bool write(const cf32* x, size_t n, std::string& err) override {
        if (!radio_ && !dev_.started) { err = "SPECTRAN: the transmitter is not open"; return false; }
        while (n > 0) {
            const size_t m = std::min<size_t>(n, (size_t)kTxBlock);
            buf_.resize(2 * m);
            for (size_t i = 0; i < m; i++) {
                // 1.0 = Aaronia's 0 dBm before main/transgain (-3.8 dBm measured on a V6 ECO); beyond full scale is clipped (TxSink)
                buf_[2 * i] = std::clamp(x[i].real(), -1.f, 1.f) * (float)kZeroDbmAmp;
                buf_[2 * i + 1] = std::clamp(x[i].imag(), -1.f, 1.f) * (float)kZeroDbmAmp;
            }
            if (!send(buf_.data(), (int64_t)m, first_ ? aa::kPacketStreamStart | aa::kPacketSegmentStart : 0, err)) return false;
            first_ = false;
            x += m; n -= m;
        }
        return true;
    }
    // The frequency and the gain while it sends. The frequency is the one the packets say (measured), so it moves with the next packet
    // written, a lead time later at the antenna; the rate stays.
    bool retune(const TxTune& t, std::string& err) override {
        if (!radio_ && !dev_.started) { err = "SPECTRAN: the transmitter is not open"; return false; }
        if (t.sampleRate > 0 && std::fabs(t.sampleRate - rate_) > 1.0) { err = "SPECTRAN: the transmit rate cannot change while it sends"; return false; }
        const double f = ppmCorrectedHz(txRadioHz(t), ppmOf(t));
        if (eco_ && f < kEcoTxMinHz && (!radio_ || ecoTrxDeviceHz(f) != kEcoTxMinHz)) { err = "SPECTRAN: the transmitter cannot send on " + mhz(f) + ": its lowest frequency is " + mhz(kEcoTxMinHz); return false; }
        aa::Result res;
        if (radio_) {
            Waiting w(*radio_);
            std::lock_guard<std::mutex> lk(radio_->mu);
            if (!radio_->dev.started || radio_->opens != opens_) { err = "SPECTRAN: the transmitter is not open"; return false; }
            radio_->dev.setNum(L"main/centerfreqtx", ecoTrxDeviceHz(f));
            res = radio_->dev.setNum(L"main/transgain", t.gainDb);
        } else {
            dev_.setNum(L"main/centerfreq", f);
            res = dev_.setNum(L"main/transgain", t.gainDb);
        }
        if (aa::failed(res)) { err = "SPECTRAN: the transmit gain was refused (" + hexResult(res) + ")"; return false; }
        centerHz_ = f;
        return true;
    }
    void close() override {
        if (!radio_ && !dev_.open) return;
        if ((radio_ || dev_.started) && !first_) {
            // the end of the stream: 1 ms of silence that carries the end flags, then wait for it to have gone out (at most 2 s)
            const int64_t m = std::max<int64_t>(1, (int64_t)(rate_ / 1000));
            buf_.assign((size_t)(2 * m), 0.f);
            std::string e;
            if (send(buf_.data(), m, aa::kPacketSegmentEnd | aa::kPacketStreamEnd, e)) {
                const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
                double now = 0;
                while (std::chrono::steady_clock::now() < end && !aa::failed(streamTime(now)) && now < next_)
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }
        if (radio_) {
            // a receiver keeps the device, and the transmitter is switched off again unless it is to stay ready; with no receiver it is closed
            Waiting w(*radio_);
            std::lock_guard<std::mutex> lk(radio_->mu);
            if (radio_->dev.open && radio_->opens == opens_) {
                radio_->txAttached = false;
                if (!radio_->rxAttached.load()) radio_->dev.close();
                else if (!radio_->txReady && radio_->dev.started) { radio_->dev.setStr(L"device/transmittermode", L"Off"); radio_->txOn = false; }
            }
            radio_.reset();
        }
        dev_.close();
        first_ = true;
    }
    double sampleRate() const override { return rate_; }
    bool fullDuplex() const override { return radio_ != nullptr; }
    std::string name() const override { return eco_ ? "SPECTRAN V6 ECO" : "SPECTRAN V6"; }

private:
    static double ppmOf(const TxTune& t) {
        const auto it = t.radio.find("ppm");
        if (it == t.radio.end()) return 0;
        const double p = atof(it->second.c_str());
        return p > -1000 && p < 1000 ? p : 0;
    }
    // a call on the shared device is announced, so that the receiver's stream thread lets it in (TrxRadio::waiting)
    struct Waiting {
        TrxRadio& r;
        explicit Waiting(TrxRadio& x) : r(x) { r.waiting++; }
        ~Waiting() { r.waiting--; }
    };
    // the device's stream clock and a packet to it: its own device, or the one the receiver has open (gone: not open)
    aa::Result streamTime(double& now) {
        if (!radio_) return rtsa().GetMasterStreamTime(&dev_.d, &now);
        Waiting w(*radio_);
        std::lock_guard<std::mutex> lk(radio_->mu);
        if (!radio_->dev.started || radio_->opens != opens_) return aa::kErrorNotOpen;
        drain(*radio_);
        return rtsa().GetMasterStreamTime(&radio_->dev.d, &now);
    }
    aa::Result sendPacket(const aa::Packet& p) {
        if (!radio_) return rtsa().SendPacket(&dev_.d, 0, &p);
        Waiting w(*radio_);
        std::lock_guard<std::mutex> lk(radio_->mu);
        if (!radio_->dev.started || radio_->opens != opens_) return aa::kErrorNotOpen;
        return rtsa().SendPacket(&radio_->dev.d, 0, &p);
    }
    std::string clockLost() const {
        return "SPECTRAN: the device's stream clock is not readable (unplugged?)";
    }
    // one timed packet; paced so that the queue stays about lead_ ahead of the device's clock
    bool send(float* iq, int64_t m, uint64_t flags, std::string& err) {
        double now = 0;
        if (aa::failed(streamTime(now))) { err = clockLost(); return false; }
        if (first_ || next_ < now) next_ = now + std::max(lead_, 0.02);   // the start, or after a gap (late writes): a new time base
        aa::Packet p;
        memset(&p, 0, sizeof p);
        p.cbsize = sizeof p;
        p.flags = flags;
        p.startTime = next_;
        p.endTime = next_ + double(m) / rate_;
        p.startFrequency = centerHz_ - rate_ / 2;   // the packet's band: centre - rate/2 .. + rate/2 (Aaronia's IQTransceiver sample)
        p.stepFrequency = rate_;
        p.spanFrequency = rate_;
        p.num = m;
        p.size = 2;
        p.stride = 2;
        p.fp32 = iq;
        // wait while the queue is more than lead_ ahead (the device plays the packets at their times)
        for (int guard = 0; guard < 10000 && now + lead_ < p.startTime; guard++) {
            const double ahead = p.startTime - now - lead_;
            std::this_thread::sleep_for(std::chrono::microseconds((long long)std::clamp(ahead * 1e6, 200.0, 50000.0)));
            if (aa::failed(streamTime(now))) { err = clockLost(); return false; }
        }
        const aa::Result r = sendPacket(p);
        if (aa::failed(r)) { err = "SPECTRAN: the transmitter refused the samples (" + hexResult(r) + ")"; return false; }
        next_ = p.endTime;
        return true;
    }

    std::string type_, serial_;
    bool eco_ = false, trx_ = false;
    Dev dev_;
    std::shared_ptr<TrxRadio> radio_;   // the RX+TX entry: the device it shares with its receiver; else nullptr and dev_ is used
    uint64_t opens_ = 0;                // TrxRadio::opens when it attached
    bool stuck_ = false;   // the last openOnce() failed because the device did not reach its running state
    double rate_ = 0, centerHz_ = 0, lead_ = 0.05, next_ = 0;
    bool first_ = true;
    std::vector<float> buf_;
};

// ------------------------------------------------------------------ the list

void listSpectran(std::vector<DeviceInfo>& out) {
    auto& api = rtsa();
    if (!api.ready) return;
    {   // a device this program has open is not shown as ready: the last list stands while one is in use
        std::lock_guard<std::mutex> g(gKnownMu);
        if (gOpenCount > 0 && !gKnown.empty()) { for (const auto& d : gKnown) out.push_back(d); return; }
    }
    std::vector<DeviceInfo> list;
    {
        std::lock_guard<std::mutex> lk(api.mu);
        // a rescan also brings a newly plugged device's firmware up to date (it can take the 2 s)
        const aa::Result rr = api.RescanDevices(&api.h, 2000);
        if (aa::failed(rr)) { fprintf(stderr, "SPECTRAN: rescan failed (%s)\n", hexResult(rr).c_str()); fflush(stderr); }
        for (const auto& m : kModels) {
            const std::wstring wtype = widen(m.type);
            for (int32_t i = 0; i < 16; i++) {
                aa::DeviceInfo di;
                memset(&di, 0, sizeof di);
                di.cbsize = sizeof di;
                if (api.EnumDevice(&api.h, wtype.c_str(), i, &di) != aa::kOk) break;
                const std::string serial = narrow(di.serialNumber, 120);
                if (serial.empty()) continue;
                // transmit: models with the TX option (the API refuses the transmitter on the others, and says so)
                const bool txApi = api.SendPacket != nullptr && api.GetMasterStreamTime != nullptr;
                // A V6 has one entry that receives or transmits. A V6 ECO has three, as the RTSA-Suite PRO has three profiles for it: its
                // TX port is live for as long as it is open in a transmitting way, so the way is chosen, and RX never switches it on.
                for (const Entry entry : {kEntryAll, kEntryRx, kEntryTx, kEntryTrx}) {
                    if (m.eco ? entry == kEntryAll || (entry != kEntryRx && !txApi) : entry != kEntryAll) continue;
                    const bool rx = entry != kEntryTx, tx = entry != kEntryRx && txApi;
                    DeviceInfo d;
                    d.kind = DeviceInfo::Native;
                    d.board = "spectran";
                    d.serial = serial;
                    d.nativeArgs = std::string(m.type) + "|" + serial + (entry == kEntryTx ? "|tx" : entry == kEntryTrx ? "|trx" : "");
                    d.name = std::string(m.name) + " " + serial + (entry == kEntryRx ? " RX" : entry == kEntryTx ? " TX" : entry == kEntryTrx ? " RX+TX" : "") +
                             (di.ready ? "" : " (not ready)") + " (experimental)";
                    d.minRateHz = 1e3;
                    d.maxRateHz = m.maxRateHz;
                    d.gainMinDb = 0; d.gainMaxDb = kGainMaxDb;
                    d.gainNote = "SPECTRAN: the gain sets the reference level, 0 dB = +10 dBm, each dB more is 1 dB lower (30 dB = -20 dBm)";
                    d.minFreqHz = entry == kEntryTrx ? kEcoTxMinHz - kEcoTrxReachHz : entry == kEntryTx ? kEcoTxMinHz : m.minHz;
                    d.maxFreqHz = m.maxHz;
                    d.settings = spectranSettings(m.eco, entry);
                    d.canReceive = rx;
                    d.canTransmit = tx;
                    d.txFullDuplex = entry == kEntryTrx;   // (the receiver and the transmitter share one open device, in either order)
                    if (tx) {
                        d.txMinRateHz = 1e3; d.txMaxRateHz = m.maxRateHz;
                        d.txGainMinDb = -60; d.txGainMaxDb = 10;
                        d.txGainNote = "SPECTRAN: main/transgain in dB; full scale is nominally 0 dBm at 0 dB (about -4 dBm measured on a V6 ECO), the device sets the nearest level it has";
                    }
                    list.push_back(d);
                }
            }
        }
    }
    static size_t logged = (size_t)-1;
    if (list.size() != logged) {
        logged = list.size();
        fprintf(stderr, "SPECTRAN: the RTSA API lists %zu device(s)\n", list.size());
        fflush(stderr);
    }
    { std::lock_guard<std::mutex> g(gKnownMu); gKnown = list; }
    for (const auto& d : list) out.push_back(d);
}

// ------------------------------------------------------------------ the device's own sweep

constexpr double kZeroLineHz = 30e6;   // (how far up the skirt of the device's line at 0 Hz is looked for)

bool spectranSweeps(const DeviceInfo& d) {
    std::string type, serial;
    Entry entry = kEntryAll;
    if (d.board != "spectran" || !splitArgs(d.nativeArgs, type, serial, &entry)) return false;
    const Model* m = modelOf(type);
    return m && m->eco && entry == kEntryRx && rtsa().ok;   // (the V6 has the mode too: not tried, so it sweeps as every other radio)
}

// Measured on a V6 ECO 150XA-6 (RTSA-Suite PRO 3.0.3): "sweepsa" takes main/startfreq and main/stopfreq from 0 to 8 GHz and main/rbwfreq,
// and delivers packets of `num` spectra of `size` values in dBm, `stepFrequency` apart from `startFrequency` (the step is half the
// resolution bandwidth, which stops growing at 5.27 MHz). The first one comes 3.5 s after the start. main/fsweep is the device's ultra
// fast sweep: about three times the spectra a second over a wide range.
bool runSpectranSweep(const DeviceInfo& d, const TuneSettings& t, const sweep::SweepConfig& c, const std::function<bool(const sweep::Sweep&)>& onSweep,
                      std::string& err, const std::atomic<bool>* cancel) {
    std::string type, serial;
    if (!spectranSweeps(d) || !splitArgs(d.nativeArgs, type, serial)) { err = "SPECTRAN: this radio does not sweep by itself"; return false; }
    if (!(c.stopHz > c.startHz) || !(c.binHz > 0)) { err = "empty range"; return false; }
    auto cancelled = [&] { return cancel && cancel->load(); };
    constexpr double kMaxBins = 1e6;   // (a finer step over the range is widened to this many bins)
    const double rbw = std::max(2 * c.binHz, 2 * (c.stopHz - c.startHz) / kMaxBins);
    const double ref = kRefTopDbm - std::clamp(t.gainDb, 0.0, kGainMaxDb);
    // (ten results a second at most: fewer spectra in one leave noise peaks above the threshold, and more cost the display for nothing)
    const double integrate = std::max(c.dwellSec, 0.1);
    Dev dev;
    struct Closer { Dev& d; ~Closer() { d.close(); } } closer{dev};
    double refTook = ref;
    aa::Packet pk;
    for (int attempt = 0;; attempt++) {
        err.clear();
        dev.close();
        dev.resetFirst = attempt > 0;
        if (!dev.openAs(type, "sweepsa", serial, err)) return false;
        aa::Result r;
        if (aa::failed(r = dev.setNum(L"main/startfreq", c.startHz)) || aa::failed(r = dev.setNum(L"main/stopfreq", c.stopHz))) {
            err = "SPECTRAN: the range " + mhz(c.startHz) + " to " + mhz(c.stopHz) + " was refused (" + hexResult(r) + ")";
            return false;
        }
        if (aa::failed(r = dev.setNum(L"main/rbwfreq", rbw))) { err = "SPECTRAN: a resolution bandwidth of " + mhz(rbw) + " was refused (" + hexResult(r) + ")"; return false; }
        dev.setStr(L"main/fsweep", radioOption(t, "sweepfast", "fast") == "normal" ? L"false" : L"true");
        for (const char* key : {"usbcomp", "sclk"}) {
            const std::string v = radioOption(t, key, "keep");
            if (v != "keep") dev.setStr(std::string(key) == "usbcomp" ? L"device/usbcompression" : L"device/sclksource", widen(v));
        }
        const std::string pre = radioOption(t, "preamp", "keep");
        if (pre != "keep") dev.setStr(L"calibration/preamp", widen(pre));
        refTook = ref;
        dev.setNum(L"main/reflevel", ref, &refTook);
        if (!dev.connectStart(err)) return false;
        fprintf(stderr, "SPECTRAN: opened %s %s (sweep mode, %s to %s, resolution %s)\n", type.c_str(), serial.c_str(), mhz(c.startHz).c_str(), mhz(c.stopHz).c_str(), mhz(rbw).c_str());
        fflush(stderr);
        // the first spectrum (3.5 s after the start, measured); a start that delivers nothing is cured by a reset, as for the samples
        const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(8);
        aa::Result g = aa::kEmpty;
        while (!cancelled() && std::chrono::steady_clock::now() < end) {
            memset(&pk, 0, sizeof pk);
            pk.cbsize = sizeof pk;
            g = rtsa().GetPacket(&dev.d, 0, 0, &pk);
            if (g != aa::kEmpty && g != aa::kRetry) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        if (cancelled()) { err = "cancelled"; return false; }
        if (g == aa::kOk) break;
        if (attempt >= 1 || !rtsa().ResetDevices) { err = "SPECTRAN: the device sent no spectra within 8 s of its start"; return false; }
        fprintf(stderr, "SPECTRAN: no spectra within 8 s of the start: the device is reset and opened again\n");
        fflush(stderr);
    }
    // (pk holds the first packet, not consumed yet)
    std::vector<double> acc;
    int count = 0, done = 0;
    double accStart = 0, accStep = 0;
    auto tAcc = std::chrono::steady_clock::now(), tNext = tAcc;
    for (;;) {
        if (cancelled()) { err = "cancelled"; return false; }
        const bool wanted = std::chrono::steady_clock::now() >= tNext;   // (SweepConfig::minIntervalSec: the spectra in between are dropped)
        if (wanted && pk.fp32 && pk.size > 0 && pk.stepFrequency > 0) {
            if ((int64_t)acc.size() != pk.size || pk.startFrequency != accStart || pk.stepFrequency != accStep) {
                acc.assign((size_t)pk.size, 0.0);
                count = 0;
                accStart = pk.startFrequency; accStep = pk.stepFrequency;
                tAcc = std::chrono::steady_clock::now();
            }
            const float* fp = pk.fp32;
            for (int64_t n = 0; n < pk.num; n++, fp += pk.stride) {
                for (int64_t k = 0; k < pk.size; k++) acc[(size_t)k] += std::exp(0.23025851f * fp[k]);   // dBm to mW (six million a second)
                count++;
            }
        }
        rtsa().ConsumePackets(&dev.d, 0, 1);
        const auto now = std::chrono::steady_clock::now();
        const double took = std::chrono::duration<double>(now - tAcc).count();
        if (count > 0 && took >= integrate) {
            sweep::Sweep s;
            s.startHz = accStart; s.binHz = accStep;
            s.timeSec = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
            s.elapsedSec = took / count;
            s.averages = count;
            const size_t bins = acc.size();
            // (the noise floor is taken over stretches of about 20 MHz, as over the hops of a radio that is retuned)
            const size_t U = std::min(bins, std::max<size_t>(64, (size_t)std::llround(20e6 / accStep)));
            s.binsPerHop = (int)U; s.fftSize = (int)U; s.hops = (int)((bins + U - 1) / U);
            s.db.resize(bins);
            s.floorDb.resize(bins);
            for (size_t k = 0; k < bins; k++) s.db[k] = (float)(10.0 * std::log10(std::max(acc[k] / count, 1e-30)) - refTook);
            std::vector<float> floors;
            for (size_t g0 = 0; g0 < bins; g0 += U) {
                const size_t n = std::min(U, bins - g0);
                const float fl = sweep::noiseFloorDb(s.db.data() + g0, n, c.floorPercentile, count);
                floors.push_back(fl);
                for (size_t k = 0; k < n; k++) s.floorDb[g0 + k] = fl;
            }
            std::nth_element(floors.begin(), floors.begin() + floors.size() / 2, floors.end());
            s.floorOverallDb = floors[floors.size() / 2];
            // The device has a line of its own at 0 Hz whose skirt falls for up to 20 MHz (measured; the coarser the resolution, the
            // wider). A sweep that starts down there gets the skirt as its floor, so that it is not listed as signals of megahertz
            // while what stands on it still is: the lowest value so far follows a slope that only falls.
            if (accStart < kZeroLineHz) {
                float low = s.db[0];
                for (size_t k = 0; k < bins && accStart + k * accStep < kZeroLineHz; k++) {
                    low = std::min(low, s.db[k]);
                    if (low <= s.floorDb[k]) break;
                    s.floorDb[k] = low;
                }
            }
            s.signals = sweep::findSignals(s, c.thresholdDb);
            std::fill(acc.begin(), acc.end(), 0.0);
            count = 0;
            tAcc = now;
            if (c.minIntervalSec > 0) tNext = now + std::chrono::microseconds((long long)(c.minIntervalSec * 1e6));
            if (!onSweep(s)) return true;
            if (c.maxSweeps > 0 && ++done >= c.maxSweeps) return true;
            if (c.minIntervalSec > 0) tAcc = tNext;
        }
        // the next packet
        const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        for (;;) {
            memset(&pk, 0, sizeof pk);
            pk.cbsize = sizeof pk;
            const aa::Result g = rtsa().GetPacket(&dev.d, 0, 0, &pk);
            if (g == aa::kOk) break;
            if (g != aa::kEmpty && g != aa::kRetry) { err = "SPECTRAN: the sweep ended (" + hexResult(g) + "): unplugged?"; return false; }
            if (cancelled()) { err = "cancelled"; return false; }
            if (std::chrono::steady_clock::now() > end) { err = "SPECTRAN: the device stopped sending spectra"; return false; }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
}

std::unique_ptr<IqSource> makeSpectran(const DeviceInfo& d) {
    std::string type, serial;
    Entry entry = kEntryAll;
    if (!splitArgs(d.nativeArgs, type, serial, &entry) || entry == kEntryTx) return nullptr;
    return std::make_unique<SpectranSource>(type, serial, entry == kEntryTrx);
}

std::unique_ptr<TxSink> makeSpectranTx(const DeviceInfo& d) {
    std::string type, serial;
    Entry entry = kEntryAll;
    if (!splitArgs(d.nativeArgs, type, serial, &entry) || entry == kEntryRx) return nullptr;
    return std::make_unique<SpectranTx>(type, serial, entry == kEntryTrx);
}

} // namespace native
} // namespace dect2
