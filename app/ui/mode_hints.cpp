// Small facts about the mode on screen: its name, the antenna it needs, whether its satellite is above the horizon; and the VOR station list.
#include "dect2/common/exit_stop.h"
#include "../app.h"
#include "ease_logic.h"
#include "dect2/engine/mode_tuning.h"
#include "typography.h"
#include "imgui.h"
#include "dect2/vor/navaid_list.h"
#include "platform/platform.h"
#include <atomic>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <thread>
#include <string>
#include <vector>
#include "dect2/common/thread_name.h"

namespace {

// The VOR station list (OurAirports navaids.csv, public domain; fetched once with a notice, cached). Community data, not for navigation.
struct NavS {
    bool tried = false;
    std::atomic<int> job{0};   // 0 idle, 1 working, 2 done
    dect2::StaticThread th;
    std::vector<dect2::Navaid> db;
    std::string err;
};
NavS& nav() { static NavS n; return n; }
const dect2::exitstop::AtExit gStop([] { if (nav().th.joinable()) nav().th.join(); });
std::string navPath() { return plat::dataDir() + "/navaids.csv"; }
std::string readNavFile() { std::ifstream f(navPath(), std::ios::binary); std::stringstream ss; ss << f.rdbuf(); return ss.str(); }

void navLoadFile() {
    NavS& N = nav();
    N.db.clear();
    const std::string text = readNavFile();
    if (!text.empty()) dect2::navaidParseCsv(text, N.db, N.err);
    if (!N.db.empty()) vorUseNavaidFile(navPath());
}

}  // namespace

const char* curModeName(const App& a) {
    for (const ModeDef& m : allModes()) if (m.family == a.family && (!m.subId || !a.sub || subIndexOf(m.subId) == a.sub)) return m.name;
    return nullptr;
}

// VOR: the first time the mode is on screen the public list is fetched once, then the cached file is used
void navaidFetchTick(App& a) {
    if (a.family != 30) return;
    const char* mode = curModeName(a);
    if (!mode || std::strcmp(mode, "VOR")) return;
    NavS& N = nav();
    if (N.job.load() == 2) { if (N.th.joinable()) N.th.join(); N.job = 0; navLoadFile(); }
    if (N.tried) return;
    N.tried = true;
    plat::Prefs& p = plat::prefs();
    if (std::ifstream(navPath()).good()) navLoadFile();
    else if (!p.getB("navaidAutoFetched", false)) {
        p.setB("navaidAutoFetched", true); p.flush();
        N.job = 1;
        const std::string path = navPath();
        N.th = std::thread([&N, path] { plat::fetchUrl("https://davidmegginson.github.io/ourairports-data/navaids.csv", path, "OnAir"); N.job = 2; });
    }
}

std::string modeAntennaHint(const App& a) {
    const char* name = curModeName(a);
    const ease::AntennaNeed n = ease::antennaNeed(name, a.freqMhz);
    if (n.text.empty()) return {};
    const char* warn = ease::antennaWarn(a.setupAntenna, a.freqMhz);
    return std::string(tr("Antenna")) + ": " + tr(n.text.c_str()) + "." + (warn[0] ? " " : "") + tr(warn);
}

// E11: the browser's antenna row (its wording, not a judgement)
std::string modeAntennaNote(const ModeDef& m) {
    const ModeTuning* mt = nullptr;
    if (m.family >= 6) mt = dect2::modeTuning(m.family + 2);
    const double mhz = m.bandMinMhz > 0 ? m.bandMinMhz : mt ? mt->defMhz : 0;
    const ease::AntennaNeed n = ease::antennaNeed(m.name, mhz);
    return n.text.empty() ? std::string() : std::string("Antenna: ") + n.text;
}

// E4: a note in the mode browser. Empty when the mode is not geostationary, no position is set, or a satellite is above the horizon.
std::string modeGeoNote(const ModeDef& m) {
    const std::vector<ease::GeoSat> sats = ease::geoSatsOf(m.family);
    if (sats.empty() || !receiverLocationSet()) return {};
    double lat, lon;
    receiverLocation(lat, lon);
    for (const ease::GeoSat& s : sats) if (ease::geoView(lat, lon, s).above) return {};
    return N_("Below your horizon from your location");
}
