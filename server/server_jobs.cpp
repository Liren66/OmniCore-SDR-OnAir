// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Scheduled jobs on the headless server (server_jobs.h).
#include "server_jobs.h"
#include "dect2/common/thread_name.h"
#include "dect2/common/u8file.h"
#include "server_host.h"
#include "dect2/common/incognito.h"
#include <chrono>
#include <cstdint>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>

namespace onair_server {
namespace sd = dect2::sched;
namespace fs = std::filesystem;
using dect2::JsonVal;

namespace {
int64_t civilSecs(const std::tm& t) { return sd::daysFromCivil(t.tm_year + 1900, t.tm_mon + 1, t.tm_mday) * 86400 + t.tm_hour * 3600 + t.tm_min * 60 + t.tm_sec; }
int localOffset(int64_t t) {   // the server's zone, with its daylight saving, at the instant t (daily and weekly jobs follow its wall clock)
    const std::time_t tt = (std::time_t)t;
    std::tm l{}, g{};
#ifdef _WIN32
    localtime_s(&l, &tt); gmtime_s(&g, &tt);
#else
    localtime_r(&tt, &l); gmtime_r(&tt, &g);
#endif
    return (int)(civilSecs(l) - civilSecs(g));
}
std::string readAll(const std::string& p) { std::ifstream f(fs::path(p), std::ios::binary); return std::string(std::istreambuf_iterator<char>(f), {}); }
void writeAll(const std::string& p, const std::string& t) {
    const std::string tmp = p + ".tmp";
    { dect2::SaveStream f(fs::path(tmp), std::ios::binary); f << t; }
    std::error_code ec;
    dect2::saveRename(fs::path(tmp), fs::path(p), ec);
}
std::string esc(const std::string& s) {
    std::string o;
    for (unsigned char c : s) {
        if (c == '"' || c == '\\') { o += '\\'; o += (char)c; }
        else if (c < 0x20) { char b[8]; snprintf(b, sizeof b, "\\u%04x", c); o += b; }
        else o += (char)c;
    }
    return o;
}
void le32(std::FILE* f, uint32_t v) { const unsigned char b[4] = {(unsigned char)v, (unsigned char)(v >> 8), (unsigned char)(v >> 16), (unsigned char)(v >> 24)}; std::fwrite(b, 1, 4, f); }
void le16(std::FILE* f, uint16_t v) { const unsigned char b[2] = {(unsigned char)v, (unsigned char)(v >> 8)}; std::fwrite(b, 1, 2, f); }
void wavHeader(std::FILE* f, int rate, uint32_t dataBytes) {   // 16-bit mono PCM
    std::fwrite("RIFF", 1, 4, f); le32(f, 36 + dataBytes); std::fwrite("WAVEfmt ", 1, 8, f);
    le32(f, 16); le16(f, 1); le16(f, 1); le32(f, (uint32_t)rate); le32(f, (uint32_t)rate * 2); le16(f, 2); le16(f, 16);
    std::fwrite("data", 1, 4, f); le32(f, dataBytes);
}
constexpr int kWavRate = 16000;
}  // namespace

ServerJobs::ServerJobs(ServerHost& h) : h_(h), sc_([](int64_t t) { return localOffset(t); }) {}
ServerJobs::~ServerJobs() { audioQuit_ = true; if (audioTh_.joinable()) audioTh_.join(); }

void ServerJobs::save() {
    if (dir_.empty()) return;
    sc_.settings.lastSeen = lastTick_;
    writeAll(jobsPath(), sd::toJson(sc_.jobs, sc_.settings));
    writeAll(histPath(), sd::historyToJson(sc_.history));
    histSeen_ = sc_.history.size();
    lastSave_ = lastTick_;
}

void ServerJobs::tick(const std::string& dir, int64_t now) {
    std::lock_guard<std::mutex> lk(mu_);
    if (!loaded_) {
        loaded_ = true;
        dir_ = dir.empty() ? std::string(".") : dir;
        std::string err;
        const std::string jt = readAll(jobsPath());
        if (!jt.empty() && !sd::fromJson(jt, sc_.jobs, sc_.settings, err)) fprintf(stderr, "onair-server: %s: %s\n", jobsPath().c_str(), err.c_str());
        const std::string ht = readAll(histPath());
        if (!ht.empty()) sd::historyFromJson(ht, sc_.history, err);
        histSeen_ = sc_.history.size();
    }
    lastTick_ = now;
    sc_.tick(now, *this);
    if (sc_.active()) writeResults();
    if (sc_.history.size() != histSeen_ || now - lastSave_ >= 60) save();   // lastSeen too: runs missed while the server was off
}

void ServerJobs::shutdown() {
    std::lock_guard<std::mutex> lk(mu_);
    if (!loaded_) return;
    if (sc_.active()) sc_.stopActive(lastTick_ ? lastTick_ : (int64_t)std::time(nullptr), *this);
    save();
}

// ---------------------------------------------------------------- the radio
sd::RadioState ServerJobs::snapshot() {
    sd::RadioState s;
    h_.radioState(s.freqHz, s.gainDb, s.running);
    s.mode = h_.modeId();
    return s;
}

bool ServerJobs::apply(const sd::Action& a, std::string& err) {
    if (!a.mode.empty()) {
        const ModeEntry* m = h_.findMode(a.mode);
        if (!m) { err = "this server has no mode " + a.mode; return false; }
        if (m->id != h_.modeId() && !h_.setMode(m->family, m->sub, err)) return false;
    }
    if (a.freqHz > 0 && !h_.setFrequencyHz(a.freqHz, err)) return false;
    if (a.gainDb >= 0 && !h_.setGainDb(a.gainDb, err)) return false;
    double f = 0, g = 0;
    bool running = false;
    h_.radioState(f, g, running);
    if (!running && !h_.start(-1, err)) return false;
    return true;
}

bool ServerJobs::startRecording(const sd::RecordSpec& r, std::string& err) {
    // always the server's recordings folder (rec_dir): a client with the token picks the file name, not where on the server it is written
    const fs::path dir(h_.recordDir());
    std::error_code ec;
    fs::create_directories(dir, ec);
    const fs::path bp = dir / r.baseName;
    fs::create_directories(bp.parent_path(), ec);   // "/" in the name pattern makes sub-folders (the name has no "..")
    const std::string base = bp.string();
    iqPath_.clear(); logPath_.clear(); resPath_.clear(); wavPath_.clear();
    audioError_.clear();
    if (r.iq) {
        if (!h_.recordStart("iq", err)) return false;
        iqPath_ = h_.recordPath();
    }
    if (r.audio) {
        wavPath_ = base + ".wav";
        const int listener = h_.audioOpen(kWavRate);
        std::FILE* file = listener < 0 ? nullptr : dect2::u8fopen(wavPath_, "wb");
        if (file) wavHeader(file, kWavRate, 0);
        if (!file || std::fflush(file) != 0 || std::ferror(file)) {
            if (file) std::fclose(file);
            if (listener >= 0) h_.audioClose(listener);
            if (!iqPath_.empty()) { std::string why; h_.recordStop(why); iqPath_.clear(); }
            err = listener < 0 ? "no audio listener available" : "cannot write " + wavPath_;
            wavPath_.clear();
            return false;
        }
        audioQuit_ = false;
        audioTh_ = dect2::namedThread("onair-job-audio", &ServerJobs::audioLoop, this, file, listener);
    }
    if (r.log) {
        size_t total = 0;
        h_.engine().logSnapshot(total);
        logStart_ = total;
        logPath_ = base + ".log";
        resPath_ = base + ".results.jsonl";
        panelSeq_ = 0;
        dect2::SaveStream f(fs::path(resPath_), std::ios::binary);   // created now: the run's results, one JSON line each time they change
    }
    return true;
}

void ServerJobs::audioLoop(std::FILE* file, int listener) {
    uint32_t bytes = 0;
    while (!audioQuit_) {
        std::string pcm;
        if (!h_.audioRead(listener, pcm)) { audioError_ = "audio listener stopped"; break; }
        if (pcm.size() > 0xFFFFFF00u - bytes) { audioError_ = "WAV size limit reached"; break; }
        const size_t written = std::fwrite(pcm.data(), 1, pcm.size(), file);
        bytes += static_cast<uint32_t>(written);
        if (written != pcm.size()) { audioError_ = "audio recording write failed"; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    h_.audioClose(listener);
    if (std::fseek(file, 0, SEEK_SET) == 0) wavHeader(file, kWavRate, bytes);
    else audioError_ = "cannot finalize audio recording";
    const bool failed = std::ferror(file) != 0;
    if (std::fclose(file) != 0 || failed) audioError_ = "cannot finalize audio recording";
    if (bytes == 0 && audioError_.empty()) audioError_ = "no audio samples were recorded";
}

void ServerJobs::writeResults() {
    if (resPath_.empty()) return;
    uint64_t sq = panelSeq_;
    const std::string j = h_.remotePanelJson(sq);
    if (j.empty() || sq == panelSeq_) return;
    panelSeq_ = sq;
    std::ofstream f(fs::path(resPath_), std::ios::binary | std::ios::app);
    f << "{\"t\":" << lastTick_ << ",\"panel\":" << j << "}\n";
}

std::vector<sd::FileResult> ServerJobs::stopRecording() {
    std::vector<sd::FileResult> out;
    if (!iqPath_.empty()) { std::string err; h_.recordStop(err); out.push_back({iqPath_, "iq", 0}); }
    if (!wavPath_.empty()) {
        audioQuit_ = true;
        if (audioTh_.joinable()) audioTh_.join();
        if (audioError_.empty()) out.push_back({wavPath_, "audio", 0});
        else audioError_ += ": " + wavPath_;
    }
    if (!logPath_.empty()) {
        writeResults();
        size_t total = 0;
        const std::vector<std::string> lines = h_.engine().logSnapshot(total);
        {
            dect2::SaveStream f(fs::path(logPath_), std::ios::binary);
            const size_t n = total > logStart_ ? std::min(total - logStart_, lines.size()) : 0;
            for (size_t i = lines.size() - n; i < lines.size(); i++) f << lines[i] << "\n";
        }
        out.push_back({logPath_, "log", 0});
        out.push_back({resPath_, "results", 0});
    }
    for (auto& f : out) { std::error_code ec; const auto s = fs::file_size(fs::path(f.path), ec); if (!ec) f.bytes = (uint64_t)s; }
    iqPath_.clear(); logPath_.clear(); resPath_.clear(); wavPath_.clear();
    return out;
}

void ServerJobs::restore(const sd::RadioState& b) {
    std::string err;
    if (!b.mode.empty() && b.mode != h_.modeId()) if (const ModeEntry* m = h_.findMode(b.mode)) h_.setMode(m->family, m->sub, err);
    if (b.freqHz > 0) h_.setFrequencyHz(b.freqHz, err);
    if (b.gainDb >= 0) h_.setGainDb(b.gainDb, err);
    if (!b.running) h_.stop(err);
}

int64_t ServerJobs::freeBytes(const std::string& dir) {
    std::error_code ec;
    (void)dir;   // the job's own folder is not used on the server (startRecording)
    fs::create_directories(fs::path(h_.recordDir()), ec);   // the folder is made on the first recording: measure it, not a missing path
    const fs::space_info si = fs::space(fs::path(h_.recordDir()), ec);
    return ec ? INT64_MAX : (int64_t)si.available;   // unknown: do not refuse, as in the app
}

double ServerJobs::iqBytesPerSec() { return h_.engine().radioRate() * 8; }   // cf32
void ServerJobs::warn(const std::string& m) { fprintf(stderr, "onair-server: jobs: %s\n", m.c_str()); }

// ---------------------------------------------------------------- the API
std::string ServerJobs::json(int64_t now) {
    std::lock_guard<std::mutex> lk(mu_);
    // one object that sd::fromJson (settings, jobs) and sd::historyFromJson (history) both read whole, plus the live state
    std::string jobs = sd::toJson(sc_.jobs, sc_.settings), hist = sd::historyToJson(sc_.history);
    while (!jobs.empty() && jobs.back() != '}') jobs.pop_back();
    jobs.pop_back();
    const size_t hb = hist.find('{');
    std::string o = jobs + "," + (hb == std::string::npos ? std::string("\"history\":[]}") : hist.substr(hb + 1));
    while (!o.empty() && o.back() != '}') o.pop_back();
    o.pop_back();
    o += ",\"now\":" + std::to_string(now);
    o += ",\"active\":\"" + esc(sc_.active() ? sc_.activeJobId() : std::string()) + "\",\"activeEnd\":" + std::to_string(sc_.active() ? sc_.activeEnd() : 0);
    o += ",\"queued\":" + std::to_string(sc_.queued()) + ",\"warning\":\"" + esc(sc_.lastWarning()) + "\",\"upcoming\":[";
    bool first = true;
    for (const sd::PlannedRun& r : sc_.upcoming(now, 24 * 3600, *this)) {
        if (!first) o += ',';
        first = false;
        o += "{\"id\":\"" + esc(r.jobId) + "\",\"start\":" + std::to_string(r.start) + ",\"end\":" + std::to_string(r.end) + ",\"state\":" + std::to_string((int)r.state) + "}";
    }
    return o + "]}";
}

int ServerJobs::handle(const std::string& method, const std::string& path, const std::map<std::string, JsonVal>& body, std::string& json) {
    static const std::string kPre = "/api/v1/x/jobs/";
    if (path.compare(0, kPre.size(), kPre) != 0) return 0;
    if (method != "POST") { json = "use POST"; return 405; }
    const std::string what = path.substr(kPre.size());
    auto str = [&](const char* k) { auto it = body.find(k); return it != body.end() && it->second.kind == JsonVal::Str ? it->second.str : std::string(); };
    const int64_t now = (int64_t)std::time(nullptr);
    std::lock_guard<std::mutex> lk(mu_);
    if (!loaded_) { json = "the server is starting: try again in a second"; return 503; }
    auto find = [&](const std::string& id) -> sd::Job* { for (sd::Job& j : sc_.jobs) if (j.id == id) return &j; return nullptr; };
    if (what == "save") {   // {"job": one job in the scheduler's own JSON, as sd::toJson writes it}: added, or replaces the job with its id
        std::vector<sd::Job> in;
        sd::Settings ignored;
        std::string err;
        if (!sd::fromJson(str("job"), in, ignored, err) || in.size() != 1) { json = "job: " + (err.empty() ? std::string("give one job") : err); return 400; }
        sd::Job& j = in[0];
        if (j.id.empty() || j.name.empty()) { json = "the job needs an id and a name"; return 400; }
        if (j.when.kind == sd::Schedule::Pass) { json = "satellite pass jobs run in the desktop app: the server has no pass predictions"; return 400; }
        if (j.durationSec <= 0) { json = "set how long the job runs"; return 400; }
        if (sd::Job* x = find(j.id)) *x = j; else sc_.jobs.push_back(j);
    } else if (what == "delete") {
        const std::string id = str("id");
        size_t before = sc_.jobs.size();
        for (size_t i = 0; i < sc_.jobs.size(); i++) if (sc_.jobs[i].id == id) { sc_.jobs.erase(sc_.jobs.begin() + (long)i); break; }
        if (sc_.jobs.size() == before) { json = "no such job"; return 404; }
    } else if (what == "enable") {
        sd::Job* j = find(str("id"));
        auto on = body.find("on");
        if (!j) { json = "no such job"; return 404; }
        if (on == body.end() || on->second.kind != JsonVal::Bool) { json = "give on: true or false"; return 400; }
        j->enabled = on->second.b;
    } else if (what == "run") {
        if (!find(str("id"))) { json = "no such job"; return 404; }
        if (!sc_.runNow(str("id"), now, *this)) {
            // a failed start leaves a record of this job, now, with its reason; otherwise a job of the same or higher priority holds the radio
            const bool failed = !sc_.history.empty() && sc_.history.back().jobId == str("id") && sc_.history.back().start == now && !sc_.history.back().error.empty();
            json = failed ? sc_.history.back().error : "another job with the same or higher priority is running";
            return 409;
        }
    } else if (what == "stop") {
        if (sc_.active()) sc_.stopActive(now, *this);
    } else if (what == "clear") {
        sc_.history.clear();
    } else if (what == "result") {   // the last results of a run: a file named in the history (no other file is read)
        const std::string f = str("file");
        bool known = false;
        for (const sd::RunRecord& r : sc_.history) for (const sd::FileResult& x : r.files) if (x.kind == "results" && x.path == f) known = true;
        if (!known && !(f == resPath_ && !f.empty())) { json = "no such results file"; return 404; }
        std::ifstream in(fs::path(f), std::ios::binary);
        std::string line, last;
        while (std::getline(in, line)) if (!line.empty()) last.swap(line);
        if (last.empty()) { json = "nothing was decoded in that run"; return 404; }
        json = last;   // {"t":utc,"panel":{...}}
        return 200;
    } else {
        json = "no such endpoint";
        return 404;
    }
    sc_.reschedule();
    save();
    json = "{\"ok\":true}";
    return 200;
}

}  // namespace onair_server
