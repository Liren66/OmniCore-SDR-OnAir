// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The broadcast station behind the transmitter (tx/tx_station.h): songs written here as WAV files with tags play in order as the sound (their
// tones are measured), skips, repeat and shuffle, moving and removing the song playing, the music folder's guard, now playing from outside,
// the events and their wait, the radio text with its RadioText+ tags, those tags over the air through the FM transmitter and receiver, and the
// transmitter's sound input playing the song list.
#include "dect2/tx/tx_station.h"
#include "dect2/audio/audioin.h"
#include "dect2/fm/fm_gen.h"
#include "dect2/fm/fm_rx.h"
#include "dect2/fm/rds_live.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <thread>

using namespace dect2;
namespace fs = std::filesystem;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static const double kPi = 3.14159265358979323846;

// a 16-bit stereo WAV of a tone, with title and artist in a LIST INFO chunk when given
static void writeWav(const fs::path& p, double hz, double secs, const std::string& title, const std::string& artist) {
    const int rate = 48000, n = (int)(secs * rate);
    std::string info;
    auto sub = [&](const char* id, const std::string& v) {
        if (v.empty()) return;
        std::string t = v; t.push_back('\0'); if (t.size() & 1) t.push_back('\0');
        const uint32_t len = (uint32_t)v.size() + 1;
        info.append(id, 4); info.append((const char*)&len, 4); info += t;
    };
    sub("INAM", title); sub("IART", artist);
    std::ofstream f(p, std::ios::binary);
    auto u32 = [&](uint32_t v) { f.write((const char*)&v, 4); };
    auto u16 = [&](uint16_t v) { f.write((const char*)&v, 2); };
    const uint32_t data = (uint32_t)n * 4, list = info.empty() ? 0 : (uint32_t)info.size() + 4;
    f.write("RIFF", 4); u32(4 + 24 + 8 + data + (list ? 8 + list : 0)); f.write("WAVE", 4);
    f.write("fmt ", 4); u32(16); u16(1); u16(2); u32(rate); u32(rate * 4); u16(4); u16(16);
    if (list) { f.write("LIST", 4); u32(list); f.write("INFO", 4); f.write(info.data(), (std::streamsize)info.size()); }
    f.write("data", 4); u32(data);
    for (int i = 0; i < n; i++) { const int16_t v = (int16_t)std::lround(12000 * std::sin(2 * kPi * hz * i / rate)); u16((uint16_t)v); u16((uint16_t)v); }
}

// the frequency of the left channel over frames [a, b): zero crossings
static double toneHz(const std::vector<float>& st, size_t a, size_t b) {
    int z = 0;
    for (size_t i = a + 1; i < b; i++) if ((st[2 * (i - 1)] < 0) != (st[2 * i] < 0)) z++;
    return z / 2.0 / ((double)(b - a) / 48000);
}
static double rms(const std::vector<float>& st, size_t a, size_t b) {
    double e = 0;
    for (size_t i = a; i < b; i++) e += st[2 * i] * st[2 * i];
    return std::sqrt(e / (double)std::max<size_t>(1, b - a));
}
static std::vector<float> play(TxStation& s, double secs) {
    std::vector<float> v((size_t)(secs * 48000) * 2);
    for (size_t at = 0; at < v.size() / 2; at += 960) s.read(&v[at * 2], (int)std::min<size_t>(960, v.size() / 2 - at));
    return v;
}
static int countType(const std::vector<std::string>& ev, const char* type) {
    int n = 0;
    for (const auto& e : ev) if (e.find(std::string("\"type\":\"") + type + "\"") != std::string::npos) n++;
    return n;
}

int main() {
    const fs::path dir = fs::temp_directory_path() / ("onair_station_" + std::to_string((long long)std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(dir);
    writeWav(dir / "a.wav", 440, 0.5, "Title A", "Artist A");
    writeWav(dir / "b.wav", 880, 0.5, "Title B", "Artist B");
    writeWav(dir / "Third song.wav", 1320, 0.3, "", "");
    { std::ofstream(dir / "notes.txt") << "not a song"; }

    {   // the folder, its guard, the tags
        TxStation s;
        s.setFolder(dir.string());
        const auto f = s.folderSongs();
        CHECK(f.size() == 3 && f[0] == "Third song.wav" && f[1] == "a.wav" && f[2] == "b.wav", "the folder lists the three songs, sorted, not the text file (%zu)", f.size());
        std::string err;
        CHECK(!s.addFromFolder("../a.wav", 0, err), "a path up from the folder is refused");
        CHECK(!s.addFromFolder((dir / "a.wav").string(), 0, err), "a full path is refused");
        CHECK(!s.addFromFolder("notes.txt", 0, err), "a file that is no song is refused");
        CHECK(!s.addFromFolder("missing.wav", 0, err), "a missing file is refused");
        CHECK(s.songs().empty(), "nothing was added by the refused ones");
        CHECK(s.addFromFolder("a.wav", 0, err) && s.addFromFolder("b.wav", 0, err) && s.addFromFolder("Third song.wav", 0, err), "three added: %s", err.c_str());
        const auto l = s.songs();
        CHECK(l.size() == 3 && l[0].title == "Title A" && l[0].artist == "Artist A" && l[1].title == "Title B", "the tags are read: '%s' '%s'", l.empty() ? "" : l[0].title.c_str(), l.empty() ? "" : l[0].artist.c_str());
        CHECK(l.size() == 3 && l[2].title == "Third song" && l[2].artist.empty(), "no tags: the file name is the title");
        CHECK(l.size() == 3 && std::fabs(l[0].seconds - 0.5) < 0.02, "the length is read: %.3f s", l.empty() ? 0.0 : l[0].seconds);
        CHECK(!s.addFromFolder("a.wav", 9, err), "a place past the end is refused");
    }
    {   // play in order: the tones change at the song boundaries, now playing and the events follow, repeat once ends in silence
        TxStation s;
        s.setFolder(dir.string());
        CHECK(s.addAllFromFolder(0) == 3, "the whole folder added");
        std::string err;
        s.move(1, 3, err);   // Third song to the end: a, b, Third song
        CHECK(s.songs()[0].title == "Title A" && s.songs()[2].title == "Third song", "moved to the end");
        s.setRepeat(TxRepeat::Once);
        uint64_t cur = 0;
        s.eventsSince(cur, 0);
        std::vector<float> st = play(s, 0.25);
        CHECK(std::fabs(toneHz(st, 2400, 12000) - 440) < 5, "the first song plays first: %.1f Hz", toneHz(st, 2400, 12000));
        TxNowPlaying n = s.nowPlaying();
        CHECK(n.title == "Title A" && n.artist == "Artist A" && n.song == 1, "now playing the first: '%s' %d", n.title.c_str(), n.song);
        CHECK(n.next.size() == 2 && n.next[0] == "Artist B - Title B" && n.next[1] == "Third song", "coming up: the other two in order (%zu)", n.next.size());
        CHECK(std::fabs(n.elapsed - 0.25) < 0.03, "elapsed follows the sound read: %.3f", n.elapsed);
        const auto more = play(s, 1.5);   // to 1.75 s: the three songs end at 1.3 s
        st.insert(st.end(), more.begin(), more.end());
        CHECK(std::fabs(toneHz(st, 26400, 45600) - 880) < 5, "then the second: %.1f Hz", toneHz(st, 26400, 45600));
        CHECK(std::fabs(toneHz(st, 50400, 60000) - 1320) < 8, "then the third: %.1f Hz", toneHz(st, 50400, 60000));
        CHECK(st.size() / 2 == 84000 && rms(st, 64000, 84000) == 0, "after the last song of a list played once: silence (%.4f)", rms(st, 64000, st.size() / 2));
        CHECK(s.nowPlaying().title.empty(), "after the end nothing is playing");
        const auto ev = s.eventsSince(cur, 0);
        CHECK(countType(ev, "song") == 3 && countType(ev, "ended") == 1, "events: three songs and the end (%d, %d)", countType(ev, "song"), countType(ev, "ended"));
        // a skip after the end plays again
        CHECK(s.play(2, err), "play song 2");
        st = play(s, 0.2);
        CHECK(std::fabs(toneHz(st, 2400, 9600) - 880) < 5 && s.nowPlaying().song == 2, "play: song 2 plays (%.1f Hz)", toneHz(st, 2400, 9600));
        CHECK(s.next(err) && s.current() == 3, "next: song 3 comes");
        CHECK(!s.next(err), "next on the last song of a list played once says so");
        st = play(s, 0.1);
        CHECK(std::fabs(toneHz(st, 960, 4800) - 1320) < 10, "next took effect at once (%.1f Hz)", toneHz(st, 960, 4800));
        CHECK(s.previous(err) && s.current() == 2, "previous: song 2");
    }
    {   // repeat one, removing and moving the song playing
        TxStation s;
        s.setFolder(dir.string());
        std::string err;
        s.addFromFolder("a.wav", 0, err); s.addFromFolder("b.wav", 0, err);
        s.setRepeat(TxRepeat::One);
        std::vector<float> st = play(s, 1.2);
        CHECK(std::fabs(toneHz(st, 26400, 45600) - 440) < 5, "repeat one: the first song again (%.1f Hz)", toneHz(st, 26400, 45600));
        CHECK(s.nowPlaying().next.empty(), "repeat one: nothing else comes up");
        CHECK(s.move(1, 2, err) && s.current() == 2, "moving the song playing keeps it playing, under its new number (%d)", s.current());
        CHECK(s.remove(2, err), "the song playing removed");
        st = play(s, 0.2);
        CHECK(std::fabs(toneHz(st, 2400, 9600) - 880) < 5 && s.songs().size() == 1, "the one that took its place plays (%.1f Hz)", toneHz(st, 2400, 9600));
        CHECK(!s.remove(5, err) && !s.move(1, 3, err) && !s.play(0, err), "numbers outside the list are refused");
        s.clear();
        st = play(s, 0.1);
        CHECK(rms(st, 0, st.size() / 2) == 0 && s.nowPlaying().title.empty(), "an empty list is silence");
    }
    {   // shuffle: a round plays every song once
        TxStation s;
        s.setFolder(dir.string());
        std::string err;
        for (int k = 0; k < 4; k++) s.addFromFolder(k % 2 ? "b.wav" : "a.wav", 0, err);   // four songs of 0.5 s
        s.setShuffle(true);
        std::set<int> seen;
        int last = 0;
        for (int k = 0; k < 200; k++) {   // 2 s in 10 ms reads
            play(s, 0.01);
            const int c = s.nowPlaying().song;
            if (c != last) { seen.insert(c); last = c; }
        }
        CHECK(seen.size() == 4, "shuffle: the four songs each played in the first round (%zu)", seen.size());
    }
    {   // a file that cannot be read is skipped
        TxStation s;
        std::string err;
        const fs::path bad = dir / "gone.wav";
        writeWav(bad, 440, 0.2, "Gone", "");
        CHECK(s.addFile(bad.string(), 0, err) && s.addFile((dir / "b.wav").string(), 0, err), "two added by path");
        fs::remove(bad);
        uint64_t cur = 0;
        const auto st = play(s, 0.2);
        CHECK(std::fabs(toneHz(st, 2400, 9600) - 880) < 5, "the missing file is skipped (%.1f Hz)", toneHz(st, 2400, 9600));
        CHECK(countType(s.eventsSince(cur, 0), "error") == 1, "and an error event says so");
    }
    {   // the radio text and its tags
        std::string rt;
        int ty[2], at[2], ln[2];
        txSongRadioText("Teardrop", "Massive Attack", rt, ty, at, ln);
        CHECK(rt == "Massive Attack - Teardrop", "radio text '%s'", rt.c_str());
        CHECK(ty[0] == 4 && at[0] == 0 && ln[0] == 13 && ty[1] == 1 && at[1] == 17 && ln[1] == 7, "tags: artist 0+13, title 17+7 (%d %d %d, %d %d %d)", ty[0], at[0], ln[0], ty[1], at[1], ln[1]);
        CHECK(rt.substr((size_t)at[1], (size_t)ln[1] + 1) == "Teardrop" && rt.substr((size_t)at[0], (size_t)ln[0] + 1) == "Massive Attack", "the tags point at the words");
        txSongRadioText(std::string(70, 't'), "Band", rt, ty, at, ln);
        CHECK(rt.size() == 64 && ty[0] == 1 && at[0] + ln[0] == 63 && ty[1] == 4 && ln[1] == 3, "a long title is cut at 64 and its tag with it (%zu, %d+%d)", rt.size(), at[0], ln[0]);
        txSongRadioText("Solo", "", rt, ty, at, ln);
        CHECK(rt == "Solo" && ty[0] == 1 && at[0] == 0 && ln[0] == 3 && ty[1] == 0, "a title alone");
    }
    {   // now playing from outside: the state, the events, and RDS of the transmitter (the global live RDS)
        TxStation& s = TxStation::global();
        RdsState seed;
        seed.ps = "OWNNAME "; seed.rt = "The transmitter's own text";
        RdsLive::global().seed(seed);
        s.pushRds();   // the FM transmitter starts: an unused station leaves its RDS alone
        CHECK(RdsLive::global().get().rt == "The transmitter's own text" && RdsLive::global().get().ps == "OWNNAME ", "an unused station leaves RDS alone");
        uint64_t cur = s.lastEvent();
        s.setName("ONAIR FM");
        s.setNowPlaying("Teardrop", "Massive Attack", "Mezzanine", 330, 10, {"Portishead - Roads"});
        const RdsState r = RdsLive::global().get();
        CHECK(r.ps == "ONAIR FM" && r.rt == "Massive Attack - Teardrop", "RDS takes the name and the song: '%s' '%s'", r.ps.c_str(), r.rt.c_str());
        CHECK(r.rtPlus[0].type == 4 && r.rtPlus[1].type == 1 && r.rtPlus[1].start == 17, "RDS has the RadioText+ tags");
        const TxNowPlaying n = s.nowPlaying();
        CHECK(n.title == "Teardrop" && n.album == "Mezzanine" && n.song == 0 && n.next.size() == 1 && n.elapsed >= 10 && n.elapsed < 11, "now playing from outside (%.2f)", n.elapsed);
        CHECK(s.json().find("\"title\":\"Teardrop\"") != std::string::npos && s.json().find("\"name\":\"ONAIR FM\"") != std::string::npos, "the state has it");
        const int before = r.abFlag, toggleBefore = r.rtPlusToggle;
        s.setNowPlaying("Teardrop", "Massive Attack", "Mezzanine", 330, 20, {});   // the same song again: only the time
        CHECK(RdsLive::global().get().abFlag == before && RdsLive::global().get().rtPlusToggle == toggleBefore, "the same song again does not flip the text");
        s.clearNowPlaying();
        CHECK(RdsLive::global().get().rt == "The transmitter's own text" && RdsLive::global().get().rtPlus[0].type == 0, "cleared: the transmitter's own text again, no tags");
        const auto ev = s.eventsSince(cur, 0);
        CHECK(countType(ev, "station") == 1 && countType(ev, "nowplaying") == 2, "events: the name, the song, the clearing (%d %d)", countType(ev, "station"), countType(ev, "nowplaying"));
        // the wait: an event from another thread ends it early
        uint64_t c2 = s.lastEvent();
        std::thread t([&] { std::this_thread::sleep_for(std::chrono::milliseconds(150)); s.setText("Hello"); });
        const auto t0 = std::chrono::steady_clock::now();
        const auto w = s.eventsSince(c2, 5000);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        t.join();
        CHECK(w.size() == 1 && ms < 2000, "the wait ends with the event (%zu after %.0f ms)", w.size(), ms);
        s.setName(""); s.setText("");
    }
    {   // RadioText+ over the air: the FM transmitter sends the tags, the receiver finds the title and the artist
        auto live = std::make_shared<RdsLive>();
        RdsState st; st.ps = "ONAIR   "; st.pi = 0x4A21;
        live->seed(st);
        RdsTag a, b;
        a.type = 4; a.start = 0; a.len = 13;
        b.type = 1; b.start = 17; b.len = 7;
        live->setSongText("Massive Attack - Teardrop", a, b);
        FmGenConfig c;
        c.rate = 1e6; c.cnrDb = 200; c.stereo = true; c.live = live;
        FmGenerator g(c);
        FmReceiver rx;
        rx.setSilent(true); rx.configure(c.rate); rx.setStationFinder(false);
        FmTelemetry t;
        uint64_t seq = 0;
        std::vector<cf32> x;
        for (double tt = 0; tt < 10; tt += 0.05) {
            x.clear(); g.generate(50000, x); rx.feed(x.data(), x.size());
            FmTelemetry q;
            if (rx.telemetry(q, seq)) { seq = q.seq; t = q; }
        }
        std::string title, artist;
        for (const auto& tag : t.rds.rtPlus) { if (tag.type == 1) title = tag.text; if (tag.type == 4) artist = tag.text; }
        printf("  over the air: RT '%s', title '%s', artist '%s', PS '%s'\n", t.radioText.c_str(), title.c_str(), artist.c_str(), t.psName.c_str());
        CHECK(t.radioText.compare(0, 25, "Massive Attack - Teardrop") == 0, "the radio text came: '%s'", t.radioText.c_str());
        CHECK(title == "Teardrop" && artist == "Massive Attack", "RadioText+ title and artist came: '%s' '%s'", title.c_str(), artist.c_str());
        CHECK(t.psName == "ONAIR   ", "the name still comes with RT+ in place of some of its groups: '%s'", t.psName.c_str());
    }
    {   // the transmitter's sound input plays the song list
        TxStation& s = TxStation::global();
        s.clear();
        std::string err;
        CHECK(s.addFile((dir / "b.wav").string(), 0, err), "a song for the transmitter");
        AudioIn in;
        CHECK(in.start(AudioIn::File, 48000, kTxSongListSpec, 1000, err) && in.fileSeconds() == 0, "the sound input opens the song list: %s", err.c_str());
        std::vector<float> st(9600 * 2);
        in.read(st.data(), 9600);
        CHECK(std::fabs(toneHz(st, 960, 9600) - 880) < 5, "the sound input gives the song (%.1f Hz)", toneHz(st, 960, 9600));
        in.stop();
        s.clear();
    }
    std::error_code ec;
    fs::remove_all(dir, ec);
    if (fails) { printf("%d FAILED\n", fails); return 1; }
    printf("ALL PASSED\n");
    return 0;
}
