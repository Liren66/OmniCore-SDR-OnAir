// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The broadcast station behind the transmitter: a song list that plays as the transmitter's sound (the audio file kTxSongListSpec), what is
// playing now and next, the station's name and text, and a numbered list of events (a new song, the list ended, a skip) that API clients can
// wait on. It changes while the transmitter runs: the remote API (/api/v1/tx/station, /api/v1/tx/songs/..., /api/v1/tx/nowplaying), the
// Transmit window, and the song list itself as it moves on. FM shows it at once over RDS (the name, "Artist - Title" as the radio text with
// RadioText+ title and artist tags). One station for the program: TxStation::global().
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

// The transmitter's audio file that means "the song list" (AudioIn plays TxStation::read for it).
constexpr const char* kTxSongListSpec = "songs:";
inline bool txIsSongListSpec(const std::string& s) { return s == kTxSongListSpec; }

struct TxSong {
    std::string file;                  // the full path
    std::string title, artist, album;  // the file's tags; the title falls back to the file name without its extension
    double seconds = 0;                // its length, 0 when the file does not say
};

struct TxNowPlaying {
    std::string title, artist, album;  // empty title: nothing
    double seconds = 0;                // how long it lasts, 0 when not known
    double elapsed = 0;                // how far into it, now
    std::vector<std::string> next;     // coming up, in order ("Artist - Title"), up to 8
    int song = 0;                      // its number in the song list (1 is the first); 0 when it was set from outside (setNowPlaying)
    uint64_t item = 0;                 // rises with every new item
};

enum class TxRepeat { List, One, Once };
const char* txRepeatName(TxRepeat r);                    // "list", "one", "once"
bool txRepeatParse(const std::string& s, TxRepeat& r);

class TxStation {
public:
    TxStation();
    ~TxStation();
    TxStation(const TxStation&) = delete;
    TxStation& operator=(const TxStation&) = delete;
    static TxStation& global();

    // ---- the music folder: the API adds songs by their name in it, never by a path elsewhere
    void setFolder(const std::string& dir);
    std::string folder() const;
    std::vector<std::string> folderSongs() const;        // the audio files in it (names), sorted

    // ---- the song list. Numbers count from 1, as the API shows them; `at` 0 is the end.
    bool addFile(const std::string& path, int at, std::string& err);        // any readable audio file (the Transmit window)
    bool addFromFolder(const std::string& name, int at, std::string& err);  // a file name in the music folder
    int addAllFromFolder(int at);                                           // every song in the folder; returns how many
    bool remove(int song, std::string& err);
    bool move(int song, int to, std::string& err);
    void clear();
    // Skips. They take effect at the next sound the transmitter reads (or when it starts). The answer names the song that comes.
    bool play(int song, std::string& err);
    bool next(std::string& err);
    bool previous(std::string& err);
    void setShuffle(bool on);
    void setRepeat(TxRepeat r);
    bool shuffle() const;
    TxRepeat repeat() const;
    std::vector<TxSong> songs() const;
    int current() const;                                 // the number of the song playing (or about to), 0 none

    // ---- the station's name and text: empty leaves the transmitter's own (the Transmit window's)
    void setName(const std::string& name);
    void setText(const std::string& text);
    std::string name() const;
    std::string text() const;

    // ---- now playing from outside the list (a mixer, another player, a script): shown in place of the list's song until cleared
    void setNowPlaying(const std::string& title, const std::string& artist, const std::string& album, double seconds, double elapsed,
                       const std::vector<std::string>& next);
    void clearNowPlaying();
    TxNowPlaying nowPlaying() const;

    // ---- the transmitter's sound: the song list as it plays, 48 kHz interleaved stereo. Silence with an empty list, after the list ended
    // (repeat once) and while a song cannot be opened (it is skipped). Returns n.
    int read(float* stereo, int n);
    void setRate(int hz);   // the rate read() gives (the transmitter's sound rate; 48000 at first): a change reopens the song playing at the new rate

    // ---- events: JSON objects, numbered from 1. Those after `cursor` (it moves to the last one); waits up to waitMs for one when there are none.
    std::vector<std::string> eventsSince(uint64_t& cursor, int waitMs);
    uint64_t lastEvent() const;

    std::string json() const;                            // the whole state (GET /api/v1/tx/station)
    std::string songJson(int song) const;                // {"number":..,"title":..,"artist":..} of a song, "null" when there is none

    // The FM transmitter starts: RDS takes the station's name and what is playing (its request's own values were seeded first).
    void pushRds();

    struct Impl;
private:
    std::unique_ptr<Impl> p_;
};

// "Artist - Title" (or the title alone) as the radio text, with the RadioText+ tags of the two (types 1 title, 4 artist); used by pushRds.
// Positions count bytes of the text, as RDS sends them. The text is cut to 64 bytes.
void txSongRadioText(const std::string& title, const std::string& artist, std::string& rt, int tagType[2], int tagStart[2], int tagLen[2]);

} // namespace dect2
