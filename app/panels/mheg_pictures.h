// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The decoded pictures of an interactive TV page. The page comes from the broadcast, so nothing in it may decide how much memory or time this takes:
// a picture is known by the content of its file (never by the name the page uses for it), all textures together stay under kMaxBytes, and a picture that
// does not fit is remembered as such and not decoded again on every frame. No graphics code here: Tex is any type (tests use a counter).
#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <utility>
#include <vector>

template <class Tex> class MhegPictures {
public:
    static constexpr size_t kMaxBytes = 64u << 20;   // all textures, 4 bytes a pixel
    static constexpr size_t kMaxEntries = 4096;
    static constexpr uint64_t kKeepFrames = 60;      // a picture used this lately is not evicted: two pages that take turns do not decode on every frame
    struct Picture {
        std::unique_ptr<Tex> tex;   // null: not a picture, or no room for it
        int w = 0, h = 0;
        size_t bytes = 0;           // of the texture, 0 when the file is not a picture
        uint64_t used = 0;          // the frame that last asked for it
    };
    void beginFrame() { frame_++; decoded_ = 0; }
    // decode(file, w, h) gives a std::unique_ptr<Tex>. The result is valid until the next beginFrame(); null when it has to wait for a later frame.
    template <class Decode> const Picture* get(const std::vector<uint8_t>& file, Decode decode) {
        const Key key{file.size(), hash(file)};
        auto it = all_.find(key);
        if (it != all_.end()) {
            it->second.used = frame_;
            if (it->second.tex || !it->second.bytes || !makeRoom(it->second.bytes)) return &it->second;
        }
        if (decoded_ >= kMaxBytes) return nullptr;   // enough decoding for one frame
        if (it == all_.end()) {
            if (all_.size() >= kMaxEntries && !dropOldest(false, 0)) return nullptr;
            it = all_.emplace(key, Picture()).first;
            it->second.used = frame_;
        }
        Picture& p = it->second;
        std::unique_ptr<Tex> tex = decode(file, p.w, p.h);
        p.bytes = tex ? (size_t)p.w * (size_t)p.h * 4 : 0;
        decoded_ += p.bytes;
        if (tex && makeRoom(p.bytes)) { p.tex = std::move(tex); total_ += p.bytes; }
        return &p;
    }
    size_t bytes() const { return total_; }
    size_t entries() const { return all_.size(); }

private:
    using Key = std::pair<size_t, uint64_t>;
    static uint64_t hash(const std::vector<uint8_t>& d) {
        uint64_t h = 14695981039346656037ull;
        for (uint8_t b : d) { h ^= b; h *= 1099511628211ull; }
        return h;
    }
    // removes the entry that was not used for the longest time, if that is more than `keep` frames
    bool dropOldest(bool withTexture, uint64_t keep) {
        auto old = all_.end();
        for (auto it = all_.begin(); it != all_.end(); ++it)
            if ((!withTexture || it->second.tex) && it->second.used + keep < frame_ && (old == all_.end() || it->second.used < old->second.used)) old = it;
        if (old == all_.end()) return false;
        if (old->second.tex) total_ -= old->second.bytes;
        all_.erase(old);
        return true;
    }
    bool makeRoom(size_t n) {
        if (n > kMaxBytes) return false;
        while (total_ + n > kMaxBytes) if (!dropOldest(true, kKeepFrames)) return false;
        return true;
    }
    std::map<Key, Picture> all_;
    uint64_t frame_ = 0;
    size_t total_ = 0, decoded_ = 0;
};
