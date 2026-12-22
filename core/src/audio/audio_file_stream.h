// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The FFmpeg audio file decoder shared by the transmitter's sound input (audioin.cpp) and the station's song list (tx/tx_station.cpp).
#pragma once
#include <algorithm>
#include <string>
#include <vector>
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/channel_layout.h>
#include <libavutil/dict.h>
#include <libswresample/swresample.h>
}

namespace dect2 {

// An audio file opened with FFmpeg and decoded a packet at a time into interleaved stereo float at the session rate. A short file is
// decoded whole into memory; a longer one (more than kMemorySeconds) stays open and is decoded while it is sent, so it plays to its end
// and then loops like a short one (#471: a file longer than 10 minutes used to restart at the 10 minute mark).
struct AudioFileStream {
    AVFormatContext* fmt = nullptr;
    AVCodecContext* ctx = nullptr;
    SwrContext* swr = nullptr;
    AVPacket* pk = nullptr;
    AVFrame* fr = nullptr;
    AVChannelLayout outL{};
    int si = -1, wantRate = 48000;
    double seconds = 0;   // from the container, 0 when it does not say

    ~AudioFileStream() {
        if (fr) av_frame_free(&fr);
        if (pk) av_packet_free(&pk);
        if (swr) swr_free(&swr);
        if (ctx) avcodec_free_context(&ctx);
        if (fmt) avformat_close_input(&fmt);
        av_channel_layout_uninit(&outL);
    }
    bool open(const std::string& path, int rate) {
        wantRate = rate;
        if (avformat_open_input(&fmt, path.c_str(), nullptr, nullptr) < 0) { fmt = nullptr; return false; }
        if (avformat_find_stream_info(fmt, nullptr) < 0) return false;
        si = av_find_best_stream(fmt, AVMEDIA_TYPE_AUDIO, -1, -1, nullptr, 0);
        if (si < 0) return false;
        AVStream* st = fmt->streams[si];
        const AVCodec* codec = avcodec_find_decoder(st->codecpar->codec_id);
        ctx = codec ? avcodec_alloc_context3(codec) : nullptr;
        if (!ctx || avcodec_parameters_to_context(ctx, st->codecpar) < 0 || avcodec_open2(ctx, codec, nullptr) < 0) return false;
        av_channel_layout_default(&outL, 2);
        swr_alloc_set_opts2(&swr, &outL, AV_SAMPLE_FMT_FLT, wantRate, &ctx->ch_layout, ctx->sample_fmt, ctx->sample_rate, 0, nullptr);
        if (!swr || swr_init(swr) < 0) return false;
        pk = av_packet_alloc();
        fr = av_frame_alloc();
        if (!pk || !fr) return false;
        if (st->duration > 0 && st->time_base.den > 0) seconds = (double)st->duration * av_q2d(st->time_base);
        else if (fmt->duration > 0) seconds = (double)fmt->duration / AV_TIME_BASE;
        return true;
    }
    void append(AVFrame* f, std::vector<float>& stereo) {
        uint8_t* out[1] = {nullptr};
        const int maxOut = (int)((int64_t)f->nb_samples * wantRate / std::max(1, ctx->sample_rate) + 256);
        const size_t at = stereo.size();
        stereo.resize(at + (size_t)maxOut * 2);
        out[0] = (uint8_t*)(stereo.data() + at);
        const int got = swr_convert(swr, out, maxOut, (const uint8_t**)f->extended_data, f->nb_samples);
        stereo.resize(at + (size_t)std::max(0, got) * 2);
    }
    // Decodes the next packet of the audio stream, appending to `stereo`. false at the end of the file (the decoder is drained then).
    bool decodeSome(std::vector<float>& stereo) {
        while (av_read_frame(fmt, pk) >= 0) {
            if (pk->stream_index != si) { av_packet_unref(pk); continue; }
            if (avcodec_send_packet(ctx, pk) == 0)
                while (avcodec_receive_frame(ctx, fr) == 0) append(fr, stereo);
            av_packet_unref(pk);
            return true;
        }
        avcodec_send_packet(ctx, nullptr);
        while (avcodec_receive_frame(ctx, fr) == 0) append(fr, stereo);
        return false;
    }
    // Back to the start for the next loop.
    bool rewind() {
        if (av_seek_frame(fmt, si, 0, AVSEEK_FLAG_BACKWARD) < 0 && av_seek_frame(fmt, -1, 0, AVSEEK_FLAG_BACKWARD | AVSEEK_FLAG_BYTE) < 0) return false;
        avcodec_flush_buffers(ctx);
        return true;
    }
};

// The tags of an audio file (title, artist, album) and its length in seconds (0 when it does not say), without decoding it. false: not readable.
inline bool audioFileTags(const std::string& path, std::string& title, std::string& artist, std::string& album, double& seconds) {
    AVFormatContext* fmt = nullptr;
    if (avformat_open_input(&fmt, path.c_str(), nullptr, nullptr) < 0) return false;
    if (avformat_find_stream_info(fmt, nullptr) < 0) { avformat_close_input(&fmt); return false; }
    const int si = av_find_best_stream(fmt, AVMEDIA_TYPE_AUDIO, -1, -1, nullptr, 0);
    if (si < 0) { avformat_close_input(&fmt); return false; }
    auto tag = [&](const char* k) {   // the container's tags, else the audio stream's (Ogg and Opus keep them there)
        const AVDictionaryEntry* e = av_dict_get(fmt->metadata, k, nullptr, 0);
        if (!e) e = av_dict_get(fmt->streams[si]->metadata, k, nullptr, 0);
        return e && e->value ? std::string(e->value) : std::string();
    };
    title = tag("title"); artist = tag("artist"); album = tag("album");
    const AVStream* st = fmt->streams[si];
    seconds = st->duration > 0 && st->time_base.den > 0 ? (double)st->duration * av_q2d(st->time_base) : fmt->duration > 0 ? (double)fmt->duration / AV_TIME_BASE : 0;
    avformat_close_input(&fmt);
    return true;
}

} // namespace dect2
