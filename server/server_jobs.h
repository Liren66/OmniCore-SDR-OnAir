// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Scheduled jobs on the headless server (5.4): the app's scheduler (dect2/sched/sched.h) with the server as its radio, so a job tunes, decodes
// and records with no app connected. The jobs and their run history are stored beside the settings file (jobs.json, jobs_history.json).
// A job's recordings: IQ (the server's .cf32 recorder), audio (a WAV of what the server hears), log (the decoder's text lines, plus every
// change of the mode's results as one JSON line, so a desktop app can show them after it reconnects).
// The API: GET /api/v1/scheduler (json()), POST /api/v1/x/jobs/{save,delete,enable,run,stop,clear,result} (handle()).
#pragma once
#include "dect2/net/remote_api.h"
#include "dect2/sched/sched.h"
#include <atomic>
#include <cstdio>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace onair_server {

class ServerHost;

class ServerJobs : public dect2::sched::Host {
public:
    explicit ServerJobs(ServerHost& h);
    ~ServerJobs() override;
    // Reads the jobs from `dir` the first time; then runs due jobs. From supervise(), once a second.
    void tick(const std::string& dir, int64_t nowUtc);
    void shutdown();   // ends a running job (Stopped), puts the radio back and saves
    std::string json(int64_t nowUtc);
    // 0: not a jobs path; else the HTTP status and json (the reply, or the error text)
    int handle(const std::string& method, const std::string& path, const std::map<std::string, dect2::JsonVal>& body, std::string& json);

    // sched::Host
    dect2::sched::RadioState snapshot() override;
    bool apply(const dect2::sched::Action& a, std::string& err) override;
    bool startRecording(const dect2::sched::RecordSpec& r, std::string& err) override;
    std::vector<dect2::sched::FileResult> stopRecording() override;
    std::string recordingError() const override { return audioError_; }
    void restore(const dect2::sched::RadioState& before) override;
    int64_t freeBytes(const std::string& dir) override;
    std::vector<dect2::sched::PassWindow> passes(const std::string&, double, int64_t, int64_t) override { return {}; }
    double iqBytesPerSec() override;
    void warn(const std::string& m) override;

private:
    ServerHost& h_;
    std::mutex mu_;
    dect2::sched::Scheduler sc_;
    std::string dir_;
    bool loaded_ = false;
    size_t histSeen_ = 0;
    int64_t lastSave_ = 0, lastTick_ = 0;
    // the recordings of the run in progress
    std::string iqPath_, logPath_, resPath_, wavPath_;
    size_t logStart_ = 0;
    uint64_t panelSeq_ = 0;
    std::thread audioTh_;
    std::atomic<bool> audioQuit_{false};
    std::string audioError_;   // read after joining the writer
    void audioLoop(std::FILE* file, int listener);
    void writeResults();
    void save();
    std::string jobsPath() const { return dir_ + "/jobs.json"; }
    std::string histPath() const { return dir_ + "/jobs_history.json"; }
};

}  // namespace onair_server
