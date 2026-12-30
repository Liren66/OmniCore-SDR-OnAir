// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Motorola Basic Privacy (#1106) with the key number as the Keys window stores it: the vocoder bits of a protected call are those of the same call
// sent clear. Without the key, with another one or with several that fit the voice never comes out, and enhanced privacy calls are left alone.
// Also the key itself: what the form and the key files take, and that older files load as before.
#include "dect2/dmr/dmr_gen.h"
#include "dect2/dmr/dmr_rx.h"
#include "dect2/voicekeys/key_persist.h"
#include "dect2/voicekeys/motorola_bp.h"
#include "dect2/voicekeys/voice_keys.h"
#include "keys_logic.h"
#include <cstdio>
#include <functional>
#include <set>
#include <string>
using namespace dect2;
using voicekeys::Algorithm;
using voicekeys::VoiceKey;
static int fails = 0;
#define CHECK(c, what) do { if (!(c)) { std::printf("FAIL: %s\n", what); fails++; } else std::printf("ok: %s\n", what); } while (0)

static std::string form(const char* text, VoiceKey& k, const char* tg = "", Algorithm a = Algorithm::MotorolaBp) {
    keyswin::KeyForm f;
    f.name = "mine"; f.hex = text; f.talkgroup = tg;
    for (size_t i = 0; i < keyswin::protocolChoices().size(); i++) if (keyswin::protocolChoices()[i] == voicekeys::Protocol::Dmr) f.protocol = (int)i;
    f.algorithm = -1;
    for (size_t i = 0; i < keyswin::algorithmChoices().size(); i++) if (keyswin::algorithmChoices()[i] == a) f.algorithm = (int)i;
    return keyswin::keyFromForm(f, k);
}
static VoiceKey key(const char* text, const char* tg = "", Algorithm a = Algorithm::MotorolaBp) {
    VoiceKey k;
    const std::string err = form(text, k, tg, a);
    if (!err.empty()) { std::printf("FAIL: key form: %s\n", err.c_str()); fails++; }
    return k;
}

using Frames = std::vector<std::string>;
struct Result { Frames got; std::set<std::string> plain; std::string note; uint64_t skipped = 0; };
static const int kValue = 0x3A03;   // key number 5

static Result run(std::vector<VoiceKey> keys, const std::function<void(DmrGenConfig&)>& set = {}, double skipSec = 0) {
    voicekeys::store().setLegalAccepted(true);
    voicekeys::store().setAll(std::move(keys));
    std::vector<std::array<uint8_t, 49>> plain;
    DmrGenConfig c;
    c.rate = 1.2e6; c.direct = true; c.encrypted = true; c.textMessages = false; c.talkerAlias = false; c.talkgroups = 1;
    c.superMin = 14; c.superSpan = 1;
    c.seed = 5;   // about one unprotected bit per call of 250 frames is received wrong, clear or not; with this seed none is, in either
    c.testBasic = kValue; c.testPlain = &plain;
    if (set) set(c);
    DmrSignal gen(c);
    DmrReceiver rx;
    rx.setSilent(true);
    rx.configure(c.rate);
    Result r;
    rx.setVoiceDataCallback([&](int, int, const uint8_t* d) { r.got.emplace_back((const char*)d, 49); });
    std::vector<cf32> buf(60000);
    for (int i = 0; i < 110; i++) {   // 5.5 s
        gen.generate(buf.data(), buf.size());
        if (i * 0.05 < skipSec) continue;
        rx.feed(buf.data(), buf.size());
        DmrTelemetry t;
        rx.telemetry(t, 0);
        for (const DmrSlot& s : t.slot) if (*s.keyNote) r.note = s.keyNote;
    }
    for (const auto& p : plain) r.plain.insert(std::string((const char*)p.data(), 49));
    r.skipped = rx.encryptedBurstsSkipped();
    std::printf("   %d frames, %d bursts skipped, note \"%s\"\n", (int)r.got.size(), (int)r.skipped, r.note.c_str());
    return r;
}
static int clearFrames(const Result& r) { int n = 0; for (const auto& f : r.got) n += r.plain.count(f) > 0; return n; }

static void calls() {
    const auto clear = [](DmrGenConfig& c) { c.encrypted = false; c.testBasic = 0; };
    const Result ref = run({}, clear);
    CHECK(ref.got.size() > 150 && clearFrames(ref) == (int)ref.got.size(), "the same call sent clear");
    const Result r = run({key("5")});
    CHECK(r.got == ref.got && r.skipped == 0, "the key number: every frame as in the clear call, from the first burst");
    CHECK(run({key("3A03")}).got == ref.got, "the same key given as its 16 bit value");
    CHECK(run({key("5"), key("3a03")}).got == ref.got, "the same key stored twice is one key");

    Result n = run({});
    CHECK(n.got.empty() && n.skipped > 40 && n.note.find("basic privacy") != std::string::npos, "no key: silent, and the note asks for the key number");
    n = run({key("6")});
    CHECK(clearFrames(n) == 0, "another key never gives the voice");
    n = run({key("5"), key("6")});
    CHECK(n.got.empty() && n.note.find("several") != std::string::npos, "two keys fit: none is used");
    n = run({key("1A2B3C4D5E", "", Algorithm::Rc4)});
    CHECK(n.got.empty(), "an RC4 key is not used on it");

    long tg = 0;   // the group of this generated call
    { DmrGenConfig c; c.rate = 1.2e6; c.direct = true; c.talkgroups = 1; c.testBasic = kValue; c.encrypted = true; c.superMin = 14; c.superSpan = 1; c.textMessages = c.talkerAlias = false; c.seed = 5;
      DmrSignal gen(c); DmrReceiver rx; rx.setSilent(true); rx.configure(c.rate); std::vector<cf32> buf(60000);
      for (int i = 0; i < 60 && !tg; i++) { gen.generate(buf.data(), buf.size()); rx.feed(buf.data(), buf.size()); DmrTelemetry t; rx.telemetry(t, 0); for (const DmrSlot& s : t.slot) if (s.dst) tg = (long)s.dst; } }
    const std::string own = std::to_string(tg), other = std::to_string(tg + 1);
    CHECK(tg > 0 && run({key("6"), key("5", own.c_str())}).got == ref.got, "the key bound to the talkgroup goes before one bound to nothing");
    CHECK(run({key("5", other.c_str())}).got.empty(), "a key bound to another talkgroup is not used");

    const Result late = run({key("5")}, {}, 1.5);
    int right = 0;
    for (size_t i = late.got.size() / 2; i < late.got.size(); i++) right += late.plain.count(late.got[i]) > 0;
    CHECK(late.got.size() > 80 && right == (int)(late.got.size() - late.got.size() / 2), "switched on in the middle of the call");

    // enhanced privacy (RC4) of the same maker
    const auto rc4 = [](DmrGenConfig& c) { c.testKey = {0x1A, 0x2B, 0x3C, 0x4D, 0x5E}; c.testKeyId = 7; };
    const auto rc4NoPi = [&](DmrGenConfig& c) { rc4(c); c.testPi = false; c.testKeyInF = false; };
    const VoiceKey e = key("1A2B3C4D5E", "", Algorithm::Rc4);
    const Frames plainRc4 = run({e}, rc4).got;
    CHECK(plainRc4.size() > 150 && run({e, key("5")}, rc4).got == plainRc4, "an enhanced privacy call is decoded as without the basic key");
    CHECK(run({key("5")}, rc4).got.empty(), "the basic key is not used on an enhanced privacy call");
    CHECK(run({key("5")}, rc4NoPi, 1.5).note.find("basic") == std::string::npos, "nor on one joined in the middle");
    const Result foreign = run({key("5")}, [](DmrGenConfig& c) { c.testBasic = -1; });
    CHECK(foreign.got.empty() && foreign.skipped > 40, "a protected call of another maker stays silent");
    voicekeys::store().setAll({});
}

static void keysAndFiles() {
    using namespace voicekeys;
    std::set<uint16_t> all;
    for (int i = 1; i < 256; i++) { uint16_t v = 0; if (motorolaBpValue({(uint8_t)i}, v) && v) all.insert(v); }
    CHECK(all.size() == 255, "255 numbers, 255 values");
    uint16_t v = 0;
    CHECK(motorolaBpValue({255}, v) && v == 0x98F6 && motorolaBpValue({73}, v) && v == 0x7E4C && motorolaBpValue({216}, v) && v == 0xD0DA &&
          motorolaBpValue({203}, v) && v == 0xD0C5, "known values");
    uint8_t d[49] = {};
    motorolaBpApply(0xFFFF, d);
    int on = 0;
    for (uint8_t b : d) on += b;
    CHECK(on == 44 && d[7] && !d[8] && !d[11] && d[12] && d[47] && !d[48], "bits 8 to 11 and the last one are not covered");

    VoiceKey k;
    for (const char* bad : {"0", "256", "abc", "", "1000000", "-5", "1F0", "0000"}) {
        const std::string e = form(bad, k);
        CHECK(!e.empty(), (std::string("refused: \"") + bad + "\": " + e).c_str());
    }
    CHECK(form("256", k).find("1 to 255") != std::string::npos, "the message names the range");
    CHECK(form(" 255 ", k).empty() && k.key == std::vector<uint8_t>{255} && keyswin::formFromKey(k).hex == "255", "255 is taken and shown in decimal");

    // text file: out and in again
    KeyStore& s = store();
    s.setAll({key("17", "101"), key("0x1f00")});
    const std::string csv = s.exportCsv();
    std::vector<VoiceKey> back;
    std::vector<std::string> errors;
    KeyStore::parseCsv(csv, back, errors);
    CHECK(errors.empty() && back.size() == 2 && back[0].key == std::vector<uint8_t>{17} && back[0].algorithm == Algorithm::MotorolaBp && back[0].talkgroup == 101 &&
          back[1].key == (std::vector<uint8_t>{0x1F, 0x00}) && csv.find("Motorola-BP,17,") != std::string::npos, "the text file round-trips");
    back.clear();
    KeyStore::parseCsv("a,DMR,Motorola-BP,0\nb,DMR,Motorola-BP,256\nc,DMR,Motorola-BP,mine\n", back, errors);
    CHECK(back.empty() && errors.size() == 3, "0, 256 and text in a file are refused");
    std::vector<VoiceKey> blob;
    CHECK(deserializeKeys(serializeKeys(s.list()), blob) && blob.size() == 2 && blob[0].key == std::vector<uint8_t>{17} && blob[0].algorithm == Algorithm::MotorolaBp, "the key file round-trips");

    // a file written before this kind existed: the bytes of one Hytera-Enhanced key, format version 1
    static const uint8_t old[] = {1,0,0,0, 1,0,0,0, 3,0,0,0,'o','l','d', 1, 8, 5,0,0,0, 1,2,3,4,5, 1,
        7,0,0,0, 255,255,255,255, 101,0,0,0, 255,255,255,255, 255,255,255,255, 255,255,255,255};
    const std::string oldBlob((const char*)old, sizeof old);
    CHECK(deserializeKeys(oldBlob, blob) && blob.size() == 1 && blob[0].algorithm == Algorithm::HyteraEnhanced && blob[0].keyId == 7 && blob[0].talkgroup == 101 &&
          serializeKeys(blob) == oldBlob, "an older key file loads and is written the same");
    back.clear(); errors.clear();
    KeyStore::parseCsv("name,protocol,algorithm,key,keyid,algid,talkgroup,unit,nac,cc,enabled\nh,DMR,Hytera-BP,1122334455,,,,,,1,1\nr,DMR,RC4,1A2B3C4D5E,7,,,,,,1\n", back, errors);
    CHECK(errors.empty() && back.size() == 2 && back[0].algorithm == Algorithm::HyteraBp && back[0].key.size() == 5 && back[1].keyHex().size() == 10 && back[1].keyId == 7, "an older text file loads the same");
    s.setAll({});
}

int main() {
    keysAndFiles();
    calls();
    std::printf(fails ? "dmr basic: %d FAILED\n" : "dmr basic: all passed\n", fails);
    return fails ? 1 : 0;
}
