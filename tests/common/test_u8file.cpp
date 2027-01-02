// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// u8file.h: a UTF-8 path with an accent ("Área de Trabalho", what the save dialog gives on a Brazilian Windows whose desktop is in
// OneDrive) is written and read back through std::ofstream / std::ifstream and u8fopen, and lands in the folder with that name.
#include "dect2/common/u8file.h"
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
using namespace dect2;

static int fails = 0;
static void check(bool ok, int line, const std::string& what) { if (!ok) { printf("FAIL line %d: %s\n", line, what.c_str()); fails++; } }
#define CHECK(c, what) check((c), __LINE__, (what))

int main() {
    namespace fs = std::filesystem;
    std::error_code ec;
    const std::u8string tmp = (fs::temp_directory_path() / "onair-u8file").u8string();
    const std::string dir(tmp.begin(), tmp.end());
    const std::string sub = dir + "/\xC3\x81rea de Trabalho";   // "Área de Trabalho" in UTF-8
    fs::remove_all(u8file(dir), ec);
    fs::create_directories(u8file(sub), ec);
    CHECK(!ec, "could not create the folder: " + ec.message());

    const std::string csv = sub + "/scan-mesh-nodes.csv";
    { std::ofstream o(u8file(csv), std::ios::binary); o << "id,name\n!e326743b,S\xC3\xA3o Jos\xC3\xA9\n"; CHECK((bool)o, "ofstream did not write " + csv); }
    { std::ifstream i(u8file(csv), std::ios::binary); std::string l; std::getline(i, l); CHECK(l == "id,name", "read back \"" + l + "\""); }

    const std::string txt = sub + "/mesh-report.txt";
    FILE* f = u8fopen(txt, "wb");
    CHECK(f != nullptr, "u8fopen did not create " + txt);
    if (f) { fputs("report\n", f); fclose(f); }
    CHECK(fs::exists(u8file(txt), ec), "the report is not in the accented folder");

    int n = 0;   // both files are in the folder named "Área de Trabalho", not in a garbled sibling
    for (const auto& e : fs::directory_iterator(u8file(dir), ec)) { n++; CHECK(e.path().filename() == u8file("\xC3\x81rea de Trabalho"), "unexpected folder"); }
    CHECK(n == 1, std::to_string(n) + " folders instead of 1");

    // #166: a service name cut in the middle of a character or in Latin-1 must give a usable path, not a filesystem_error (abort on Windows)
    CHECK(u8valid("Das Erste") == "Das Erste", "ASCII changed");
    CHECK(u8valid("\xC3\x81rea") == "\xC3\x81rea", "valid UTF-8 changed");
    CHECK(u8valid("ARD\xC3") == "ARD_", "truncated sequence");
    CHECK(u8valid("Caf\xE9 TV") == "Caf_ TV", "Latin-1 byte");
    CHECK(u8valid("a\xED\xA0\x80z") == "a___z", "surrogate");
    CHECK(u8valid("\xC0\x80") == "__", "overlong");
    CHECK(u8valid("\xF4\x90\x80\x80") == "____", "above U+10FFFF");
    bool threw = false;
    try {
        const std::string bad = dir + "/Rai\xC3 \xE9\xFF.png";
        std::ofstream o(u8file(bad), std::ios::binary); o << "x";
        fs::remove(u8file(bad), ec);
    } catch (...) { threw = true; }
    CHECK(!threw, "invalid UTF-8 path threw");

    // #1006: a TEMP folder under a Chinese user name. Windows hands it over as text in the ANSI code page (GBK here), and the C++ library
    // threw "Illegal byte sequence" (abort at start) when the save helpers turned that text into a path, or a path back into text.
    threw = false;
    try {
        const std::string gbk = "C:\\Users\\\xD6\xD0\xCE\xC4\\AppData\\Local\\Temp\\onair_x.txt";   // "中文" in GBK
        CHECK(incognito::mayWrite(gbk), "a GBK path is refused outside incognito");
        CHECK(incognito::mayWrite(gbk.c_str()), "a GBK path (char*) is refused outside incognito");
        (void)saveRemoveC(gbk.c_str());   // no such file: -1, but no throw
        const fs::path wide = u8file("C:/Users/\xE4\xB8\xAD\xE6\x96\x87/AppData/Local/Temp") / "onair-voice";   // 中文 as a real path
        CHECK(u8str(wide).find("\xE4\xB8\xAD\xE6\x96\x87") != std::string::npos, "u8str lost the user name");
        CHECK(u8file(u8str(wide)) == wide, "u8str and u8file do not round-trip");
        const std::string cnDir = dir + "/\xE4\xB8\xAD\xE6\x96\x87\xE6\xB5\x8B\xE8\xAF\x95\xE7\x9B\xAE\xE5\xBD\x95";   // 中文测试目录
        fs::create_directories(u8file(cnDir + "/plugins"), ec);
        CHECK(!ec && fs::is_directory(u8file(cnDir + "/plugins"), ec), "Chinese plugin folder check failed");
        CHECK(u8str(u8file(cnDir + "/plugins").lexically_normal()).find("\xE4\xB8\xAD\xE6\x96\x87\xE6\xB5\x8B\xE8\xAF\x95\xE7\x9B\xAE\xE5\xBD\x95") != std::string::npos,
              "u8str lost Chinese directory name");
    } catch (...) { threw = true; }
    CHECK(!threw, "a non-English TEMP or Chinese install path threw (#1006)");

    fs::remove_all(u8file(dir), ec);
    if (fails) { printf("%d failure(s)\n", fails); return 1; }
    printf("u8file: ok\n");
    return 0;
}
