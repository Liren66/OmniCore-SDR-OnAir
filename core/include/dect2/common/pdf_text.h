// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The text of a PDF file, without any library: enough to turn a table the user downloaded (the German Frequenzplan) into data on their own computer.
// Reads classic and cross-reference-stream files, object streams, FlateDecode streams (with PNG predictors), and the standard security handler
// with RC4 (40 to 128 bit, revisions 2 to 4) when the file opens without a password (an owner password that only limits changes is fine).
// Text: ToUnicode maps, else WinAnsi; the words are placed by their position on the page. AES encrypted files and scanned pages give no text.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2::pdf {

// Every page as lines from top to bottom, the words of a line from left to right. False with a message when the file cannot be read; never throws.
bool textLines(const std::string& file, std::vector<std::vector<std::string>>& pages, std::string& err, size_t maxPages = 5000);

// building blocks (also used by the tests)
void md5(const uint8_t* d, size_t n, uint8_t out[16]);
void rc4(const uint8_t* key, size_t keyLen, uint8_t* data, size_t n);   // in place

} // namespace dect2::pdf
