// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The overlap check of the --shot runs (text_overlap.cpp): after ImGui::Render(), the pairs of text drawn over each other in this frame,
// one "overlap: <A> | <B> at x,y" line each, then a count line. Returns the count.
#pragma once
#include <cstdio>

int textOverlapReport(FILE* out);
