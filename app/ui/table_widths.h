// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Column widths of the data tables (issue #1041). Every table with a header draws it with tablew::headersRow() instead of
// ImGui::TableHeadersRow(): its column edges can then be dragged, and the widths the user dragged are kept per mode and table.
// A table nobody dragged keeps its automatic widths and its look, and nothing is saved for it. Tables without a header are not touched.
#pragma once
#include <string>

namespace tablew {
void headersRow();                          // in the place of ImGui::TableHeadersRow(), after the TableSetupColumn() calls
void setMode(const std::string& mode);      // every frame, before the tables: the same table has its own widths in each mode
void restore(const std::string& saved);     // the text save() gave, at the start
std::string save();                         // every kept table as one text; empty when no table was dragged
bool takeChanged();                         // true once after the kept widths changed
void reset();                               // View > Reset layout: every table goes back to its automatic widths
}  // namespace tablew
