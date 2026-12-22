// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// How a RxTelemetry is made, copied, moved and destroyed. It holds the results of every mode (about 200 structs), so this code is large:
// left to the compiler it was generated again in each file that keeps or copies one, a minute or more of compile time per file.
#include "dect2/t2/t2rx.h"

namespace dect2 {

RxTelemetry::RxTelemetry() = default;
RxTelemetry::~RxTelemetry() = default;
RxTelemetry::RxTelemetry(const RxTelemetry&) = default;
RxTelemetry::RxTelemetry(RxTelemetry&&) noexcept = default;
RxTelemetry& RxTelemetry::operator=(const RxTelemetry&) = default;
RxTelemetry& RxTelemetry::operator=(RxTelemetry&&) noexcept = default;

}   // namespace dect2
