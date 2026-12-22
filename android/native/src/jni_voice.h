// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sound of the modes whose speech goes through a sink of the app instead of the receiver's own output: TETRA and TETRA DMO (clear calls
// only, the receiver refuses the others before the sink). On the desktop the TETRA screen does this.
#pragma once
namespace dect2 { class Engine; }
namespace onair {
void voiceWire(dect2::Engine& e);       // once, at start
void voiceCodecs(dect2::Engine& e);     // after the codecs folder was read: the plug-ins go to the receivers that take one
void voiceStop();                       // the receiver has stopped: what is still queued is dropped
}
