// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.settings

import io.github.adswill.onair.model.SourceKind

/**
 * An up- or down-converter in front of a radio (#992), kept per radio: the app shows the frequency on the air, the radio is tuned to
 * shown + shift. An upconverter with a 125 MHz oscillator: shift +125 MHz. An LNB with a 9750 MHz oscillator: shift -9750 MHz.
 * Files, the test signal and the sound input never have one.
 */
object Converter {
    const val NONE = 0
    const val UP = 1
    const val DOWN = 2

    fun radioHz(shownHz: Double, shiftHz: Double): Double = shownHz + shiftHz
    fun shownHz(radioHz: Double, shiftHz: Double): Double = radioHz - shiftHz

    /** [mhz] limited for tuning: without a converter the mode's own range ([clamp]); with one only so far that the radio's frequency stays above 1 kHz. */
    fun limit(mhz: Double, shiftHz: Double, clamp: (Double) -> Double): Double =
        if (shiftHz == 0.0) clamp(mhz) else maxOf(mhz, -shiftHz / 1e6 + 0.001)

    /** The key a radio's shift is kept under: its kind and its own identity (USB "vid:pid:serial", a network address); "" for none. */
    fun key(kind: SourceKind, id: String): String = when (kind) {
        SourceKind.USB, SourceKind.NETWORK, SourceKind.RTL_TCP, SourceKind.SPYSERVER -> if (id.isEmpty()) "" else kind.name.lowercase() + ":" + id
        else -> ""
    }

    /** The settings page's choice for a shift: [NONE], [UP] or [DOWN]. */
    fun kindOf(shiftHz: Double): Int = when { shiftHz > 0 -> UP; shiftHz < 0 -> DOWN; else -> NONE }

    /** The shift for a choice and its oscillator frequency in MHz. */
    fun shiftOf(kind: Int, loMhz: Double): Double = when (kind) {
        UP -> kotlin.math.abs(loMhz) * 1e6
        DOWN -> -kotlin.math.abs(loMhz) * 1e6
        else -> 0.0
    }

    /** The stored form: one "key<TAB>shift in Hz" per line; radios without a shift are left out. */
    fun encode(m: Map<String, Double>): String =
        m.entries.filter { it.key.isNotEmpty() && it.value != 0.0 && it.value.isFinite() }.sortedBy { it.key }.joinToString("\n") { "${it.key}\t${it.value}" }

    fun parse(text: String): Map<String, Double> {
        val out = LinkedHashMap<String, Double>()
        for (line in text.split('\n')) {
            val tab = line.lastIndexOf('\t')
            if (tab <= 0) continue
            val v = line.substring(tab + 1).trim().toDoubleOrNull() ?: continue
            if (v != 0.0 && v.isFinite()) out[line.substring(0, tab)] = v
        }
        return out
    }
}
