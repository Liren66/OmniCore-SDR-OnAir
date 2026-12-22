// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.model

/**
 * What the header of a WAV IQ recording says (#940): the engine plays it by its header already (iq_file.cpp probeWav, #789); the app reads the
 * same header so the Radio page shows the real format and rate instead of the raw-file choices, and tunes to the recording's centre.
 * [format] null: a WAV that cannot play as IQ ([channels] not 2, or a sample type other than 8 / 16-bit PCM or 32-bit float).
 */
data class WavInfo(val format: FileFormat?, val rateHz: Double, val channels: Int, val bits: Int, val centreHz: Double)

object WavHeader {
    private fun u16(b: ByteArray, i: Int): Int = if (i + 1 < b.size) (b[i].toInt() and 0xFF) or ((b[i + 1].toInt() and 0xFF) shl 8) else 0
    private fun u32(b: ByteArray, i: Int): Long = (u16(b, i).toLong()) or (u16(b, i + 2).toLong() shl 16)
    private fun tag(b: ByteArray, i: Int, t: String): Boolean = i + 4 <= b.size && (0 until 4).all { b[i + it] == t[it].code.toByte() }

    /** The first [max] bytes of [input] (fewer when it is shorter): enough for the chunks before the samples. */
    fun head(input: java.io.InputStream, max: Int = 64 * 1024): ByteArray {
        val b = ByteArray(max)
        var n = 0
        while (n < max) { val r = input.read(b, n, max - n); if (r <= 0) break; n += r }
        return b.copyOf(n)
    }

    /** True when [head] starts like a WAV file (RIFF, RF64 or BW64, then WAVE). */
    fun isWav(head: ByteArray): Boolean = (tag(head, 0, "RIFF") || tag(head, 0, "RF64") || tag(head, 0, "BW64")) && tag(head, 8, "WAVE")

    /**
     * Reads the chunks in [head] (the first bytes of the file; 64 KiB is plenty) up to the data chunk. Null when it is not a WAV or has no format
     * chunk. The centre frequency comes from an "auxi" chunk (written by several SDR programs: two SYSTEMTIMEs, then the frequency in Hz), else
     * from [fileName] ([centreFromName]).
     */
    fun read(head: ByteArray, fileName: String = ""): WavInfo? {
        if (!isWav(head)) return null
        var i = 12
        var tagCode = -1; var ch = 0; var rate = 0L; var bits = 0
        var auxiHz = 0.0
        while (i + 8 <= head.size) {
            val len = u32(head, i + 4)
            val body = i + 8
            when {
                tag(head, i, "fmt ") -> {
                    tagCode = u16(head, body)
                    if (tagCode == 0xFFFE && len >= 26) tagCode = u16(head, body + 24)   // WAVE_FORMAT_EXTENSIBLE: the sub-format
                    ch = u16(head, body + 2); rate = u32(head, body + 4); bits = u16(head, body + 14)
                }
                tag(head, i, "auxi") -> if (len >= 36) u32(head, body + 32).takeIf { it in 1000L..0xFFFFFFFFL }?.let { auxiHz = it.toDouble() }
                tag(head, i, "data") -> break
            }
            val next = body.toLong() + len + (len and 1L)
            if (next > head.size) break
            i = next.toInt()
        }
        if (tagCode < 0) return null
        return WavInfo(classify(tagCode, ch, bits), rate.toDouble(), ch, bits, if (auxiHz > 0) auxiHz else centreFromName(fileName))
    }

    /** The playable IQ format of a WAV, as the engine chooses it (onair_files wav.rs classify): 16-bit PCM, 8-bit PCM (unsigned) or 32-bit float, two channels. */
    fun classify(tag: Int, channels: Int, bits: Int): FileFormat? = when {
        channels != 2 -> null
        tag == 1 && bits == 16 -> FileFormat.CI16
        tag == 1 && bits == 8 -> FileFormat.CU8
        tag == 3 && bits == 32 -> FileFormat.CF32
        else -> null
    }

    /**
     * The centre frequency in a recording's name, Hz; 0 when it has none. "..._100.000MHz_...", "_7074kHz", "_1.2GHz" as the desktop reads them
     * (app/gfx/file_vfo.h guessCentreHz), and a plain "_100000000Hz_" as SDR programs write it.
     */
    fun centreFromName(fileName: String): Double {
        val n = fileName.substringAfterLast('/').lowercase()
        for ((unit, mul) in listOf("ghz" to 1e9, "mhz" to 1e6, "khz" to 1e3, "hz" to 1.0)) {
            var p = n.indexOf(unit)
            while (p >= 0) {
                val prefixed = unit == "hz" && p > 0 && n[p - 1] in "kmg"
                var b = p
                while (b > 0 && (n[b - 1].isDigit() || n[b - 1] == '.')) b--
                if (!prefixed && b < p) {
                    val v = (Regex("""^\d*\.?\d*""").find(n.substring(b, p))?.value?.toDoubleOrNull() ?: 0.0) * mul
                    if (v in 1e3..3e11) return v
                }
                p = n.indexOf(unit, p + 1)
            }
        }
        return 0.0
    }
}
