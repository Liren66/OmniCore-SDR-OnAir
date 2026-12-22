// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.model

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.ByteArrayOutputStream

/** #940: the header of a WAV IQ recording picked on the phone. */
class WavHeaderTest {
    private fun le16(o: ByteArrayOutputStream, v: Int) { o.write(v and 0xFF); o.write((v shr 8) and 0xFF) }
    private fun le32(o: ByteArrayOutputStream, v: Long) { le16(o, (v and 0xFFFF).toInt()); le16(o, ((v shr 16) and 0xFFFF).toInt()) }

    private fun wav(tag: Int, ch: Int, rate: Long, bits: Int, auxiHz: Long = 0, riff: String = "RIFF", extensibleSub: Int = -1): ByteArray {
        val o = ByteArrayOutputStream()
        o.write(riff.toByteArray()); le32(o, 0); o.write("WAVE".toByteArray())
        if (auxiHz > 0) { o.write("auxi".toByteArray()); le32(o, 40); repeat(32) { o.write(0) }; le32(o, auxiHz); le32(o, 0) }
        o.write("fmt ".toByteArray()); le32(o, if (extensibleSub >= 0) 40 else 16)
        le16(o, if (extensibleSub >= 0) 0xFFFE else tag); le16(o, ch); le32(o, rate); le32(o, rate * ch * bits / 8); le16(o, ch * bits / 8); le16(o, bits)
        if (extensibleSub >= 0) { le16(o, 22); le16(o, bits); le32(o, 3); le16(o, extensibleSub); repeat(14) { o.write(0) } }
        o.write("data".toByteArray()); le32(o, 8); repeat(8) { o.write(0) }
        return o.toByteArray()
    }

    @Test fun sixteenBitStereo() {
        val w = WavHeader.read(wav(1, 2, 2_048_000, 16), "SDRSharp_20240101_120000Z_100000000Hz_IQ.wav")
        assertNotNull(w)
        assertEquals(FileFormat.CI16, w!!.format)
        assertEquals(2.048e6, w.rateHz, 1e-6)
        assertEquals(100e6, w.centreHz, 1e-3)                                   // from the name
    }

    @Test fun formatsLikeTheEngine() {
        assertEquals(FileFormat.CU8, WavHeader.read(wav(1, 2, 250_000, 8))!!.format)
        assertEquals(FileFormat.CF32, WavHeader.read(wav(3, 2, 9_142_857, 32))!!.format)
        assertEquals(FileFormat.CI16, WavHeader.read(wav(0, 2, 2_000_000, 16, extensibleSub = 1))!!.format)   // WAVE_FORMAT_EXTENSIBLE
        assertEquals(FileFormat.CI16, WavHeader.read(wav(1, 2, 2_000_000, 16, riff = "RF64"))!!.format)        // over 4 GB
        val mono = WavHeader.read(wav(1, 1, 48_000, 16))!!
        assertNull(mono.format); assertEquals(1, mono.channels)
        assertNull(WavHeader.read(wav(1, 2, 2_000_000, 24))!!.format)
    }

    @Test fun centreFromAuxiBeatsTheName() {
        val w = WavHeader.read(wav(1, 2, 2_400_000, 16, auxiHz = 474_000_000), "rec_100.000MHz.wav")!!
        assertEquals(474e6, w.centreHz, 1e-3)
    }

    @Test fun notAWav() {
        assertNull(WavHeader.read(ByteArray(64)))
        assertNull(WavHeader.read("RIFF....AVI LIST".toByteArray()))
        assertFalse(WavHeader.isWav(ByteArray(3)))
        assertTrue(WavHeader.isWav(wav(1, 2, 1, 16)))
    }

    @Test fun centreInNames() {
        assertEquals(100e6, WavHeader.centreFromName("gqrx_20240101_100.000MHz_2048000.wav"), 1e-3)
        assertEquals(7.074e6, WavHeader.centreFromName("HDSDR_20240101_7074kHz_RF.wav"), 1e-3)
        assertEquals(1.2e9, WavHeader.centreFromName("x_1.2GHz.wav"), 1e-3)
        assertEquals(474e6, WavHeader.centreFromName("SDRuno_20240101_474000000Hz.wav"), 1e-3)
        assertEquals(0.0, WavHeader.centreFromName("recording.wav"), 0.0)
        assertEquals(0.0, WavHeader.centreFromName("x_5Hz.wav"), 0.0)                   // too low to be a centre
    }

    @Test fun headReadsAShortStream() {
        val b = wav(1, 2, 2_048_000, 16)
        assertEquals(b.size, WavHeader.head(b.inputStream()).size)
        assertEquals(10, WavHeader.head(b.inputStream(), 10).size)
    }
}
