// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.settings

import io.github.adswill.onair.model.SourceKind
import org.junit.Assert.assertEquals
import org.junit.Test

/** #992: up- and down-converter shifts, kept per radio. */
class ConverterTest {
    @Test fun radioFrequency() {
        assertEquals(132.074e6, Converter.radioHz(7.074e6, 125e6), 1e-3)          // a 125 MHz upconverter
        assertEquals(739.5e6, Converter.radioHz(10489.5e6, -9750e6), 1e-3)        // a 9750 MHz LNB (QO-100)
        assertEquals(10489.5e6, Converter.shownHz(739.5e6, -9750e6), 1e-3)
    }

    @Test fun limitKeepsTheRadioAboveZero() {
        val mode = { mhz: Double -> mhz.coerceIn(24.0, 1766.0) }
        assertEquals(24.0, Converter.limit(7.0, 0.0, mode), 1e-9)                 // no converter: the mode's own range
        assertEquals(7.0, Converter.limit(7.0, 125e6, mode), 1e-9)                // an upconverter: short wave is fine
        assertEquals(10489.5, Converter.limit(10489.5, -9750e6, mode), 1e-9)      // an LNB: above the mode's range
        assertEquals(9750.001, Converter.limit(100.0, -9750e6, mode), 1e-6)       // never below the oscillator
    }

    @Test fun keysPerRadio() {
        assertEquals("usb:0bda:2838:00000001", Converter.key(SourceKind.USB, "0bda:2838:00000001"))
        assertEquals("rtl_tcp:192.168.1.5:1234", Converter.key(SourceKind.RTL_TCP, "192.168.1.5:1234"))
        assertEquals("", Converter.key(SourceKind.USB, ""))
        assertEquals("", Converter.key(SourceKind.IQ_FILE, "x"))
        assertEquals("", Converter.key(SourceKind.TEST_SIGNAL, "x"))
    }

    @Test fun choiceAndShift() {
        assertEquals(125e6, Converter.shiftOf(Converter.UP, 125.0), 1e-3)
        assertEquals(-9750e6, Converter.shiftOf(Converter.DOWN, 9750.0), 1e-3)
        assertEquals(0.0, Converter.shiftOf(Converter.NONE, 9750.0), 0.0)
        assertEquals(Converter.UP, Converter.kindOf(125e6))
        assertEquals(Converter.DOWN, Converter.kindOf(-9750e6))
        assertEquals(Converter.NONE, Converter.kindOf(0.0))
    }

    @Test fun storedForm() {
        val m = mapOf("usb:0bda:2838:1" to 125e6, "network:spyserver host=a port=5555" to -9750e6, "rtl_tcp:h:1" to 0.0)
        val text = Converter.encode(m)
        assertEquals(mapOf("usb:0bda:2838:1" to 125e6, "network:spyserver host=a port=5555" to -9750e6), Converter.parse(text))
        assertEquals(emptyMap<String, Double>(), Converter.parse(""))
        assertEquals(emptyMap<String, Double>(), Converter.parse("broken line\nkey\tnot a number"))
    }
}
