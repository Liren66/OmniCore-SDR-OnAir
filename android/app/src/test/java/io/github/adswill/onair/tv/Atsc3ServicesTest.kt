// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.tv

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class Atsc3ServicesTest {
    private val sampleJson = """
        {"active":true,"locked":true,"selected":1001,"ready":false,"services":[
         {"id":1001,"major":1,"minor":1,"name":"Channel One","category":1,"protocol":1,"hidden":false},
         {"id":1002,"major":2,"minor":1,"name":"News HD","category":1,"protocol":1,"hidden":false},
         {"id":1003,"major":0,"minor":0,"name":"Guide","category":4,"protocol":0,"hidden":true},
         {"id":1004,"major":3,"minor":2,"name":"Sports","category":1,"protocol":2,"hidden":false},
         {"id":1005,"major":0,"minor":0,"name":"","category":2,"protocol":1,"hidden":false}
        ]}
    """.trimIndent()

    @Test
    fun parsesAtsc3ServicesAndSelection() {
        val m = Atsc3Mux.parse(sampleJson)
        assertTrue(m.active)
        assertTrue(m.locked)
        assertEquals(1001, m.selectedId)
        assertFalse(m.ready)
        assertEquals(5, m.services.size)

        assertEquals(1001, m.selected?.id)
        assertEquals("1.1", m.services[0].channelLabel)
        assertEquals("ROUTE", m.services[0].protocolLabel)
        assertEquals("TV", m.services[0].categoryLabel)
        assertTrue(m.services[0].playable)
        assertEquals("1.1 Channel One [ROUTE]", m.services[0].chipLabel)

        val news = m.services[1]
        assertEquals("2.1 News HD [ROUTE]", news.chipLabel)
        assertTrue(news.playable)

        val guide = m.services[2]
        assertFalse(guide.playable)
        assertTrue(guide.hidden)
        assertEquals("", guide.channelLabel)
        assertEquals("Guide", guide.categoryLabel)
        assertEquals("Guide (hidden) [Guide]", guide.chipLabel)

        val sports = m.services[3]
        assertTrue(sports.playable)
        assertEquals("MMTP", sports.protocolLabel)
        assertEquals("3.2 Sports [MMTP]", sports.chipLabel)

        val radio = m.services[4]
        assertEquals("Service 1005", radio.title)
        assertEquals("Radio", radio.categoryLabel)
        assertEquals("Service 1005 [ROUTE]", radio.chipLabel)
    }

    @Test
    fun handlesInactiveAndMalformedJsonSafely() {
        val inactive = Atsc3Mux.parse("""{"active":false,"locked":false,"selected":-1,"ready":false,"services":[]}""")
        assertFalse(inactive.active)
        assertFalse(inactive.locked)
        assertEquals(-1, inactive.selectedId)
        assertNull(inactive.selected)
        assertTrue(inactive.services.isEmpty())

        assertEquals(0, Atsc3Mux.parse("not json").services.size)
        assertFalse(Atsc3Mux.parse("").active)
    }
}
