// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui

import io.github.adswill.onair.engine.DrmEpg
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test
import java.nio.ByteBuffer
import java.nio.ByteOrder

class DrmEpgTest {
    private fun snapshot(logo: ByteArray): ByteArray {
        val out = ByteBuffer.allocate(512).order(ByteOrder.LITTLE_ENDIAN)
        fun text(value: String) {
            val bytes = value.toByteArray(Charsets.UTF_8)
            out.putShort(bytes.size.toShort()).put(bytes)
        }
        out.putLong(-7).putInt(logo.size).putShort(5).putShort(6).putShort(3)
        text("中国之声")
        for ((start, duration, title) in listOf(Triple(1000L, 300, "新闻"), Triple(1100L, 30, "音乐"), Triple(1200L, 0, "播报"))) {
            out.putLong(start).putInt(duration)
            text(title)
            text("节目说明")
        }
        out.put(logo)
        return out.array().copyOf(out.position())
    }

    @Test
    fun readsProgrammeTextProgressAndOptionalLogo() {
        val logo = byteArrayOf(-119, 80, 78, 71)
        val guide = requireNotNull(DrmEpg.parse(snapshot(logo)))
        assertEquals("中国之声", guide.serviceName)
        assertEquals(5, guide.received)
        assertEquals(6, guide.expected)
        assertEquals(-7L, guide.logoHash)
        assertArrayEquals(logo, guide.logo)
        assertEquals(listOf("新闻", "音乐", "播报"), guide.programmes.map { it.title })
        assertEquals("节目说明", guide.programmes[0].description)
        val unchanged = requireNotNull(DrmEpg.parse(snapshot(byteArrayOf())))
        assertEquals(guide.logoHash, unchanged.logoHash)
        assertEquals(0, unchanged.logo.size)
    }

    @Test
    fun neverKeepsAnOverlappingOrExpiredProgrammePlaying() {
        val guide = requireNotNull(DrmEpg.parse(snapshot(byteArrayOf())))
        assertEquals("新闻", guide.nowNext(1010).first?.title)
        assertEquals("音乐", guide.nowNext(1100).first?.title)
        assertNull(guide.nowNext(1130).first)
        assertEquals("播报", guide.nowNext(1130).second?.title)
        assertNull(guide.nowNext(1200).first)
    }

    @Test
    fun rejectsTruncatedPacketsAndOutOfRangeFields() {
        val payload = snapshot(byteArrayOf(1, 2, 3))
        for (length in 0 until payload.size) assertNull(DrmEpg.parse(payload.copyOf(length)))
        assertNotNull(DrmEpg.parse(payload))
        assertNull(DrmEpg.parse(payload + byteArrayOf(0)))
        val badDate = payload.copyOf()
        val firstStart = 20 + "中国之声".toByteArray(Charsets.UTF_8).size
        ByteBuffer.wrap(badDate).order(ByteOrder.LITTLE_ENDIAN).putLong(firstStart, Long.MAX_VALUE)
        assertNull(DrmEpg.parse(badDate))
        val badCount = payload.copyOf()
        ByteBuffer.wrap(badCount).order(ByteOrder.LITTLE_ENDIAN).putShort(16, 129)
        assertNull(DrmEpg.parse(badCount))
        val badLogoSize = payload.copyOf()
        ByteBuffer.wrap(badLogoSize).order(ByteOrder.LITTLE_ENDIAN).putInt(8, -1)
        assertNull(DrmEpg.parse(badLogoSize))
    }
}
