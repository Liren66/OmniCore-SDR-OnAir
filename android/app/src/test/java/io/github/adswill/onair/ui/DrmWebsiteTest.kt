// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui

import io.github.adswill.onair.engine.DrmWebsite
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Test
import java.nio.ByteBuffer
import java.nio.ByteOrder

class DrmWebsiteTest {
    private fun snapshot(vararg names: String): ByteArray =
        snapshotBytes(names.map { it to it.toByteArray() })

    private fun snapshotBytes(entries: List<Pair<String, ByteArray>>): ByteArray {
        val out = ByteBuffer.allocate(2048).order(ByteOrder.LITTLE_ENDIAN)
        out.putLong(42).putInt(entries.size).putInt(entries.size)
        for ((name, body) in entries) {
            val bytes = name.toByteArray()
            out.putInt(bytes.size).putInt(body.size).put(bytes).put(body)
        }
        return out.array().copyOf(out.position())
    }

    @Test fun servesOnlyResourcesInTheSnapshot() {
        val image = "images/测试 1.jpg"
        val site = DrmWebsite.parse(snapshot("about.html", "index.html", "style.css", image), null)!!
        assertEquals("index.html", site.home)
        assertEquals("text/css", site.resource("https://drm.invalid/style.css?v=1")?.mime)
        assertArrayEquals(image.toByteArray(), site.resource(DrmWebsite.url(image))?.bytes)
        assertNull(site.resource("https://drm.invalid/missing.html"))
        assertNull(site.resource("https://drm.invalid.example/index.html"))
        assertNull(site.resource("https://drm.invalid@other.invalid/index.html"))
        assertNull(site.resource("file:///index.html"))
        assertNull(site.resource("content://drm.invalid/index.html"))
        assertNull(site.resource("javascript:alert(1)"))
    }

    @Test fun ignoresAmbiguousNamesAndActiveContent() {
        val site = DrmWebsite.parse(snapshot("../x.html", "/x.html", "http://e.test/x", "bad.js", "x.svg"), null)!!
        assertNull(site.home)
        assertNull(site.resource("https://drm.invalid/../x.html"))
        assertNull(site.resource("https://drm.invalid/bad.js"))
        assertNull(site.resource("https://drm.invalid/x.svg"))
    }

    @Test fun checksLengthsAndReusesOnlyTheSameRevision() {
        val packet = snapshot("index.htm")
        val site = DrmWebsite.parse(packet, null)!!
        val token = packet.copyOf(Long.SIZE_BYTES)
        assertSame(site, DrmWebsite.parse(token, site))
        token[0]++
        assertNull(DrmWebsite.parse(token, site))
        for (length in packet.indices) assertNull(DrmWebsite.parse(packet.copyOf(length), null))
        assertNull(DrmWebsite.parse(packet + 0.toByte(), null))
        ByteBuffer.wrap(packet).order(ByteOrder.LITTLE_ENDIAN).putInt(16, Int.MAX_VALUE)
        assertNull(DrmWebsite.parse(packet, null))
    }

    @Test fun detectsTextEncodingsAndLeavesImagesUntagged() {
        val latin1 = "<html><body>\u00e9t\u00e9</body></html>".toByteArray(Charsets.ISO_8859_1)
        val meta = "<html><head><meta charset=\"iso-8859-15\"></head><body>ok</body></html>".toByteArray(Charsets.ISO_8859_1)
        val css = "@charset \"iso-8859-1\"; body { color: #123456; }".toByteArray(Charsets.ISO_8859_1)
        val invalidUtf8 = "<html><head><meta charset=\"-invalid\"></head><body>ok</body></html>".toByteArray(Charsets.UTF_8)
        val invalidLatin1 = "<html><head><meta charset=\".bad\"></head><body>\u00e9t\u00e9</body></html>".toByteArray(Charsets.ISO_8859_1)
        val site = DrmWebsite.parse(
            snapshotBytes(
                listOf(
                    "utf8.html" to "<html><body>\u00e9t\u00e9</body></html>".toByteArray(Charsets.UTF_8),
                    "latin1.html" to latin1,
                    "meta.html" to meta,
                    "style.css" to css,
                    "invalid-utf8.html" to invalidUtf8,
                    "invalid-latin1.html" to invalidLatin1,
                    "logo.jpg" to byteArrayOf(0xFF.toByte(), 0xD8.toByte(), 0xFF.toByte()),
                ),
            ),
            null,
        )!!
        assertEquals("utf-8", site.resource(DrmWebsite.url("utf8.html"))?.encoding)
        assertEquals("windows-1252", site.resource(DrmWebsite.url("latin1.html"))?.encoding)
        assertEquals("iso-8859-15", site.resource(DrmWebsite.url("meta.html"))?.encoding)
        assertEquals("iso-8859-1", site.resource(DrmWebsite.url("style.css"))?.encoding)
        assertEquals("utf-8", site.resource(DrmWebsite.url("invalid-utf8.html"))?.encoding)
        assertEquals("windows-1252", site.resource(DrmWebsite.url("invalid-latin1.html"))?.encoding)
        assertNull(site.resource(DrmWebsite.url("logo.jpg"))?.encoding)
    }
}
