// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.adswill.onair.Chip
import io.github.adswill.onair.Label
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.Mono
import io.github.adswill.onair.PanelButton
import io.github.adswill.onair.R
import io.github.adswill.onair.SectionLabel
import io.github.adswill.onair.model.HdrPicture
import io.github.adswill.onair.ui.ReceiverViewModel
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext

/**
 * HD Radio (NRSC-5), as the desktop shows it: the station (logo, call sign, slogan, message), an emergency alert, the HDC sound state and the
 * programs HD1, HD2 ... with their song data and album art; tap Listen to choose the program that plays. OnAir ships no HDC decoder
 * (docs/CODECS.md, patented): without it the sound is silent, and this panel says so and opens Settings > Codecs, where the user's own build
 * of the patched FAAD2 is imported (the core looks for it again at once).
 */
object HdrPanel : ModePanel {
    override val id = "hdr.sound"
    /** Before Results: the programs and the sound are what a listener wants first. */
    override val order = -1
    override val place = PanelPlace.LISTEN
    @Composable override fun title() = stringResource(R.string.panel_hdr)
    override fun appliesTo(ctx: PanelContext) = ctx.standard == Std.HDR

    @Composable
    override fun Content(vm: ReceiverViewModel, ctx: PanelContext, modifier: Modifier) {
        val p = LocalPalette.current
        val t by vm.telemetry.collectAsStateWithLifecycle()
        val openCodecs = io.github.adswill.onair.ui.nav.LocalOpenCodecs.current
        val h = t?.hdr
        Column(modifier.verticalScroll(rememberScrollState()).padding(12.dp)) {
            if (h != null && h.alert.isNotEmpty()) {
                SectionLabel(stringResource(R.string.hdr_alert))
                Text(h.alert, color = p.warn, fontFamily = Mono, fontSize = 14.sp, modifier = Modifier.fillMaxWidth().background(p.panel).padding(10.dp))
                Spacer(Modifier.height(10.dp))
            }
            if (h != null && (h.callSign.isNotEmpty() || h.station.isNotEmpty() || h.logo != null)) {
                SectionLabel(stringResource(R.string.hdr_station))
                Row(Modifier.fillMaxWidth().background(p.panel).padding(10.dp), verticalAlignment = Alignment.CenterVertically) {
                    HdrImage(vm, h.logo, 64.dp)
                    if (h.logo != null) Spacer(Modifier.width(10.dp))
                    Column {
                        val name = listOf(h.callSign, h.station.takeIf { it != h.callSign }.orEmpty()).filter { it.isNotEmpty() }.joinToString("  ")
                        if (name.isNotEmpty()) Text(name, color = p.text, fontFamily = Mono, fontSize = 16.sp)
                        if (h.longName.isNotEmpty()) Label(h.longName, size = 12)
                        if (h.slogan.isNotEmpty()) Label(h.slogan, size = 12)
                        if (h.message.isNotEmpty()) Label(h.message, size = 12, color = p.text)
                        if (h.mode.isNotEmpty()) Label((if (h.band == 2) "AM " else if (h.band == 1) "FM " else "") + h.mode, size = 11)
                    }
                }
                Spacer(Modifier.height(10.dp))
            }
            SectionLabel(stringResource(R.string.hdr_sound))
            Column(Modifier.fillMaxWidth().background(p.panel).padding(12.dp)) {
                // what the receiver sees: an import in Settings > Codecs makes it look again, and it reports within a second
                if (h?.hdcFound == true) {
                    Text(stringResource(R.string.hdr_hdc_loaded), color = p.ok, fontFamily = Mono, fontSize = 14.sp)
                    val path = h?.hdcPath.orEmpty()
                    if (path.isNotEmpty()) Label(path, size = 11)
                    if (h != null && h.programs.isNotEmpty() && !h.hdcPlaying) Label(stringResource(R.string.hdr_hdc_waiting), size = 12)
                } else {
                    val problem = h?.hdcProblem.orEmpty()
                    Text(
                        if (problem.isEmpty()) stringResource(R.string.hdr_hdc_missing) else stringResource(R.string.hdr_hdc_unusable, problem),
                        color = p.warn, fontFamily = Mono, fontSize = 14.sp,
                    )
                    Spacer(Modifier.height(6.dp))
                    Label(stringResource(R.string.codecs_need, "HDC"), size = 12, color = p.text)
                    Spacer(Modifier.height(8.dp))
                    PanelButton(stringResource(R.string.codecs_open)) { openCodecs() }
                }
            }
            Spacer(Modifier.height(10.dp))
            SectionLabel(stringResource(R.string.hdr_programs))
            val programs = h?.programs.orEmpty()
            val restrictedText = stringResource(R.string.hdr_restricted)
            if (programs.isEmpty()) Label(stringResource(if (t == null) R.string.results_waiting else R.string.hdr_no_programs))
            for (prog in programs) {
                val playing = h?.program == prog.n
                Row(Modifier.fillMaxWidth().padding(bottom = 6.dp).background(p.panel).padding(horizontal = 10.dp, vertical = 8.dp), verticalAlignment = Alignment.CenterVertically) {
                    if (playing) { HdrImage(vm, prog.art, 72.dp); if (prog.art != null) Spacer(Modifier.width(10.dp)) }
                    Column(Modifier.weight(1f)) {
                        val head = buildString {
                            append("HD").append(prog.n + 1)
                            if (prog.name.isNotEmpty()) append("  ").append(prog.name)
                            if (prog.type.isNotEmpty()) append("  ·  ").append(prog.type)
                            if (playing) append("  ♪")
                        }
                        Text(head, color = if (playing) p.accent else p.text, fontFamily = Mono, fontSize = 14.sp)
                        val song = listOf(prog.title, prog.artist).filter { it.isNotEmpty() }.joinToString(" — ")
                        if (song.isNotEmpty()) Text(song, color = p.text, fontSize = 13.sp)
                        if (prog.album.isNotEmpty()) Label(prog.album, size = 11)
                        val info = buildString {
                            if (prog.kbps > 0) append(String.format(java.util.Locale.ROOT, "%.0f kbit/s", prog.kbps))
                            if (prog.restricted) { if (isNotEmpty()) append("  "); append(restrictedText) }
                        }
                        if (info.isNotEmpty()) Label(info, size = 11)
                    }
                    Spacer(Modifier.width(8.dp))
                    Row(horizontalArrangement = Arrangement.End) {
                        Chip(stringResource(if (playing) R.string.hdr_listening else R.string.hdr_listen), selected = playing) { vm.hdrProgram(prog.n) }
                    }
                }
            }
        }
    }
}

/** A picture the station sent (logo, album art): fetched again when its version changes, decoded off the main thread, at most 512 px. */
@Composable
private fun HdrImage(vm: ReceiverViewModel, pic: HdrPicture?, size: Dp) {
    if (pic == null) return
    var bmp by remember { mutableStateOf<Bitmap?>(null) }
    LaunchedEffect(pic.port, pic.lot, pic.version) {
        val bytes = runCatching { vm.hdrImage(pic.port, pic.lot) }.getOrNull()
        bmp = if (bytes == null || bytes.isEmpty()) null else withContext(Dispatchers.Default) { decodePicture(bytes) }
    }
    bmp?.let { Image(it.asImageBitmap(), contentDescription = null, contentScale = ContentScale.Fit, modifier = Modifier.size(size)) }
}

private fun decodePicture(data: ByteArray): Bitmap? {
    val o = BitmapFactory.Options().apply { inJustDecodeBounds = true }
    BitmapFactory.decodeByteArray(data, 0, data.size, o)
    if (o.outWidth !in 1..8192 || o.outHeight !in 1..8192) return null
    o.inSampleSize = 1
    while (maxOf(o.outWidth, o.outHeight) / o.inSampleSize > 512) o.inSampleSize *= 2
    o.inJustDecodeBounds = false
    return BitmapFactory.decodeByteArray(data, 0, data.size, o)
}
